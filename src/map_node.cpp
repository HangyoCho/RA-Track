#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <ra_track/HeightMap.h>
#include <dynamic_reconfigure/server.h>
#include <dynamic_reconfigure/Config.h>
#include <ros/package.h>
#include <fstream>
#include <ra_track/MapConversionConfig.h>
#include <memory>

#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/Vector3.h>
#include <geometry_msgs/PoseStamped.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <Eigen/Dense>

#include <vector>
#include <deque>
#include <algorithm>
#include <cmath>
#include <string>
#include <fstream>

using namespace std;

class DirectMapNode {
private:
    ros::NodeHandle nh;
    ros::Publisher pubMapUGV, pubMapFloor, pubHeightMap, pubWallGrid, pubWallPcd, pubGroundPcd, pubDetZone, pubWallPadVis, pubGroundPose;

    // Grid is built in the ground-plane local frame (u, v on the plane, n perpendicular).
    // World ↔ local: local_(u,v,n) = (uAxis·X, vAxis·X, nAxis·X).  Grid cells tile the u-v plane.
    int nx, ny;                  // cells along u, v
    double originX, originY;     // grid origin in local (u, v) — kept name for minimal churn
    double resolution;
    vector<float> floorHeight;   // per-cell floor projected along ground normal (local n coord)
    int maxFloorLayers;
    double floorLayerGap;        // layer-split gap along ground normal [m]
    vector<float> multiFloors;   // packed: cell * maxFloorLayers + layer (n-projection values)
    vector<bool> wallMap;        // true = wall boundary (includes padding)
    vector<bool> wallOriginal;   // true = original wall cell (from wall.pcd)
    vector<float> wallZmin;      // per-cell wall n-projection min (local n)
    vector<float> wallZmax;      // per-cell wall n-projection max (local n)
    vector<uint8_t> filledCells; // 1 = hole-filled (interpolated), 0 = measured
    vector<int8_t> occupancy;    // occupancy per cell

    // Ground-plane orthonormal basis in world coords.
    // uAxis, vAxis span the plane; groundNormal is perpendicular (points toward +z hemisphere).
    Eigen::Vector3f groundNormal = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    Eigen::Vector3f uAxis = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    Eigen::Vector3f vAxis = Eigen::Vector3f(0.0f, 1.0f, 0.0f);
    Eigen::Vector3f groundCentroid = Eigen::Vector3f::Zero();  // world-frame centroid of RANSAC inliers

    // Parameters
    string mapFrame;
    double mapZpos;
    int fillIters;
    double zMin, zMax;
    bool useOutlierFilter;    // SOR outlier filter on/off
    int sorMeanK;             // SOR neighbor count
    double sorStddev;         // SOR stddev threshold
    int groundPadding;        // ground point projection radius [cells] (1 cell = resolution m)
    int wallPadding;          // wall point projection radius [cells] (1 cell = resolution m)
    double wallExtraPaddingM; // additional wall dilation after projection [m]
    string saveDir;           // directory to save map files (empty = don't save)
    double detZoneMinH;             // detection zone bottom — = min_obj_height
    double detZoneMaxH;             // detection zone top    — = max_obj_height
    double groundPlaneInlierThresh;   // RANSAC inlier distance threshold [m]
    int    groundPlaneMaxIter;        // RANSAC iterations
    int    wallGapCloseDist;          // [cells] close non-wall cells sandwiched between walls along an axis
    bool   groundFloodInsideOnly;     // restrict ground padding/fill to the flood-filled inside-track region
    bool   wallProximityPrune;        // reject ground points not near a height-compatible wall
    double wallProximityDist;         // [m] max u-v distance from a ground point to a compatible wall
    double wallProximityHeightTol;    // [m] n-axis tolerance when matching point n to wall n-range

    // Dynamic reconfigure (race-time tuning, see cfg/MapConversion.cfg).
    std::unique_ptr<dynamic_reconfigure::Server<ra_track::MapConversionConfig>> dynServer;
    // Cached PCD paths so the dyn-reconfigure callback can rebuild the map.
    string priorMapPathCached;
    string wallPcdPathCached;
    bool   useGroundNormal;           // estimate ground plane + tile grid in plane-local frame (false = world-XY grid, +Z normal)

    int idx(int x, int y) { return x + y * nx; }

    // Return the floor layer in cell i closest to refZ (multi-floor aware)
    float closestFloorZ(int i, float refZ) {
        if (maxFloorLayers > 1 && !multiFloors.empty()) {
            float best = NAN;
            float bestDist = INFINITY;
            for (int l = 0; l < maxFloorLayers; l++) {
                float fz = multiFloors[i * maxFloorLayers + l];
                if (std::isnan(fz)) continue;
                float d = fabs(fz - refZ);
                if (d < bestDist) { bestDist = d; best = fz; }
            }
            return best;
        }
        return floorHeight[i];
    }

public:
    DirectMapNode() {
        ros::NodeHandle nh_priv("~");
        resolution = nh_priv.param("resolution", 0.05);
        mapFrame = nh_priv.param("map_frame", string("map"));
        mapZpos = nh_priv.param("map_position_z", 0.0);
        zMin = nh_priv.param("z_min", -100.0);
        zMax = nh_priv.param("z_max", 1.0);
        fillIters = nh_priv.param("fill_iterations", 3);
        useOutlierFilter = nh_priv.param("outlier_filter", true);
        sorMeanK = nh_priv.param("sor_mean_k", 50);
        sorStddev = nh_priv.param("sor_stddev", 1.0);
        groundPadding = nh_priv.param("ground_padding", 2);      // [cells]
        wallPadding = nh_priv.param("wall_padding", 3);          // [cells]
        wallExtraPaddingM = nh_priv.param("wall_extra_padding", 0.0); // [m]
        maxFloorLayers = nh_priv.param("max_floor_layers", 4);
        floorLayerGap = nh_priv.param("floor_layer_gap", 0.1);
        // Detection-zone height: shared with detection_node. Expressed as
        // (min_obj_height, max_obj_height) — single source on this node;
        // detection_node listens to parameter_updates to stay in sync.
        // Legacy keys (obj_height_thickness, det_zone_*) still read as a
        // fallback for old launch files.
        detZoneMinH = nh_priv.param("min_obj_height",
                                    nh_priv.param("det_zone_min_h", 0.05));
        if (nh_priv.hasParam("max_obj_height")) {
            detZoneMaxH = nh_priv.param("max_obj_height", 0.42);
        } else if (nh_priv.hasParam("obj_height_thickness")) {
            double thick = nh_priv.param("obj_height_thickness", 0.20);
            detZoneMaxH  = detZoneMinH + thick;
        } else {
            detZoneMaxH = nh_priv.param("det_zone_max_h", 0.25);
        }
        groundPlaneInlierThresh = nh_priv.param("ground_plane_inlier_thresh", 0.05);
        groundPlaneMaxIter      = nh_priv.param("ground_plane_max_iter", 2000);
        wallGapCloseDist        = nh_priv.param("wall_gap_close_dist", 0);  // 0 = off
        groundFloodInsideOnly   = nh_priv.param("ground_flood_inside_only", false);
        wallProximityPrune      = nh_priv.param("wall_proximity_prune", false);
        wallProximityDist       = nh_priv.param("wall_proximity_dist", 0.5);
        wallProximityHeightTol  = nh_priv.param("wall_proximity_height_tol", 0.2);
        useGroundNormal         = nh_priv.param("use_ground_normal", true);
        saveDir = nh_priv.param("save_dir", string(""));

        string priorMapPath = nh_priv.param("prior_map_path", string(""));
        string wallPcdPath = nh_priv.param("wall_pcd_path", string(""));
        priorMapPathCached = priorMapPath;
        wallPcdPathCached  = wallPcdPath;

        // Latched publishers
        pubMapUGV = nh.advertise<nav_msgs::OccupancyGrid>("mapUGV", 5, true);
        pubMapFloor = nh.advertise<nav_msgs::OccupancyGrid>("visualization_floor_map", 5, true);
        pubHeightMap = nh.advertise<ra_track::HeightMap>("heightMap", 5, true);
        pubWallGrid = nh.advertise<nav_msgs::OccupancyGrid>("wallGrid", 5, true);
        pubWallPcd  = nh.advertise<sensor_msgs::PointCloud2>("wall_pcd", 5, true);
        pubGroundPcd = nh.advertise<sensor_msgs::PointCloud2>("ground_pcd", 5, true);
        pubDetZone  = nh.advertise<sensor_msgs::PointCloud2>("detection_zone", 5, true);
        pubWallPadVis = nh.advertise<sensor_msgs::PointCloud2>("wall_padding_zone", 5, true);
        pubGroundPose = nh.advertise<geometry_msgs::PoseStamped>("ground_plane_pose", 5, true);

        if (priorMapPath.empty()) {
            ROS_ERROR("No prior_map_path specified!");
            return;
        }

        loadAndBuild(priorMapPath, wallPcdPath);
        publish();
        if (!saveDir.empty()) {
            saveToFiles();
        }
        ROS_INFO("2.5D map published (latched).");

        // Dynamic reconfigure — seed with current yaml values. Knobs that
        // affect padding/zone/height are picked up by the next publish().
        {
            ros::NodeHandle dynNh("~");
            dynServer = std::make_unique<dynamic_reconfigure::Server<ra_track::MapConversionConfig>>(dynNh);
            ra_track::MapConversionConfig seed;
            seed.min_obj_height            = detZoneMinH;
            seed.max_obj_height            = detZoneMaxH;
            seed.ground_padding            = groundPadding;
            seed.wall_padding              = wallPadding;
            seed.wall_extra_padding        = wallExtraPaddingM;
            seed.wall_gap_close_dist       = wallGapCloseDist;
            seed.fill_iterations           = fillIters;
            seed.floor_layer_gap           = floorLayerGap;
            seed.use_ground_normal         = useGroundNormal;
            seed.outlier_filter            = useOutlierFilter;
            seed.sor_mean_k                = sorMeanK;
            seed.sor_stddev                = sorStddev;
            seed.ground_flood_inside_only  = groundFloodInsideOnly;
            seed.wall_proximity_prune      = wallProximityPrune;
            seed.wall_proximity_dist       = wallProximityDist;
            seed.wall_proximity_height_tol = wallProximityHeightTol;
            dynServer->updateConfig(seed);
            dynServer->setCallback(boost::bind(&DirectMapNode::dynCb, this, _1, _2));
        }
    }

    void dynCb(ra_track::MapConversionConfig& cfg, uint32_t /*level*/) {
        // Only the values are updated here; the rebuilt latched maps are
        // produced when the user explicitly triggers a re-publish (or by
        // restarting the node). Padding/zone-height adjustments live here
        // so they show up in rqt for at-glance tuning; full map rebuild on
        // every callback would re-run the prior-PCD load which is heavy.
        detZoneMinH            = cfg.min_obj_height;
        detZoneMaxH            = cfg.max_obj_height;
        groundPadding          = cfg.ground_padding;
        wallPadding            = cfg.wall_padding;
        wallExtraPaddingM      = cfg.wall_extra_padding;
        wallGapCloseDist       = cfg.wall_gap_close_dist;
        fillIters              = cfg.fill_iterations;
        floorLayerGap          = cfg.floor_layer_gap;
        useGroundNormal        = cfg.use_ground_normal;
        useOutlierFilter       = cfg.outlier_filter;
        sorMeanK               = cfg.sor_mean_k;
        sorStddev              = cfg.sor_stddev;
        groundFloodInsideOnly  = cfg.ground_flood_inside_only;
        wallProximityPrune     = cfg.wall_proximity_prune;
        wallProximityDist      = cfg.wall_proximity_dist;
        wallProximityHeightTol = cfg.wall_proximity_height_tol;
        ROS_INFO_THROTTLE(0.5,
            "[map_conv] dynamic_reconfigure: zone=[%.2f, %.2f] m, "
            "g_pad=%d w_pad=%d (cells) — rebuilding map",
            detZoneMinH, detZoneMaxH, groundPadding, wallPadding);
        // The 2.5D map is built ONCE at startup and published latched, so a
        // pure member-var update wouldn't show in /ground_pcd, /wall_pcd, or
        // /detection_zone. Re-run the build + re-publish on every dyn update.
        // PCD load is the heavy bit; it re-reads the file but for a small
        // prior map (~100k points) this is still <500 ms — acceptable for
        // race-time slider tweaks.
        if (!priorMapPathCached.empty()) {
            loadAndBuild(priorMapPathCached, wallPcdPathCached);
            publish();
        }

        // Persistence: rqt 'Save' button — flip save_to_yaml true in rqt and
        // every current value is written to
        // config/map_node_params.yaml.
        if (cfg.save_to_yaml) {
            // Reset BEFORE dumping so the yaml stores save_to_yaml=false —
            // otherwise the next launch loads true, the startup cb fires
            // dumpCfgToYaml() unprompted, and any launch-time param
            // overrides get silently rewritten.
            cfg.save_to_yaml = false;
            std::string path = ros::package::getPath("ra_track")
                             + "/config/map_node_params.yaml";
            dumpCfgToYaml(cfg, path, "map_conv");
            dynServer->updateConfig(cfg);
        }
    }

    // Free template helper — dumps the Config to a ROS-compatible YAML
    // (flat key: value) that this node's launch can re-load via rosparam.
    template <typename Cfg>
    static void dumpCfgToYaml(const Cfg& cfg, const std::string& path,
                              const char* tag) {
        dynamic_reconfigure::Config msg;
        cfg.__toMessage__(msg);
        std::ofstream f(path);
        if (!f.is_open()) {
            ROS_ERROR("[%s] save failed: cannot open %s", tag, path.c_str());
            return;
        }
        f << "# Auto-dumped from rqt_reconfigure (save_to_yaml).\n";
        for (const auto& kv : msg.bools)   f << kv.name << ": " << (kv.value ? "true" : "false") << "\n";
        for (const auto& kv : msg.ints)    f << kv.name << ": " << kv.value << "\n";
        for (const auto& kv : msg.doubles) f << kv.name << ": " << kv.value << "\n";
        for (const auto& kv : msg.strs)    f << kv.name << ": \"" << kv.value << "\"\n";
        ROS_INFO("[%s] saved %zu params to %s",
                 tag,
                 msg.bools.size() + msg.ints.size()
                 + msg.doubles.size() + msg.strs.size(),
                 path.c_str());
    }

    void loadAndBuild(const string& pcdPath, const string& wallPcdPath) {
        // Step 1: Load ground PCD
        ROS_INFO("Loading ground PCD: %s", pcdPath.c_str());
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcdPath, *cloud) == -1) {
            ROS_ERROR("Failed to load %s", pcdPath.c_str());
            return;
        }
        ROS_INFO("Loaded %lu ground points", cloud->size());

        // Outlier filtering (Statistical Outlier Removal)
        if (useOutlierFilter) {
            pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
            sor.setInputCloud(cloud);
            sor.setMeanK(sorMeanK);
            sor.setStddevMulThresh(sorStddev);
            pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
            sor.filter(*filtered);
            ROS_INFO("Ground SOR (k=%d, std=%.1f): %lu -> %lu points", sorMeanK, sorStddev, cloud->size(), filtered->size());
            cloud = filtered;
        }

        // Publish ground PCD (latched)
        {
            sensor_msgs::PointCloud2 gndMsg;
            pcl::toROSMsg(*cloud, gndMsg);
            gndMsg.header.stamp = ros::Time::now();
            gndMsg.header.frame_id = mapFrame;
            pubGroundPcd.publish(gndMsg);
            ROS_INFO("Published ground PCD (%lu points)", cloud->size());
        }

        // Dominant ground plane via RANSAC (robust to outliers/bumps).
        // Iterative refinement: RANSAC → re-fit (least-squares) on inliers.
        // When `use_ground_normal` is false we skip the estimation entirely and fall back
        // to the world-Z default (groundNormal=(0,0,1), uAxis=(1,0,0), vAxis=(0,1,0)),
        // which makes the rest of the pipeline behave like an axis-aligned world-XY grid.
        float groundPlaneD = 0.0f;  // plane: n · X + d = 0  (will populate below)
        bool  havePlane = false;
        if (useGroundNormal && cloud->size() >= 3) {
            pcl::SACSegmentation<pcl::PointXYZ> seg;
            seg.setOptimizeCoefficients(true);
            seg.setModelType(pcl::SACMODEL_PLANE);
            seg.setMethodType(pcl::SAC_RANSAC);
            seg.setDistanceThreshold(groundPlaneInlierThresh);
            seg.setMaxIterations(groundPlaneMaxIter);
            seg.setInputCloud(cloud);
            pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
            pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
            seg.segment(*inliers, *coeffs);

            if (coeffs->values.size() == 4 && !inliers->indices.empty()) {
                Eigen::Vector3f n(coeffs->values[0], coeffs->values[1], coeffs->values[2]);
                float d = coeffs->values[3];
                float nn = n.norm();
                if (nn > 1e-6f) {
                    n /= nn; d /= nn;
                    if (n.z() < 0) { n = -n; d = -d; }

                    // Refit plane using least-squares on RANSAC inliers only.
                    // Build normal equations: solve for plane n·X = c that minimizes squared distance on inliers.
                    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
                    for (int idx : inliers->indices) {
                        const auto& pt = cloud->points[idx];
                        mean += Eigen::Vector3d(pt.x, pt.y, pt.z);
                    }
                    mean /= (double)inliers->indices.size();
                    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
                    for (int idx : inliers->indices) {
                        const auto& pt = cloud->points[idx];
                        Eigen::Vector3d v(pt.x - mean.x(), pt.y - mean.y(), pt.z - mean.z());
                        cov += v * v.transpose();
                    }
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
                    Eigen::Vector3f nRefined = es.eigenvectors().col(0).cast<float>();
                    if (nRefined.z() < 0) nRefined = -nRefined;
                    nRefined.normalize();

                    groundNormal = nRefined;
                    // d such that n·X + d = 0, where the plane passes through the centroid of inliers.
                    groundPlaneD = -(groundNormal.x() * (float)mean.x()
                                   + groundNormal.y() * (float)mean.y()
                                   + groundNormal.z() * (float)mean.z());
                    groundCentroid = mean.cast<float>();
                    havePlane = true;

                    double tiltDeg = acos(std::min(1.0f, std::max(-1.0f, groundNormal.z()))) * 180.0 / M_PI;
                    Eigen::Vector3d evals = es.eigenvalues();
                    double flatness = evals(0) / (evals(2) + 1e-12);
                    ROS_INFO("Ground plane RANSAC+refit: n=(%.4f, %.4f, %.4f), d=%.4f, tilt=%.2f deg, inliers=%lu/%lu, flatness=%.2e",
                             groundNormal.x(), groundNormal.y(), groundNormal.z(),
                             groundPlaneD, tiltDeg,
                             inliers->indices.size(), cloud->size(), flatness);
                }
            }
        }
        if (!havePlane) {
            if (useGroundNormal) ROS_WARN("Ground plane fit unavailable; falling back to +Z normal.");
            else                 ROS_INFO("use_ground_normal=false → using world-Z normal, axis-aligned grid.");
            groundCentroid.setZero();  // rough fallback for visualizations
        }

        // Build orthonormal in-plane basis (uAxis, vAxis) perpendicular to the ground normal.
        // When use_ground_normal is false this collapses to (uAxis,vAxis,n) = (X,Y,Z).
        {
            Eigen::Vector3f ref = (std::fabs(groundNormal.x()) < 0.9f)
                                  ? Eigen::Vector3f(1.0f, 0.0f, 0.0f)
                                  : Eigen::Vector3f(0.0f, 1.0f, 0.0f);
            uAxis = ref - groundNormal * ref.dot(groundNormal);
            uAxis.normalize();
            vAxis = groundNormal.cross(uAxis);
            vAxis.normalize();
            // Ensure right-handed with +z hemisphere: already enforced by cross product order.
            ROS_INFO("Ground-plane basis: u=(%.4f, %.4f, %.4f)  v=(%.4f, %.4f, %.4f)  n=(%.4f, %.4f, %.4f)",
                     uAxis.x(), uAxis.y(), uAxis.z(),
                     vAxis.x(), vAxis.y(), vAxis.z(),
                     groundNormal.x(), groundNormal.y(), groundNormal.z());
        }

        // Step 1b: Load wall PCD early (needed for bounds + fill blocking)
        pcl::PointCloud<pcl::PointXYZ>::Ptr wallCloud(new pcl::PointCloud<pcl::PointXYZ>);
        bool hasWallCloud = false;
        if (!wallPcdPath.empty()) {
            if (pcl::io::loadPCDFile<pcl::PointXYZ>(wallPcdPath, *wallCloud) == -1) {
                ROS_WARN("Failed to load wall PCD: %s", wallPcdPath.c_str());
            } else if (wallCloud->empty()) {
                ROS_INFO("Wall PCD is empty (0 points), skipping wall layer");
            } else {
                ROS_INFO("Loaded %lu wall points from %s", wallCloud->size(), wallPcdPath.c_str());
                if (useOutlierFilter) {
                    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
                    sor.setInputCloud(wallCloud);
                    sor.setMeanK(sorMeanK);
                    sor.setStddevMulThresh(sorStddev);
                    pcl::PointCloud<pcl::PointXYZ>::Ptr wFiltered(new pcl::PointCloud<pcl::PointXYZ>);
                    sor.filter(*wFiltered);
                    ROS_INFO("Wall SOR (k=%d, std=%.1f): %lu -> %lu points", sorMeanK, sorStddev, wallCloud->size(), wFiltered->size());
                    *wallCloud = *wFiltered;
                }
                hasWallCloud = true;

                // Publish wall PCD as PointCloud2 (latched)
                sensor_msgs::PointCloud2 wallMsg;
                pcl::toROSMsg(*wallCloud, wallMsg);
                wallMsg.header.stamp = ros::Time::now();
                wallMsg.header.frame_id = mapFrame;
                pubWallPcd.publish(wallMsg);
                ROS_INFO("Published wall PCD (%lu points)", wallCloud->size());
            }
        }

        // Step 2: Find (u, v) bounds in the ground-plane local frame.
        // Every point X is mapped to (u·X, v·X, n·X). Grid tiles the (u, v) plane.
        auto toLocalU = [&](float x, float y, float z) {
            return uAxis.x()*x + uAxis.y()*y + uAxis.z()*z;
        };
        auto toLocalV = [&](float x, float y, float z) {
            return vAxis.x()*x + vAxis.y()*y + vAxis.z()*z;
        };
        auto toLocalN = [&](float x, float y, float z) {
            return groundNormal.x()*x + groundNormal.y()*y + groundNormal.z()*z;
        };

        double uMin = INFINITY, uMax = -INFINITY;
        double vMin = INFINITY, vMax = -INFINITY;
        int validCount = 0;
        for (const auto& pt : cloud->points) {
            if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
            // (world-z [zMin,zMax] prefilter removed — it clips a tilted ground
            //  map in the wrong frame. Height gating is done downstream in the
            //  ground-normal-local frame: toLocalN + min/max_obj_height.)
            double u = toLocalU(pt.x, pt.y, pt.z);
            double v = toLocalV(pt.x, pt.y, pt.z);
            uMin = min(uMin, u); uMax = max(uMax, u);
            vMin = min(vMin, v); vMax = max(vMax, v);
            validCount++;
        }
        if (hasWallCloud) {
            for (const auto& pt : wallCloud->points) {
                if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
                double u = toLocalU(pt.x, pt.y, pt.z);
                double v = toLocalV(pt.x, pt.y, pt.z);
                uMin = min(uMin, u); uMax = max(uMax, u);
                vMin = min(vMin, v); vMax = max(vMax, v);
            }
        }
        ROS_INFO("Valid ground points (no world-z prefilter): %d", validCount);

        // Step 3: Allocate grid in local (u, v)
        originX = uMin;
        originY = vMin;
        nx = (int)ceil((uMax - uMin) / resolution) + 1;
        ny = (int)ceil((vMax - vMin) / resolution) + 1;
        ROS_INFO("Grid (plane-local u,v): %d x %d = %d cells (res=%.3fm), u=[%.2f,%.2f], v=[%.2f,%.2f]",
                 nx, ny, nx * ny, resolution, uMin, uMax, vMin, vMax);

        floorHeight.assign(nx * ny, NAN);
        filledCells.assign(nx * ny, 0);
        occupancy.assign(nx * ny, -1);  // unknown

        // ----- Pre-build a "blocker mask" from walls so ground padding can't leak past walls. -----
        // Use the raw wall-PCD projection (with configured wallPadding radius).  This only builds
        // a temporary block mask; the authoritative wallMap / wallZmin / wallZmax are populated
        // later in Step 3.4 (same radius, so they converge to the same cells).
        vector<bool>  blockMask(nx * ny, false);
        // Track per-cell n-projection range (min / max) of wall points contributing to that
        // cell.  Used by the optional wall-proximity prune so a ground point is only kept
        // when there's a nearby wall whose height band covers the point's n value.
        vector<float> blockNmin(nx * ny, INFINITY);
        vector<float> blockNmax(nx * ny, -INFINITY);
        if (hasWallCloud) {
            int r = wallPadding;
            for (const auto& pt : wallCloud->points) {
                if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
                float u = toLocalU(pt.x, pt.y, pt.z);
                float v = toLocalV(pt.x, pt.y, pt.z);
                float n = toLocalN(pt.x, pt.y, pt.z);
                int cu = (int)floor((u - originX) / resolution);
                int cv = (int)floor((v - originY) / resolution);
                for (int ddu = -r; ddu <= r; ddu++) {
                    for (int ddv = -r; ddv <= r; ddv++) {
                        if (ddu*ddu + ddv*ddv > r*r) continue;
                        int pu = cu + ddu, pv = cv + ddv;
                        if (pu < 0 || pu >= nx || pv < 0 || pv >= ny) continue;
                        int i2 = idx(pu, pv);
                        blockMask[i2] = true;
                        if (n < blockNmin[i2]) blockNmin[i2] = n;
                        if (n > blockNmax[i2]) blockNmax[i2] = n;
                    }
                }
            }
        }

        // Gap closing: promote any non-wall cell that sits between walls within
        // `wallGapCloseDist` cells along either the u or v axis to a wall. This closes narrow
        // openings (e.g. small breaks in the wall loop) without thickening walls in open areas.
        if (wallGapCloseDist > 0 && hasWallCloud) {
            vector<bool> closed = blockMask;
            int added = 0;
            for (int cv = 0; cv < ny; cv++) {
                for (int cu = 0; cu < nx; cu++) {
                    if (closed[idx(cu, cv)]) continue;
                    bool plusU = false, minusU = false;
                    for (int d = 1; d <= wallGapCloseDist; d++) {
                        if (cu + d < nx && blockMask[idx(cu + d, cv)]) { plusU = true; break; }
                    }
                    for (int d = 1; d <= wallGapCloseDist; d++) {
                        if (cu - d >= 0 && blockMask[idx(cu - d, cv)]) { minusU = true; break; }
                    }
                    if (plusU && minusU) { closed[idx(cu, cv)] = true; added++; continue; }
                    bool plusV = false, minusV = false;
                    for (int d = 1; d <= wallGapCloseDist; d++) {
                        if (cv + d < ny && blockMask[idx(cu, cv + d)]) { plusV = true; break; }
                    }
                    for (int d = 1; d <= wallGapCloseDist; d++) {
                        if (cv - d >= 0 && blockMask[idx(cu, cv - d)]) { minusV = true; break; }
                    }
                    if (plusV && minusV) { closed[idx(cu, cv)] = true; added++; }
                }
            }
            ROS_INFO("Wall gap-close (≤%d cells on u or v): %d cells promoted to walls",
                     wallGapCloseDist, added);
            blockMask.swap(closed);
        }

        // Bresenham line-of-sight: does the integer line from (u0,v0) to (u1,v1) cross a wall cell?
        // Endpoints excluded so a ground point near a wall can still populate its own source cell.
        auto crossesWall = [&](int u0, int v0, int u1, int v1) -> bool {
            int du = std::abs(u1 - u0), dv = std::abs(v1 - v0);
            int su = (u0 < u1) ? 1 : -1;
            int sv = (v0 < v1) ? 1 : -1;
            int err = du - dv;
            int u = u0, v = v0;
            while (u != u1 || v != v1) {
                int e2 = 2 * err;
                if (e2 > -dv) { err -= dv; u += su; }
                if (e2 <  du) { err += du; v += sv; }
                if (u == u1 && v == v1) break;
                if (u >= 0 && u < nx && v >= 0 && v < ny && blockMask[idx(u, v)]) return true;
            }
            return false;
        };

        // Flood-fill from the ground centroid through non-wall cells: defines the allowed
        // "inside-the-track" region.  Ground PCD points outside this region (e.g. floor noise
        // beyond the outer wall) are rejected even though they are otherwise valid ground.
        vector<bool> insideMask(nx * ny, false);
        if (hasWallCloud && groundFloodInsideOnly) {
            float uC = uAxis.dot(groundCentroid);
            float vC = vAxis.dot(groundCentroid);
            int seedU = (int)floor((uC - originX) / resolution);
            int seedV = (int)floor((vC - originY) / resolution);
            if (seedU >= 0 && seedU < nx && seedV >= 0 && seedV < ny
                && !blockMask[idx(seedU, seedV)]) {
                deque<int> q;
                q.push_back(idx(seedU, seedV));
                insideMask[idx(seedU, seedV)] = true;
                const int dU[4] = {1, -1, 0,  0};
                const int dV[4] = {0,  0, 1, -1};
                int inCnt = 1;
                while (!q.empty()) {
                    int ci = q.front(); q.pop_front();
                    int cu = ci % nx, cv = ci / nx;
                    for (int k = 0; k < 4; k++) {
                        int nu = cu + dU[k], nv = cv + dV[k];
                        if (nu < 0 || nu >= nx || nv < 0 || nv >= ny) continue;
                        int ni = idx(nu, nv);
                        if (insideMask[ni] || blockMask[ni]) continue;
                        insideMask[ni] = true;
                        q.push_back(ni);
                        inCnt++;
                    }
                }
                ROS_INFO("Inside flood-fill from (%.2f, %.2f) = cell (%d, %d): %d cells reachable",
                         uC, vC, seedU, seedV, inCnt);
            } else {
                ROS_WARN("Ground centroid falls in a wall cell; flood-fill skipped, all non-wall cells allowed.");
                for (int i = 0; i < nx * ny; i++) if (!blockMask[i]) insideMask[i] = true;
            }
        } else {
            // Either no wall cloud, or flood gating disabled → allow padding everywhere
            std::fill(insideMask.begin(), insideMask.end(), true);
        }

        // Per-cell: collect n-projection values for the samples that land in each (u, v) cell.
        // Padding skips target cells that are walls OR require crossing a wall to reach,
        // and any target cell outside the flood-fill insideMask.
        const int proxCellsR = (resolution > 0 && wallProximityPrune)
                               ? (int)std::ceil(wallProximityDist / resolution) : 0;
        int proxRejected = 0, proxKept = 0;
        vector<vector<float>> cellProj(nx * ny);
        int gr = groundPadding;
        for (const auto& pt : cloud->points) {
            if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
            // (world-z [zMin,zMax] prefilter removed — see extent loop above.
            //  On a tilted map this clipped real floor points in the wrong
            //  frame, which left holes in floorHeight → the detection zone
            //  blinked out. Use the ground-normal projection n below instead.)

            float u = toLocalU(pt.x, pt.y, pt.z);
            float v = toLocalV(pt.x, pt.y, pt.z);
            float n = toLocalN(pt.x, pt.y, pt.z);
            int cu = (int)floor((u - originX) / resolution);
            int cv = (int)floor((v - originY) / resolution);
            // Ground point must land inside the flood-filled region (and not in a wall cell).
            if (cu < 0 || cu >= nx || cv < 0 || cv >= ny) continue;
            if (blockMask[idx(cu, cv)] || !insideMask[idx(cu, cv)]) continue;

            // Optional proximity prune: require a wall within proxCellsR (u-v distance) whose
            // n-range includes n ± wallProximityHeightTol. Rejects isolated floor noise in
            // open space and keeps behavior height-aware (bridge ground doesn't match ground
            // walls below it, and vice versa).
            if (wallProximityPrune) {
                bool compatibleWallNear = false;
                int R2 = proxCellsR * proxCellsR;
                for (int dv2 = -proxCellsR; dv2 <= proxCellsR && !compatibleWallNear; dv2++) {
                    int nv2 = cv + dv2;
                    if (nv2 < 0 || nv2 >= ny) continue;
                    for (int du2 = -proxCellsR; du2 <= proxCellsR; du2++) {
                        if (du2*du2 + dv2*dv2 > R2) continue;
                        int nu2 = cu + du2;
                        if (nu2 < 0 || nu2 >= nx) continue;
                        int ni2 = idx(nu2, nv2);
                        if (!blockMask[ni2]) continue;
                        if (n < blockNmin[ni2] - (float)wallProximityHeightTol) continue;
                        if (n > blockNmax[ni2] + (float)wallProximityHeightTol) continue;
                        compatibleWallNear = true; break;
                    }
                }
                if (!compatibleWallNear) { proxRejected++; continue; }
                proxKept++;
            }
            for (int ddu = -gr; ddu <= gr; ddu++) {
                for (int ddv = -gr; ddv <= gr; ddv++) {
                    if (ddu*ddu + ddv*ddv > gr*gr) continue;
                    int pu = cu + ddu, pv = cv + ddv;
                    if (pu < 0 || pu >= nx || pv < 0 || pv >= ny) continue;
                    if (blockMask[idx(pu, pv)]) continue;          // target is wall
                    if (!insideMask[idx(pu, pv)]) continue;        // target is outside flood region
                    if (ddu != 0 || ddv != 0) {
                        if (crossesWall(cu, cv, pu, pv)) continue; // path crosses wall
                    }
                    cellProj[idx(pu, pv)].push_back(n);
                }
            }
        }
        if (wallProximityPrune) {
            ROS_INFO("Wall proximity prune (D≤%.2fm, hTol=%.2fm): kept %d, rejected %d",
                     wallProximityDist, wallProximityHeightTol, proxKept, proxRejected);
        }
        // Multi-floor layer allocation (cluster by gap along n within each cell).
        // floorHeight / multiFloors now store n-projection values in the plane-local frame.
        multiFloors.assign((size_t)nx * ny * maxFloorLayers, NAN);

        for (int i = 0; i < nx * ny; i++) {
            if (cellProj[i].empty()) continue;
            auto& projs = cellProj[i];
            sort(projs.begin(), projs.end());

            vector<pair<double, int>> layerMeans;  // (sum, count) of n-projections
            double runSum = projs[0];
            int    runCnt = 1;
            float  prev   = projs[0];
            for (size_t j = 1; j < projs.size(); j++) {
                if (projs[j] - prev > floorLayerGap) {
                    layerMeans.emplace_back(runSum, runCnt);
                    runSum = projs[j]; runCnt = 1;
                } else {
                    runSum += projs[j]; runCnt++;
                }
                prev = projs[j];
            }
            layerMeans.emplace_back(runSum, runCnt);

            int nLayers = min((int)layerMeans.size(), maxFloorLayers);
            for (int l = 0; l < nLayers; l++) {
                float mu = (float)(layerMeans[l].first / layerMeans[l].second);
                multiFloors[i * maxFloorLayers + l] = mu;  // n-projection at layer mean
            }

            floorHeight[i] = multiFloors[i * maxFloorLayers];
            occupancy[i] = 0;
        }
        int multiCells = 0;
        for (int i = 0; i < nx * ny; i++) {
            int cnt = 0;
            for (int l = 0; l < maxFloorLayers; l++) {
                if (!std::isnan(multiFloors[i * maxFloorLayers + l])) cnt++;
            }
            if (cnt > 1) multiCells++;
        }
        ROS_INFO("Multi-floor: %d cells with >1 layer (n-axis gap=%.2fm, max=%d)",
                 multiCells, floorLayerGap, maxFloorLayers);
        cellProj.clear();

        // Count populated cells
        int populated = 0;
        for (int i = 0; i < nx * ny; i++) {
            if (!isnan(floorHeight[i])) populated++;
        }
        ROS_INFO("Populated cells: %d / %d", populated, nx * ny);

        // Step 3.4: Project wall points to grid in (u, v); wall "z range" is stored as
        // n-projection range in the plane-local frame.
        wallMap.assign(nx * ny, false);
        wallZmin.assign(nx * ny, NAN);
        wallZmax.assign(nx * ny, NAN);
        int wallCount = 0;
        if (hasWallCloud) {
            vector<vector<float>> wallCellN(nx * ny);
            int r = wallPadding;
            for (const auto& pt : wallCloud->points) {
                if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
                float u = toLocalU(pt.x, pt.y, pt.z);
                float v = toLocalV(pt.x, pt.y, pt.z);
                float n = toLocalN(pt.x, pt.y, pt.z);
                int cu = (int)floor((u - originX) / resolution);
                int cv = (int)floor((v - originY) / resolution);
                for (int ddu = -r; ddu <= r; ddu++) {
                    for (int ddv = -r; ddv <= r; ddv++) {
                        if (ddu*ddu + ddv*ddv > r*r) continue;
                        int pu = cu + ddu, pv = cv + ddv;
                        if (pu < 0 || pu >= nx || pv < 0 || pv >= ny) continue;
                        wallCellN[idx(pu, pv)].push_back(n);
                    }
                }
            }
            for (int i = 0; i < nx * ny; i++) {
                if (wallCellN[i].empty()) continue;
                wallMap[i] = true;
                wallCount++;
                wallZmin[i] = *min_element(wallCellN[i].begin(), wallCellN[i].end());
                wallZmax[i] = *max_element(wallCellN[i].begin(), wallCellN[i].end());
                floorHeight[i] = wallZmax[i];
                occupancy[i] = 0;
            }
        }
        ROS_INFO("Wall cells from PCD: %d", wallCount);

        wallOriginal = wallMap;  // save before padding
        ROS_INFO("Wall cells (wall_padding=%d cells): %d", wallPadding, wallCount);

        // Step 3.4b: Extra wall dilation [m] (BFS, single pass O(N))
        // Propagate wallZmin/wallZmax so padded cells know the wall's height
        int wallPadCells = (resolution > 0) ? (int)ceil(wallExtraPaddingM / resolution) : 0;
        if (wallPadCells > 0 && wallCount > 0) {
            vector<int> dist(nx * ny, INT_MAX);
            deque<int> q;
            for (int i = 0; i < nx * ny; i++) {
                if (wallMap[i]) { dist[i] = 0; q.push_back(i); }
            }
            int paddedCount = 0;
            while (!q.empty()) {
                int ci = q.front(); q.pop_front();
                if (dist[ci] >= wallPadCells) continue;
                int cx = ci % nx, cy = ci / nx;
                for (int ddx = -1; ddx <= 1; ddx++) {
                    for (int ddy = -1; ddy <= 1; ddy++) {
                        if (ddx == 0 && ddy == 0) continue;
                        int nbx = cx + ddx, nby = cy + ddy;
                        if (nbx < 0 || nbx >= nx || nby < 0 || nby >= ny) continue;
                        int ni = idx(nbx, nby);
                        if (dist[ni] <= dist[ci] + 1) continue;
                        dist[ni] = dist[ci] + 1;
                        if (!wallMap[ni]) {
                            wallMap[ni] = true;
                            // Propagate wall z-range from source cell
                            wallZmin[ni] = wallZmin[ci];
                            wallZmax[ni] = wallZmax[ci];
                            paddedCount++;
                        }
                        q.push_back(ni);
                    }
                }
            }
            ROS_INFO("Wall padding: %.2fm = %d cells -> %d extra (total %d)",
                     wallExtraPaddingM, wallPadCells, paddedCount, wallCount + paddedCount);
        }

        // Step 3.5: Fill holes inside the track region only.
        // Constrained to insideMask so filling cannot spread past walls. Threshold kept at
        // 4-neighbor majority — lowering it over-fills narrow passages / non-drivable pockets.
        int dx8[] = {-1, 0, 1, -1, 1, -1, 0, 1};
        int dy8[] = {-1, -1, -1, 0, 0, 1, 1, 1};
        int totalFilled = 0;
        for (int iter = 0; iter < fillIters; iter++) {
            vector<float> filled = floorHeight;
            int fillCount = 0;
            for (int x = 1; x < nx - 1; x++) {
                for (int y = 1; y < ny - 1; y++) {
                    int i = idx(x, y);
                    if (!isnan(floorHeight[i])) continue;
                    if (wallMap[i]) continue;            // don't fill wall cells
                    if (!insideMask[i]) continue;        // only fill inside-track holes
                    // Average ground neighbors only — wall cells carry wallZmax as floorHeight,
                    // which would otherwise pull the filled value up to wall height.
                    float sum = 0;
                    int cnt = 0;
                    for (int d = 0; d < 8; d++) {
                        int ni = idx(x + dx8[d], y + dy8[d]);
                        if (wallMap[ni]) continue;
                        float h = floorHeight[ni];
                        if (!isnan(h)) { sum += h; cnt++; }
                    }
                    if (cnt >= 4) {
                        filled[i] = sum / cnt;
                        filledCells[i] = 1;
                        // Mirror into multiFloors[layer 0] so multi-floor consumers (detection
                        // zone viz, per-cell layer queries) see the filled value instead of NaN.
                        if (maxFloorLayers > 0 && !multiFloors.empty()) {
                            multiFloors[i * maxFloorLayers + 0] = filled[i];
                        }
                        fillCount++;
                    }
                }
            }
            floorHeight = filled;
            for (int i = 0; i < nx * ny; i++) {
                if (!isnan(floorHeight[i])) occupancy[i] = 0;
            }
            totalFilled += fillCount;
            if (fillCount == 0) {
                ROS_INFO("Fill done after %d iters, total %d holes filled", iter, totalFilled);
                break;
            }
        }
        if (totalFilled > 0)
            ROS_INFO("Fill: %d iterations, %d holes filled", fillIters, totalFilled);

        ROS_INFO("2.5D map built: %d x %d", nx, ny);
    }

    void publish() {
        if (nx == 0 || ny == 0) return;

        ros::Time now = ros::Time::now();

        // OccupancyGrid origin encodes the ground-plane local frame:
        //   - position = world coords of cell (0, 0) corner on the plane
        //                = uAxis * originX + vAxis * originY  (+ mapZpos * n for any lift)
        //   - orientation = rotation {world X,Y,Z → u,v,n}
        Eigen::Matrix3f R;
        R.col(0) = uAxis;
        R.col(1) = vAxis;
        R.col(2) = groundNormal;
        Eigen::Quaternionf q(R);
        Eigen::Vector3f gridOrigin = uAxis * (float)originX
                                    + vAxis * (float)originY
                                    + groundNormal * (float)mapZpos;

        nav_msgs::OccupancyGrid gridMsg;
        gridMsg.header.stamp = now;
        gridMsg.header.frame_id = mapFrame;
        gridMsg.info.width = nx;
        gridMsg.info.height = ny;
        gridMsg.info.resolution = resolution;
        gridMsg.info.origin.position.x = gridOrigin.x();
        gridMsg.info.origin.position.y = gridOrigin.y();
        gridMsg.info.origin.position.z = gridOrigin.z();
        gridMsg.info.origin.orientation.x = q.x();
        gridMsg.info.origin.orientation.y = q.y();
        gridMsg.info.origin.orientation.z = q.z();
        gridMsg.info.origin.orientation.w = q.w();
        gridMsg.data.resize(nx * ny);

        // UGV occupancy (wall filtered)
        for (int i = 0; i < nx * ny; i++) {
            if (occupancy[i] == -1) {
                gridMsg.data[i] = -1;
            } else if (wallMap[i]) {
                gridMsg.data[i] = 100;
            } else {
                gridMsg.data[i] = 0;
            }
        }
        pubMapUGV.publish(gridMsg);

        // Floor height visualization
        {
            float vMin = INFINITY, vMax = -INFINITY;
            for (int i = 0; i < nx * ny; i++) {
                if (isnan(floorHeight[i])) continue;
                vMin = min(vMin, floorHeight[i]);
                vMax = max(vMax, floorHeight[i]);
            }
            for (int i = 0; i < nx * ny; i++) {
                if (isnan(floorHeight[i])) {
                    gridMsg.data[i] = -1;
                } else {
                    float norm = (floorHeight[i] - vMin) / (vMax - vMin + 1e-6f);
                    gridMsg.data[i] = (int)(norm * 98);
                }
            }
            pubMapFloor.publish(gridMsg);
        }

        // HeightMap message (with multi-floor)
        {
            ra_track::HeightMap hMsg;
            hMsg.header = gridMsg.header;
            hMsg.info = gridMsg.info;
            hMsg.bottom.resize(nx * ny);
            hMsg.top.resize(nx * ny);
            for (int i = 0; i < nx * ny; i++) {
                hMsg.bottom[i] = floorHeight[i];
                hMsg.top[i] = NAN;
            }
            hMsg.max_layers = maxFloorLayers;
            hMsg.floors = multiFloors;
            hMsg.wall_z_min = wallZmin;
            hMsg.wall_z_max = wallZmax;
            hMsg.filled = filledCells;
            hMsg.ground_normal.x = groundNormal.x();
            hMsg.ground_normal.y = groundNormal.y();
            hMsg.ground_normal.z = groundNormal.z();
            pubHeightMap.publish(hMsg);
        }

        // Detection zone visualization: emit two sheets (floor + minH/maxH) parallel to the ground plane.
        // Cells are tiled in (u, v); world position for cell (cu, cv) at layer n-value f is
        //   uAxis * (originX + (cu+0.5)*res) + vAxis * (originY + (cv+0.5)*res) + n * (f + h).
        {
            pcl::PointCloud<pcl::PointXYZI> zone;
            for (int cu = 0; cu < nx; cu++) {
                for (int cv = 0; cv < ny; cv++) {
                    int i = idx(cu, cv);
                    int nLay = (maxFloorLayers > 0 && !multiFloors.empty()) ? maxFloorLayers : 1;
                    for (int l = 0; l < nLay; l++) {
                        float fN;
                        if (nLay > 1) {
                            fN = multiFloors[i * maxFloorLayers + l];
                        } else {
                            if (wallMap[i]) continue;  // single-floor wall cell → skip
                            fN = floorHeight[i];
                        }
                        if (std::isnan(fN)) continue;
                        // Skip floor layers inside wall n-range (for multi-floor near walls)
                        if (wallMap[i] && !std::isnan(wallZmin[i])) {
                            if (fN >= wallZmin[i] && fN <= wallZmax[i]) continue;
                        }
                        float localU = originX + (cu + 0.5f) * resolution;
                        float localV = originY + (cv + 0.5f) * resolution;
                        Eigen::Vector3f worldBase = uAxis * localU + vAxis * localV;
                        Eigen::Vector3f pLoW = worldBase + groundNormal * (fN + (float)detZoneMinH);
                        Eigen::Vector3f pHiW = worldBase + groundNormal * (fN + (float)detZoneMaxH);
                        pcl::PointXYZI pLo;
                        pLo.x = pLoW.x(); pLo.y = pLoW.y(); pLo.z = pLoW.z();
                        pLo.intensity = 0;
                        zone.points.push_back(pLo);
                        pcl::PointXYZI pHi;
                        pHi.x = pHiW.x(); pHi.y = pHiW.y(); pHi.z = pHiW.z();
                        pHi.intensity = 1;
                        zone.points.push_back(pHi);
                    }
                }
            }
            zone.width = zone.points.size();
            zone.height = 1;
            zone.is_dense = true;
            sensor_msgs::PointCloud2 zoneMsg;
            pcl::toROSMsg(zone, zoneMsg);
            zoneMsg.header.stamp = now;
            zoneMsg.header.frame_id = mapFrame;
            pubDetZone.publish(zoneMsg);
            ROS_INFO("Detection zone published: %lu points", zone.points.size());
        }

        // WallGrid (wall.pcd cells = 100, others = 0)
        {
            nav_msgs::OccupancyGrid wMsg;
            wMsg.header = gridMsg.header;
            wMsg.info = gridMsg.info;
            wMsg.data.resize(nx * ny);
            for (int i = 0; i < nx * ny; i++) {
                wMsg.data[i] = wallMap[i] ? 100 : 0;
            }
            pubWallGrid.publish(wMsg);
        }

        // Wall padding zone visualization (PointCloud2)
        // intensity: 0 = padded zone, 1 = original wall
        {
            pcl::PointCloud<pcl::PointXYZI> wpVis;
            for (int cu = 0; cu < nx; cu++) {
                for (int cv = 0; cv < ny; cv++) {
                    int i = idx(cu, cv);
                    if (!wallMap[i]) continue;
                    float localU = originX + (cu + 0.5f) * resolution;
                    float localV = originY + (cv + 0.5f) * resolution;
                    float localN = isnan(floorHeight[i]) ? 0.0f : floorHeight[i];
                    Eigen::Vector3f w = uAxis * localU + vAxis * localV + groundNormal * localN;
                    pcl::PointXYZI pt;
                    pt.x = w.x(); pt.y = w.y(); pt.z = w.z();
                    pt.intensity = wallOriginal[i] ? 1.0f : 0.0f;
                    wpVis.points.push_back(pt);
                }
            }
            wpVis.width = wpVis.points.size();
            wpVis.height = 1;
            wpVis.is_dense = true;
            sensor_msgs::PointCloud2 wpMsg;
            pcl::toROSMsg(wpVis, wpMsg);
            wpMsg.header.stamp = now;
            wpMsg.header.frame_id = mapFrame;
            pubWallPadVis.publish(wpMsg);
            int origCnt = 0, padCnt = 0;
            for (const auto& p : wpVis.points) { if (p.intensity > 0.5f) origCnt++; else padCnt++; }
            ROS_INFO("Wall padding vis: %d original + %d padded = %lu total",
                     origCnt, padCnt, wpVis.points.size());
        }

        // Ground-plane pose for visualization: centered at ground centroid.
        // Oriented so the pose's +x axis = groundNormal (rviz Pose display draws its arrow
        // along +x, so the arrow stands upright along the plane normal).
        //   +x → groundNormal   (arrow direction shown by rviz)
        //   +y → uAxis          (in-plane, right-handed)
        //   +z → vAxis
        // Cyclic permutation of a right-handed basis, so the frame stays right-handed.
        {
            Eigen::Matrix3f Rpose;
            Rpose.col(0) = groundNormal;
            Rpose.col(1) = uAxis;
            Rpose.col(2) = vAxis;
            Eigen::Quaternionf qpose(Rpose);
            geometry_msgs::PoseStamped ps;
            ps.header.stamp = now;
            ps.header.frame_id = mapFrame;
            ps.pose.position.x = groundCentroid.x();
            ps.pose.position.y = groundCentroid.y();
            ps.pose.position.z = groundCentroid.z();
            ps.pose.orientation.x = qpose.x();
            ps.pose.orientation.y = qpose.y();
            ps.pose.orientation.z = qpose.z();
            ps.pose.orientation.w = qpose.w();
            pubGroundPose.publish(ps);
            double tiltDeg = std::acos(std::min(1.0f, std::max(-1.0f, groundNormal.z())))
                             * 180.0 / M_PI;
            ROS_INFO("Ground plane pose: centroid=(%.2f, %.2f, %.2f), tilt=%.2f deg",
                     groundCentroid.x(), groundCentroid.y(), groundCentroid.z(), tiltDeg);
        }

        ROS_INFO("Published all maps");
    }

    void saveToFiles() {
        ROS_INFO("Saving maps to: %s", saveDir.c_str());

        // --- Occupancy Grid PGM + YAML ---
        {
            vector<uint8_t> img(nx * ny);
            for (int i = 0; i < nx * ny; i++) {
                int x = i % nx, y = i / nx;
                int fi = x + (ny - 1 - y) * nx;  // flip vertically
                if (occupancy[fi] == -1) img[i] = 205;
                else if (wallMap[fi]) img[i] = 0;
                else img[i] = 254;
            }
            string pgm = saveDir + "/occupancy_grid.pgm";
            ofstream pf(pgm, ios::binary);
            pf << "P5\n" << nx << " " << ny << "\n255\n";
            pf.write((char*)img.data(), img.size());
            pf.close();

            string yml = saveDir + "/occupancy_grid.yaml";
            ofstream yf(yml);
            yf << "image: occupancy_grid.pgm\n";
            yf << "resolution: " << resolution << "\n";
            yf << "origin: [" << originX << ", " << originY << ", 0.0]\n";
            yf << "negate: 0\n";
            yf << "occupied_thresh: 0.65\n";
            yf << "free_thresh: 0.196\n";
            yf.close();
            ROS_INFO("Saved: %s", pgm.c_str());
        }

        // --- Wall Grid PGM + YAML ---
        {
            vector<uint8_t> img(nx * ny);
            for (int i = 0; i < nx * ny; i++) {
                int x = i % nx, y = i / nx;
                int fi = x + (ny - 1 - y) * nx;
                img[i] = wallMap[fi] ? 0 : 254;
            }
            string pgm = saveDir + "/wall_grid.pgm";
            ofstream pf(pgm, ios::binary);
            pf << "P5\n" << nx << " " << ny << "\n255\n";
            pf.write((char*)img.data(), img.size());
            pf.close();

            string yml = saveDir + "/wall_grid.yaml";
            ofstream yf(yml);
            yf << "image: wall_grid.pgm\n";
            yf << "resolution: " << resolution << "\n";
            yf << "origin: [" << originX << ", " << originY << ", 0.0]\n";
            yf << "negate: 0\n";
            yf << "occupied_thresh: 0.65\n";
            yf << "free_thresh: 0.196\n";
            yf.close();
            ROS_INFO("Saved: %s", pgm.c_str());
        }

        // --- Height Map (raw float32 binary + YAML) ---
        {
            string bin = saveDir + "/height_map.bin";
            ofstream bf(bin, ios::binary);
            bf.write((char*)floorHeight.data(), floorHeight.size() * sizeof(float));
            bf.close();

            float vMin = INFINITY, vMax = -INFINITY;
            double vSum = 0; int vCnt = 0;
            for (int i = 0; i < nx * ny; i++) {
                if (isnan(floorHeight[i])) continue;
                vMin = min(vMin, floorHeight[i]);
                vMax = max(vMax, floorHeight[i]);
                vSum += floorHeight[i]; vCnt++;
            }

            string yml = saveDir + "/height_map.yaml";
            ofstream yf(yml);
            yf << "description: Floor height [m]\n";
            yf << "file: height_map.bin\n";
            yf << "width: " << nx << "\n";
            yf << "height: " << ny << "\n";
            yf << "resolution: " << resolution << "\n";
            yf << "origin: [" << originX << ", " << originY << ", 0.0]\n";
            yf << "dtype: float32\n";
            yf << "nan_value: NaN (no data)\n";
            if (vCnt > 0) {
                yf << "stats:\n";
                yf << "  min: " << vMin << "\n";
                yf << "  max: " << vMax << "\n";
                yf << "  mean: " << (vSum / vCnt) << "\n";
                yf << "  valid_cells: " << vCnt << "\n";
            }
            yf.close();

            // Visualization PNG (JET colormap)
            vector<uint8_t> vis(nx * ny * 3, 0);
            for (int i = 0; i < nx * ny; i++) {
                int x = i % nx, y = i / nx;
                int fi = x + (ny - 1 - y) * nx;
                if (isnan(floorHeight[fi])) continue;
                float norm = (vMax > vMin) ? (floorHeight[fi] - vMin) / (vMax - vMin) : 0;
                // Simple JET: blue(0) -> cyan -> green -> yellow -> red(1)
                float r, g, b;
                if (norm < 0.25f) { r = 0; g = 4*norm; b = 1; }
                else if (norm < 0.5f) { r = 0; g = 1; b = 1 - 4*(norm-0.25f); }
                else if (norm < 0.75f) { r = 4*(norm-0.5f); g = 1; b = 0; }
                else { r = 1; g = 1 - 4*(norm-0.75f); b = 0; }
                vis[i*3+0] = (uint8_t)(b * 255);  // BGR for PGM... actually PPM
                vis[i*3+1] = (uint8_t)(g * 255);
                vis[i*3+2] = (uint8_t)(r * 255);
            }
            string ppm = saveDir + "/height_map_vis.ppm";
            ofstream vf(ppm, ios::binary);
            vf << "P6\n" << nx << " " << ny << "\n255\n";
            vf.write((char*)vis.data(), vis.size());
            vf.close();
            ROS_INFO("Saved: %s + %s", bin.c_str(), ppm.c_str());
        }

        ROS_INFO("All maps saved to %s", saveDir.c_str());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "map");
    DirectMapNode node;
    ros::spin();
    return 0;
}
