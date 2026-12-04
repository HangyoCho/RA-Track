#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Image.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <dynamic_reconfigure/server.h>
#include <dynamic_reconfigure/Config.h>
#include <ros/package.h>
#include <fstream>
#include <ra_track/DetectionConfig.h>
#include <memory>
#include <visualization_msgs/MarkerArray.h>
#include <ra_track/HeightMap.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/conditional_euclidean_clustering.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <tf2_ros/transform_listener.h>
#include <pcl_ros/transforms.h>
#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <deque>
#include <map>
#include <numeric>
#include <functional>
#include <queue>
#include <utility>
#include <mutex>

using namespace std;

class DetectionNode {
private:
    ros::NodeHandle nh;
    ros::Subscriber subScan, subHeightMap, subSlopeMap, subWallGrid, subPose, subOdom;
    ros::Subscriber subMapZoneUpdates;  // listens to map_conv's parameter_updates
    ros::Publisher pubFiltered, pubObjects, pubMarkers, pubGroundMask, pubHeightPass, pubDetZone;

    tf2_ros::Buffer tfBuffer{ros::Duration(60.0)};  // 60 s history (default 10 s)
    tf2_ros::TransformListener tfListener;

    bool hasHeightMap = false, hasWallGrid = false;
    mutex mapMutex;
    int mapW = 0, mapH = 0;
    double mapRes = 0, mapOriginX = 0, mapOriginY = 0;
    vector<float> floorHeight;
    int maxLayers = 0;
    vector<float> multiFloors;  // packed: cell * maxLayers + layer
    vector<float> wallZmin, wallZmax;  // wall z range per cell
    vector<uint8_t> filledCells;  // 1 = hole-filled (interpolated ground)
    vector<bool> wallCells;   // from wallGrid topic (wall.pcd)
    vector<bool> groundMask;  // true = valid ground cell (not wall, not padded)
    Eigen::Vector3f groundNormal = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    Eigen::Vector3f uAxis = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    Eigen::Vector3f vAxis = Eigen::Vector3f(0.0f, 1.0f, 0.0f);
    Eigen::Vector3f gridOriginWorld = Eigen::Vector3f::Zero();  // world coords of (localU, localV, localN) = (originX, originY, 0)

    int accumFrames;
    std::deque<pcl::PointCloud<pcl::PointXYZI>::Ptr> scanBuffer;

    double minObjHeight;
    double objHeightThickness;     // detection zone thickness: max = min + thickness
    double maxObjHeight;           // derived = minObjHeight + objHeightThickness
    double clusterTol;
    int clusterMinPts;
    int clusterMaxPts;
    double maxClusterXY;
    double minClusterXY;
    double minClusterZ;
    double rangeZDisableDist;
    double clusterMergeDist;
    double ransacDistThresh;
    bool   ransacEnable;
    double filledHeightMargin;  // extra margin for hole-filled cells
    double ceilingMargin;       // reject points within this distance below a ceiling/bridge
    double voxelLeaf;           // voxel downsample before clustering [m], 0=disable
    int maxFilteredPts;         // cap filtered points to prevent clustering explosion
    string mapFrame;
    string baseFrame;           // ego frame for range-adaptive distance lookup

    bool   rangeAdaptiveEnable;
    double rangeAdaptiveRefDist;   // [m] reference distance where clusterMinPts is the cutoff
    int    rangeAdaptiveMinPtsFar; // floor for very-far clusters

    bool   sorEnable;
    int    sorMeanK;
    double sorStddev;

    bool   twoStageEnable;
    int    twoStageStage1MinPts;       // EC min_size used in stage1 (smaller than clusterMinPts)
    double twoStageMaxFragmentXY;      // [m] drop pre-merge clusters whose extent exceeds this

    bool   intensityFilterEnable;
    double intensityMaxMean;   // drop if mean(I) > this
    double intensityMinStd;    // and std(I)  < this   (both must hold to drop)

    string measurementPointMode;
    double closestPointBand;   // [m] include points within (closest + band) for closest-point centroid
    double boxFitLength;       // [m] known target length (along principal axis)
    double boxFitWidth;        // [m] known target width  (perpendicular axis)

    bool   adaptiveTolEnable;
    double adaptiveTolBase;    // [m] tolerance at ego (d=0)
    double adaptiveTolSlope;   // [m/m] linear growth per metre of range
    double adaptiveTolMax;     // [m] hard upper bound (kdtree search radius cap)

    bool   rangeImageEnable;
    double rangeImageVertResDeg;      // [deg] vertical angular resolution per ring
    double rangeImageHorizResDeg;     // [deg] horizontal angular resolution per firing
    double rangeImageHorizFovDeg;     // [deg] total horizontal FOV (360 = panoramic, smaller crops front)
    double rangeImageAngleThreshDeg;  // [deg] α threshold above which neighbours co-cluster
    double rangeImageVertFovDeg;      // [deg] full vertical FOV (centred about elev=0); Airy 96ch = 90°
    bool   publishRangeImage;         // publish depth + labelled cluster image for debugging
    std::string lidarFrameOverride;   // explicit sensor frame for range-image TF lookup; empty = use msg->frame_id

    bool   trailFilterEnable = false; // master on/off
    double trailFilterAngleDeg = 10.0;// α threshold; smaller = more aggressive

    std::unique_ptr<dynamic_reconfigure::Server<ra_track::DetectionConfig>> dynServer;

    bool   publishScanOccupancy;
    double scanOccResolution;
    double scanOccRange;
    ros::Publisher pubScanOcc;

    std::string poseTopic;      // empty = disabled
    std::string odomTopic;      // empty = disabled (alternative payload type)
    std::string poseChildFrame; // child frame the pose describes (e.g. "imu")

    int                rangeImgRows = 0, rangeImgCols = 0;
    std::vector<float> rangeImgDepth;   // per-cell range [m]; 0 = empty
    std::vector<int>   rangeImgLabels;  // per-cell BFS label; -1 = empty, -2 = dropped by min/max
    ros::Publisher pubRangeImgDepth;
    ros::Publisher pubRangeImgLabels;

public:
    DetectionNode() : tfListener(tfBuffer) {
        ros::NodeHandle pnh("~");
        minObjHeight     = pnh.param("min_obj_height", 0.1);
        if (pnh.hasParam("max_obj_height")) {
            maxObjHeight = pnh.param("max_obj_height", 1.5);
        } else if (pnh.hasParam("obj_height_thickness")) {
            maxObjHeight = minObjHeight + pnh.param("obj_height_thickness", 0.36);
        } else {
            maxObjHeight = 1.5;
        }
        objHeightThickness = maxObjHeight - minObjHeight;
        clusterTol       = pnh.param("cluster_tolerance", 0.15);
        clusterMinPts    = pnh.param("cluster_min_points", 10);
        clusterMaxPts    = pnh.param("cluster_max_points", 5000);
        maxClusterXY     = pnh.param("max_cluster_xy", 1.0);
        minClusterXY     = pnh.param("min_cluster_xy", 0.0);
        minClusterZ      = pnh.param("min_cluster_z", 0.03);
        rangeZDisableDist = pnh.param("range_z_disable_dist", 8.0);
        clusterMergeDist = pnh.param("cluster_merge_dist", 0.3);
        ransacDistThresh   = pnh.param("ransac_dist_thresh", 0.03);
        ransacEnable       = pnh.param("ransac_enable", false);
        filledHeightMargin = pnh.param("filled_height_margin", 0.05);
        ceilingMargin      = pnh.param("ceiling_margin", 0.3);
        voxelLeaf          = pnh.param("voxel_leaf", 0.03);
        maxFilteredPts     = pnh.param("max_filtered_pts", 5000);
        accumFrames        = pnh.param("accum_frames", 1);
        mapFrame           = pnh.param("map_frame", string("map"));
        baseFrame          = pnh.param("base_frame", string("base_link"));

        rangeAdaptiveEnable    = pnh.param("range_adaptive_enable", false);
        rangeAdaptiveRefDist   = pnh.param("range_adaptive_ref_dist", 5.0);
        rangeAdaptiveMinPtsFar = pnh.param("range_adaptive_min_pts_far", 3);

        sorEnable = pnh.param("cluster_sor_enable", false);
        sorMeanK  = pnh.param("cluster_sor_mean_k", 8);
        sorStddev = pnh.param("cluster_sor_stddev", 1.5);

        twoStageEnable          = pnh.param("two_stage_enable", false);
        twoStageStage1MinPts    = pnh.param("two_stage_stage1_min_pts", 3);
        twoStageMaxFragmentXY   = pnh.param("two_stage_max_fragment_xy", 0.50);

        intensityFilterEnable = pnh.param("intensity_filter_enable", false);
        intensityMaxMean      = pnh.param("intensity_max_mean", 200.0);
        intensityMinStd       = pnh.param("intensity_min_std",   10.0);

        {
            int defaultId = 1;
            if (pnh.hasParam("measurement_point_mode")) {
                std::string s;
                if (pnh.getParam("measurement_point_mode", s)) {
                    if      (s == "bbox_center")   defaultId = 0;
                    else if (s == "closest_point") defaultId = 1;
                    else if (s == "box_fit")       defaultId = 2;
                } else {
                    pnh.getParam("measurement_point_mode", defaultId);
                }
            }
            measurementPointMode = (defaultId == 0) ? "bbox_center"
                                 : (defaultId == 2) ? "box_fit"
                                                    : "closest_point";
        }
        closestPointBand      = pnh.param("closest_point_band", 0.10);
        boxFitLength          = pnh.param("box_fit_length", 0.568);
        boxFitWidth           = pnh.param("box_fit_width",  0.296);

        adaptiveTolEnable     = pnh.param("adaptive_tolerance_enable", false);
        adaptiveTolBase       = pnh.param("adaptive_tolerance_base",  0.10);
        adaptiveTolSlope      = pnh.param("adaptive_tolerance_slope", 0.015);
        adaptiveTolMax        = pnh.param("adaptive_tolerance_max",   0.50);
        if (adaptiveTolBase  < 0.0) adaptiveTolBase  = 0.0;
        if (adaptiveTolSlope < 0.0) adaptiveTolSlope = 0.0;
        if (adaptiveTolMax   < adaptiveTolBase) adaptiveTolMax = adaptiveTolBase;

        rangeImageEnable          = pnh.param("range_image_enable", false);
        rangeImageVertResDeg      = pnh.param("range_image_vert_res_deg",  0.947);
        rangeImageHorizResDeg     = pnh.param("range_image_horiz_res_deg", 0.40);
        rangeImageHorizFovDeg     = pnh.param("range_image_horiz_fov_deg", 360.0);
        rangeImageAngleThreshDeg  = pnh.param("range_image_angle_thresh_deg", 10.0);
        rangeImageVertFovDeg      = pnh.param("range_image_vert_fov_deg",   90.0);
        publishRangeImage         = pnh.param("publish_range_image", false);
        lidarFrameOverride        = pnh.param("lidar_frame", std::string(""));

        trailFilterEnable         = pnh.param("trail_filter_enable", false);
        trailFilterAngleDeg       = pnh.param("trail_filter_angle_deg", 10.0);
        if (trailFilterAngleDeg <= 0.0) trailFilterAngleDeg = 1.0;

        poseTopic       = pnh.param("pose_topic",       std::string(""));
        odomTopic       = pnh.param("odom_topic",       std::string(""));
        poseChildFrame  = pnh.param("pose_child_frame", std::string("imu"));

        publishScanOccupancy = pnh.param("publish_scan_occupancy", true);
        scanOccResolution    = pnh.param("scan_occupancy_resolution", 0.10);
        scanOccRange         = pnh.param("scan_occupancy_range",     20.0);
        if (scanOccResolution <= 0.0) scanOccResolution = 0.10;
        if (scanOccRange      <= 0.0) scanOccRange      = 20.0;
        if (rangeImageVertResDeg  <= 0.0) rangeImageVertResDeg  = 0.1;
        if (rangeImageHorizResDeg <= 0.0) rangeImageHorizResDeg = 0.1;
        if (rangeImageVertFovDeg  <= 0.0) rangeImageVertFovDeg  = 90.0;

        subHeightMap = nh.subscribe("heightMap", 1, &DetectionNode::cbHeightMap, this);
        subWallGrid  = nh.subscribe("wallGrid", 1, &DetectionNode::cbWallGrid, this);
        subScan      = nh.subscribe("cloud_in", 1, &DetectionNode::cbScan, this);
        subMapZoneUpdates = nh.subscribe(
            "map/parameter_updates", 1,
            &DetectionNode::cbMapZoneUpdate, this);

        pubFiltered   = nh.advertise<sensor_msgs::PointCloud2>("detection/filtered", 5);
        pubObjects    = nh.advertise<sensor_msgs::PointCloud2>("detection/objects", 5);
        pubMarkers    = nh.advertise<visualization_msgs::MarkerArray>("detection/markers", 5);
        pubGroundMask = nh.advertise<nav_msgs::OccupancyGrid>("detection/ground_mask", 5, true);
        pubHeightPass = nh.advertise<sensor_msgs::PointCloud2>("detection/height_pass", 5);
        pubRangeImgDepth  = nh.advertise<sensor_msgs::Image>("detection/range_image/depth",  2);
        pubRangeImgLabels = nh.advertise<sensor_msgs::Image>("detection/range_image/labels", 2);
        pubScanOcc        = nh.advertise<nav_msgs::OccupancyGrid>("detection/scan_occupancy", 2);

        if (!poseTopic.empty()) {
            subPose = nh.subscribe<geometry_msgs::PoseStamped>(
                poseTopic, 50, &DetectionNode::cbPose, this);
            ROS_INFO("Pose→TF bridge: %s as %s -> %s",
                     poseTopic.c_str(), mapFrame.c_str(), poseChildFrame.c_str());
        }
        if (!odomTopic.empty()) {
            subOdom = nh.subscribe<nav_msgs::Odometry>(
                odomTopic, 50, &DetectionNode::cbOdom, this);
            ROS_INFO("Odom→TF bridge: %s as %s -> %s",
                     odomTopic.c_str(), mapFrame.c_str(), poseChildFrame.c_str());
        }

        {
            ros::NodeHandle dynNh("~");
            dynServer = std::make_unique<dynamic_reconfigure::Server<ra_track::DetectionConfig>>(dynNh);
            ra_track::DetectionConfig seed;
            seed.accum_frames             = accumFrames;
            seed.voxel_leaf               = voxelLeaf;
            seed.adaptive_tolerance_enable = adaptiveTolEnable;
            seed.adaptive_tolerance_base  = adaptiveTolBase;
            seed.adaptive_tolerance_slope = adaptiveTolSlope;
            seed.adaptive_tolerance_max   = adaptiveTolMax;
            seed.cluster_tolerance        = clusterTol;
            seed.cluster_min_points       = clusterMinPts;
            seed.max_cluster_xy           = maxClusterXY;
            seed.min_cluster_xy           = minClusterXY;
            seed.min_cluster_z            = minClusterZ;
            seed.range_z_disable_dist     = rangeZDisableDist;
            seed.two_stage_enable         = twoStageEnable;
            seed.two_stage_stage1_min_pts = twoStageStage1MinPts;
            seed.cluster_sor_enable       = sorEnable;
            seed.range_adaptive_enable    = rangeAdaptiveEnable;
            seed.range_adaptive_ref_dist  = rangeAdaptiveRefDist;
            seed.range_adaptive_min_pts_far = rangeAdaptiveMinPtsFar;
            seed.measurement_point_mode   = (measurementPointMode == "bbox_center") ? 0
                                            : (measurementPointMode == "box_fit") ? 2
                                                                                  : 1;
            seed.closest_point_band       = closestPointBand;
            seed.range_image_enable           = rangeImageEnable;
            seed.range_image_vert_res_deg     = rangeImageVertResDeg;
            seed.range_image_horiz_res_deg    = rangeImageHorizResDeg;
            seed.range_image_horiz_fov_deg    = rangeImageHorizFovDeg;
            seed.range_image_vert_fov_deg     = rangeImageVertFovDeg;
            seed.range_image_angle_thresh_deg = rangeImageAngleThreshDeg;
            seed.publish_range_image          = publishRangeImage;
            seed.trail_filter_enable          = trailFilterEnable;
            seed.trail_filter_angle_deg       = trailFilterAngleDeg;
            dynServer->updateConfig(seed);
            dynServer->setCallback(boost::bind(&DetectionNode::dynCb, this, _1, _2));
        }

        ROS_INFO("DetectionNode ready. Waiting for maps...");
    }

    void dynCb(ra_track::DetectionConfig& cfg, uint32_t /*level*/) {
        accumFrames            = cfg.accum_frames;
        voxelLeaf              = cfg.voxel_leaf;
        adaptiveTolEnable      = cfg.adaptive_tolerance_enable;
        adaptiveTolBase        = cfg.adaptive_tolerance_base;
        adaptiveTolSlope       = cfg.adaptive_tolerance_slope;
        adaptiveTolMax         = cfg.adaptive_tolerance_max;
        clusterTol             = cfg.cluster_tolerance;
        clusterMinPts          = cfg.cluster_min_points;
        maxClusterXY           = cfg.max_cluster_xy;
        minClusterXY           = cfg.min_cluster_xy;
        minClusterZ            = cfg.min_cluster_z;
        rangeZDisableDist      = cfg.range_z_disable_dist;
        twoStageEnable         = cfg.two_stage_enable;
        twoStageStage1MinPts   = cfg.two_stage_stage1_min_pts;
        sorEnable              = cfg.cluster_sor_enable;
        rangeAdaptiveEnable    = cfg.range_adaptive_enable;
        rangeAdaptiveRefDist   = cfg.range_adaptive_ref_dist;
        rangeAdaptiveMinPtsFar = cfg.range_adaptive_min_pts_far;
        measurementPointMode   = (cfg.measurement_point_mode == 0) ? "bbox_center"
                               : (cfg.measurement_point_mode == 2) ? "box_fit"
                                                                   : "closest_point";
        closestPointBand       = cfg.closest_point_band;
        rangeImageEnable          = cfg.range_image_enable;
        rangeImageVertResDeg      = cfg.range_image_vert_res_deg;
        rangeImageHorizResDeg     = cfg.range_image_horiz_res_deg;
        rangeImageHorizFovDeg     = cfg.range_image_horiz_fov_deg;
        rangeImageVertFovDeg      = cfg.range_image_vert_fov_deg;
        rangeImageAngleThreshDeg  = cfg.range_image_angle_thresh_deg;
        publishRangeImage         = cfg.publish_range_image;
        trailFilterEnable         = cfg.trail_filter_enable;
        trailFilterAngleDeg       = (cfg.trail_filter_angle_deg > 0.0)
                                    ? cfg.trail_filter_angle_deg : 1.0;
        ROS_INFO_THROTTLE(0.5, "[detection] dynamic_reconfigure update applied");

        if (cfg.save_to_yaml) {
            cfg.save_to_yaml = false;
            std::string path = ros::package::getPath("ra_track")
                             + "/config/detection_node_params.yaml";
            dumpCfgToYaml(cfg, path, "detection");
            dynServer->updateConfig(cfg);
        }
    }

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

    nav_msgs::OccupancyGrid::ConstPtr lastWallMsg;

    void cbMapZoneUpdate(const dynamic_reconfigure::Config::ConstPtr& msg) {
        for (const auto& kv : msg->doubles) {
            if (kv.name == "min_obj_height") minObjHeight = kv.value;
            else if (kv.name == "max_obj_height") maxObjHeight = kv.value;
        }
        objHeightThickness = maxObjHeight - minObjHeight;
        ROS_INFO_THROTTLE(0.5, "[detection] zone synced: [%.3f, %.3f] m",
                          minObjHeight, maxObjHeight);
    }

    void cbHeightMap(const ra_track::HeightMap::ConstPtr& msg) {
        lock_guard<mutex> lk(mapMutex);
        mapW = msg->info.width;
        mapH = msg->info.height;
        mapRes = msg->info.resolution;
        mapOriginX = msg->info.origin.position.x;  // NOTE: reconstructed from world below
        mapOriginY = msg->info.origin.position.y;
        floorHeight.assign(msg->bottom.begin(), msg->bottom.end());
        maxLayers = msg->max_layers;
        if (maxLayers > 0 && !msg->floors.empty()) {
            multiFloors.assign(msg->floors.begin(), msg->floors.end());
        } else {
            maxLayers = 0;
            multiFloors.clear();
        }
        if (!msg->wall_z_min.empty()) {
            wallZmin.assign(msg->wall_z_min.begin(), msg->wall_z_min.end());
            wallZmax.assign(msg->wall_z_max.begin(), msg->wall_z_max.end());
        } else {
            wallZmin.clear();
            wallZmax.clear();
        }
        if (!msg->filled.empty()) {
            filledCells.assign(msg->filled.begin(), msg->filled.end());
        } else {
            filledCells.clear();
        }
        {
            Eigen::Quaternionf q((float)msg->info.origin.orientation.w,
                                 (float)msg->info.origin.orientation.x,
                                 (float)msg->info.origin.orientation.y,
                                 (float)msg->info.origin.orientation.z);
            Eigen::Matrix3f R = q.toRotationMatrix();
            uAxis = R.col(0);
            vAxis = R.col(1);
            groundNormal = R.col(2);
            if (!msg->ground_normal.x && !msg->ground_normal.y && !msg->ground_normal.z
                && std::fabs(groundNormal.z() - 1.0f) < 1e-3f) {
            }
            gridOriginWorld = Eigen::Vector3f((float)msg->info.origin.position.x,
                                              (float)msg->info.origin.position.y,
                                              (float)msg->info.origin.position.z);
            mapOriginX = uAxis.dot(gridOriginWorld);
            mapOriginY = vAxis.dot(gridOriginWorld);
        }
        ROS_INFO("HeightMap received: %d x %d, res=%.3f, %d layers, wallZ=%s, filled=%s, n=(%.3f,%.3f,%.3f), originU=%.2f originV=%.2f",
                 mapW, mapH, mapRes, maxLayers,
                 wallZmin.empty() ? "no" : "yes",
                 filledCells.empty() ? "no" : "yes",
                 groundNormal.x(), groundNormal.y(), groundNormal.z(),
                 mapOriginX, mapOriginY);
        hasHeightMap = true;

        if (lastWallMsg) {
            buildGroundMask(lastWallMsg);
        }
    }

    void cbWallGrid(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        lock_guard<mutex> lk(mapMutex);
        lastWallMsg = msg;

        int n = msg->info.width * msg->info.height;
        if (n == 0 || mapW == 0) {
            ROS_INFO("wallGrid received but no heightMap yet, queued");
            return;
        }
        if ((int)msg->info.width != mapW || (int)msg->info.height != mapH) {
            ROS_WARN("wallGrid size mismatch: %dx%d vs heightMap %dx%d",
                     msg->info.width, msg->info.height, mapW, mapH);
            return;
        }
        buildGroundMask(msg);
    }

    void buildGroundMask(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        int n = msg->info.width * msg->info.height;
        if (n == 0 || mapW == 0) return;
        if ((int)msg->info.width != mapW || (int)msg->info.height != mapH) {
            ROS_WARN("wallGrid size mismatch in buildGroundMask");
            return;
        }

        wallCells.assign(n, false);
        int wallCount = 0;
        for (int i = 0; i < n; i++) {
            if (msg->data[i] == 100) {
                wallCells[i] = true;
                wallCount++;
            }
        }

        groundMask.resize(n);
        int groundCells = 0;
        for (int i = 0; i < n; i++) {
            groundMask[i] = !std::isnan(floorHeight[i]) && !wallCells[i];
            if (groundMask[i]) groundCells++;
        }
        hasWallGrid = true;
        ROS_INFO("WallGrid: %d wall cells (pre-padded) -> %d ground cells",
                 wallCount, groundCells);

        nav_msgs::OccupancyGrid maskMsg;
        maskMsg.header.stamp = ros::Time::now();
        maskMsg.header.frame_id = mapFrame;
        maskMsg.info.width = mapW;
        maskMsg.info.height = mapH;
        maskMsg.info.resolution = mapRes;
        maskMsg.info.origin.position.x = mapOriginX;
        maskMsg.info.origin.position.y = mapOriginY;
        maskMsg.info.origin.orientation.w = 1.0;
        maskMsg.data.resize(n);
        for (int i = 0; i < n; i++) {
            maskMsg.data[i] = groundMask[i] ? 0 : 100;
        }
        pubGroundMask.publish(maskMsg);
    }

    void publishDetZone() {
        pcl::PointCloud<pcl::PointXYZI> zone;
        int cnt = 0;
        for (int x = 0; x < mapW; x++) {
            for (int y = 0; y < mapH; y++) {
                int i = x + y * mapW;
                pcl::PointXYZI pt;
                pt.x = mapOriginX + (x + 0.5) * mapRes;
                pt.y = mapOriginY + (y + 0.5) * mapRes;

                if (groundMask[i]) {
                    float baseX = pt.x, baseY = pt.y;
                    auto emit = [&](float fz) {
                        pt.x = baseX + minObjHeight * groundNormal.x();
                        pt.y = baseY + minObjHeight * groundNormal.y();
                        pt.z = fz + minObjHeight * groundNormal.z();
                        pt.intensity = 0; zone.push_back(pt);
                        pt.x = baseX + maxObjHeight * groundNormal.x();
                        pt.y = baseY + maxObjHeight * groundNormal.y();
                        pt.z = fz + maxObjHeight * groundNormal.z();
                        pt.intensity = 1; zone.push_back(pt);
                    };
                    if (maxLayers > 1 && !multiFloors.empty()) {
                        for (int l = 0; l < maxLayers; l++) {
                            float fz = multiFloors[i * maxLayers + l];
                            if (std::isnan(fz)) continue;
                            emit(fz);
                        }
                    } else if (!std::isnan(floorHeight[i])) {
                        emit(floorHeight[i]);
                    }
                    cnt++;
                }
            }
        }
        zone.width = zone.size();
        zone.height = 1;
        zone.is_dense = true;
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(zone, msg);
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = mapFrame;
        pubDetZone.publish(msg);
        ROS_INFO("Detection zone: %lu pts, %d ground cells", zone.size(), cnt);
    }

    float cellFloorN(int i, float queryN, float* ceilingOut = nullptr) {
        if (i < 0 || i >= mapW * mapH) return NAN;
        if (ceilingOut) *ceilingOut = NAN;

        if (maxLayers > 1 && !multiFloors.empty()) {
            float bestN = NAN;
            float bestDist = INFINITY;
            int bestIdx = -1;
            int nValid = 0;
            float valid[8];
            for (int l = 0; l < maxLayers && l < 8; l++) {
                float fN = multiFloors[i * maxLayers + l];
                if (std::isnan(fN)) continue;
                valid[nValid] = fN;
                float d = fabs(queryN - fN);
                if (d < bestDist) { bestDist = d; bestN = fN; bestIdx = nValid; }
                nValid++;
            }
            if (ceilingOut && bestIdx >= 0 && bestIdx + 1 < nValid) {
                *ceilingOut = valid[bestIdx + 1];
            }
            return bestN;
        }
        return floorHeight[i];
    }

    int worldToCell(double x, double y, double z, float* outLocalU = nullptr, float* outLocalV = nullptr) {
        Eigen::Vector3f p((float)x, (float)y, (float)z);
        float u = uAxis.dot(p);
        float v = vAxis.dot(p);
        if (outLocalU) *outLocalU = u;
        if (outLocalV) *outLocalV = v;
        int cu = (int)floor((u - mapOriginX) / mapRes);
        int cv = (int)floor((v - mapOriginY) / mapRes);
        if (cu < 0 || cu >= mapW || cv < 0 || cv >= mapH) return -1;
        return cu + cv * mapW;
    }

    float getGroundN(double x, double y, double z, float* ceilingOut = nullptr) {
        if (ceilingOut) *ceilingOut = NAN;
        int i = worldToCell(x, y, z);
        if (i < 0) return NAN;
        float queryN = groundNormal.dot(Eigen::Vector3f((float)x, (float)y, (float)z));

        if (hasWallGrid && !groundMask[i]) {
            float wNlo = NAN, wNhi = NAN;
            if (!wallZmin.empty() && i < (int)wallZmin.size()) {
                wNlo = wallZmin[i];
                wNhi = wallZmax[i];
            }

            if (!std::isnan(wNlo) && !std::isnan(wNhi)) {
                const float wallMargin = 0.15f;
                if (queryN >= (wNlo - wallMargin) && queryN <= (wNhi + wallMargin))
                    return NAN;

                if (maxLayers > 0 && !multiFloors.empty()) {
                    float groundN = NAN;
                    float bestDist = INFINITY;
                    for (int l = 0; l < maxLayers; l++) {
                        float fN = multiFloors[i * maxLayers + l];
                        if (std::isnan(fN)) continue;
                        if (fN >= (wNlo - 0.1f) && fN <= (wNhi + 0.1f)) continue;
                        float d = fabs(queryN - fN);
                        if (d < bestDist) { bestDist = d; groundN = fN; }
                    }
                    if (!std::isnan(groundN)) {
                        if (ceilingOut) *ceilingOut = wNlo;
                        return groundN;
                    }
                }
            }
            return NAN;
        }

        int cu = i % mapW;
        int cv = i / mapW;
        {
            float ceil = NAN;
            float fN = cellFloorN(i, queryN, &ceil);
            if (!std::isnan(fN)) {
                if (ceilingOut) *ceilingOut = ceil;
                return fN;
            }
        }
        float bestN = NAN;
        float bestCeiling = NAN;
        float bestDist = INFINITY;
        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                if (dx == 0 && dy == 0) continue;
                int nbx = cu + dx, nby = cv + dy;
                if (nbx < 0 || nbx >= mapW || nby < 0 || nby >= mapH) continue;
                int ni = nbx + nby * mapW;
                if (hasWallGrid && !groundMask[ni]) continue;
                float ceil = NAN;
                float fN = cellFloorN(ni, queryN, &ceil);
                if (std::isnan(fN)) continue;
                float d = fabs(queryN - fN);
                if (d < bestDist) { bestDist = d; bestN = fN; bestCeiling = ceil; }
            }
        }
        if (ceilingOut) *ceilingOut = bestCeiling;
        return bestN;
    }

    void projectToOrganized(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& sensorCloud,
        pcl::PointCloud<pcl::PointXYZI>::Ptr& out,
        int H, int W) const
    {
        const double vFov = rangeImageVertFovDeg  * M_PI / 180.0;
        const double hFov = rangeImageHorizFovDeg * M_PI / 180.0;
        const double vRes = vFov / (double)H;
        const double hRes = hFov / (double)W;
        const double elevMax = +0.5 * vFov;
        const double elevMin = -0.5 * vFov;
        const double azimMax = +0.5 * hFov;
        const double azimMin = -0.5 * hFov;

        out->height = H;
        out->width  = W;
        out->is_dense = false;
        out->points.assign(H * W, pcl::PointXYZI());
        const float nanv = std::numeric_limits<float>::quiet_NaN();
        for (auto& pt : out->points) {
            pt.x = pt.y = pt.z = nanv;
            pt.intensity = 0;
        }
        std::vector<float> bestR(H * W, std::numeric_limits<float>::infinity());

        for (const auto& pt : sensorCloud->points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
            double r = std::sqrt((double)pt.x*pt.x + (double)pt.y*pt.y + (double)pt.z*pt.z);
            if (r < 0.05) continue;
            double azim = std::atan2((double)pt.y, (double)pt.x);
            double elev = std::asin(std::max(-1.0, std::min(1.0, (double)pt.z / r)));
            if (elev < elevMin || elev > elevMax) continue;
            if (azim < azimMin || azim > azimMax) continue;
            int row = (int)std::floor((elevMax - elev) / vRes);
            int col = (int)std::floor((azim - azimMin) / hRes);
            if (row < 0 || row >= H || col < 0 || col >= W) continue;
            int idx = row * W + col;
            if ((double)bestR[idx] > r) {
                bestR[idx] = (float)r;
                out->points[idx] = pt;
            }
        }
    }

    void trailFilterOrganized(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& orgInOut,
        double angleDegThresh) const
    {
        const int H = (int)orgInOut->height;
        const int W = (int)orgInOut->width;
        if (H <= 1 || W <= 1) return;
        const double angleMinRad = angleDegThresh * M_PI / 180.0;
        const double dThetaH = rangeImageHorizResDeg * M_PI / 180.0;
        const double dThetaV = rangeImageVertResDeg  * M_PI / 180.0;
        auto pointRange = [&](int idx) -> double {
            const auto& p = orgInOut->points[idx];
            if (!std::isfinite(p.x)) return std::numeric_limits<double>::quiet_NaN();
            return std::sqrt((double)p.x*p.x + (double)p.y*p.y + (double)p.z*p.z);
        };
        auto alpha = [](double dA, double dB, double dTheta) -> double {
            double dmin = std::min(dA, dB);
            double dmax = std::max(dA, dB);
            double num = dmin * std::sin(dTheta);
            double den = dmax - dmin * std::cos(dTheta);
            if (den <= 1e-9) return M_PI / 2.0;
            return std::atan2(num, den);
        };
        std::vector<uint8_t> drop(H * W, 0);
        int nDropped = 0;
        for (int r = 0; r < H; r++) {
            for (int c = 0; c < W; c++) {
                int iHere = r * W + c;
                double rHere = pointRange(iHere);
                if (!std::isfinite(rHere)) continue;
                if (c + 1 < W) {
                    int iN = r * W + (c + 1);
                    double rN = pointRange(iN);
                    if (std::isfinite(rN)) {
                        double a = alpha(rHere, rN, dThetaH);
                        if (a < angleMinRad) {
                            int iFar = (rHere > rN) ? iHere : iN;
                            if (!drop[iFar]) { drop[iFar] = 1; nDropped++; }
                        }
                    }
                }
                if (r + 1 < H) {
                    int iN = (r + 1) * W + c;
                    double rN = pointRange(iN);
                    if (std::isfinite(rN)) {
                        double a = alpha(rHere, rN, dThetaV);
                        if (a < angleMinRad) {
                            int iFar = (rHere > rN) ? iHere : iN;
                            if (!drop[iFar]) { drop[iFar] = 1; nDropped++; }
                        }
                    }
                }
            }
        }
        const float nanv = std::numeric_limits<float>::quiet_NaN();
        for (int i = 0; i < H * W; i++) {
            if (!drop[i]) continue;
            auto& p = orgInOut->points[i];
            p.x = p.y = p.z = nanv;
            p.intensity = 0;
        }
        ROS_DEBUG_THROTTLE(1.0,
            "[detection] trail_filter α<%0.1f° dropped %d / %d cells",
            angleDegThresh, nDropped, H * W);
    }

    bool runTrailFilterMsg(
        const sensor_msgs::PointCloud2::ConstPtr& msgRaw,
        sensor_msgs::PointCloud2& msgOut,
        double angleDegThresh)
    {
        pcl::PointCloud<pcl::PointXYZI>::Ptr sensorRaw(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msgRaw, *sensorRaw);

        std::string lidarFrame = lidarFrameOverride.empty()
                                  ? msgRaw->header.frame_id
                                  : lidarFrameOverride;
        Eigen::Isometry3d msgToLidar = Eigen::Isometry3d::Identity();
        bool needInverse = (msgRaw->header.frame_id != lidarFrame);
        if (needInverse) {
            try {
                auto tf = tfBuffer.lookupTransform(
                    lidarFrame, msgRaw->header.frame_id,
                    ros::Time(0), ros::Duration(0.05));
                msgToLidar.translation() << tf.transform.translation.x,
                                             tf.transform.translation.y,
                                             tf.transform.translation.z;
                Eigen::Quaterniond q(tf.transform.rotation.w,
                                     tf.transform.rotation.x,
                                     tf.transform.rotation.y,
                                     tf.transform.rotation.z);
                msgToLidar.linear() = q.toRotationMatrix();
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(2.0,
                    "[detection] trail_filter: TF %s->%s failed (%s) — using raw cloud",
                    msgRaw->header.frame_id.c_str(), lidarFrame.c_str(), ex.what());
                return false;
            }
            pcl::PointCloud<pcl::PointXYZI> tmp;
            pcl::transformPointCloud(*sensorRaw, tmp,
                                     msgToLidar.matrix().cast<float>());
            *sensorRaw = tmp;
        }

        const double vFov = rangeImageVertFovDeg  * M_PI / 180.0;
        const double hFov = rangeImageHorizFovDeg * M_PI / 180.0;
        const double vRes = rangeImageVertResDeg  * M_PI / 180.0;
        const double hRes = rangeImageHorizResDeg * M_PI / 180.0;
        int H = std::max(1, (int)std::round(vFov / vRes));
        int W = std::max(1, (int)std::round(hFov / hRes));

        pcl::PointCloud<pcl::PointXYZI>::Ptr orgSensor(new pcl::PointCloud<pcl::PointXYZI>);
        projectToOrganized(sensorRaw, orgSensor, H, W);
        trailFilterOrganized(orgSensor, angleDegThresh);

        pcl::PointCloud<pcl::PointXYZI>::Ptr flat(new pcl::PointCloud<pcl::PointXYZI>);
        flat->points.reserve(orgSensor->points.size());
        for (const auto& p : orgSensor->points) {
            if (std::isfinite(p.x)) flat->points.push_back(p);
        }
        flat->width    = (uint32_t)flat->points.size();
        flat->height   = 1;
        flat->is_dense = true;

        if (needInverse) {
            Eigen::Isometry3d lidarToMsg = msgToLidar.inverse();
            pcl::PointCloud<pcl::PointXYZI> tmp;
            pcl::transformPointCloud(*flat, tmp,
                                     lidarToMsg.matrix().cast<float>());
            *flat = tmp;
        }
        pcl::toROSMsg(*flat, msgOut);
        msgOut.header = msgRaw->header;
        return true;
    }

    void cbPose(const geometry_msgs::PoseStamped::ConstPtr& msg) {
        geometry_msgs::TransformStamped tf;
        tf.header = msg->header;
        if (tf.header.frame_id.empty()) tf.header.frame_id = mapFrame;
        tf.child_frame_id = poseChildFrame;
        tf.transform.translation.x = msg->pose.position.x;
        tf.transform.translation.y = msg->pose.position.y;
        tf.transform.translation.z = msg->pose.position.z;
        tf.transform.rotation      = msg->pose.orientation;
        tfBuffer.setTransform(tf, "detection_node_pose_bridge", false);
    }
    void cbOdom(const nav_msgs::Odometry::ConstPtr& msg) {
        geometry_msgs::TransformStamped tf;
        tf.header = msg->header;
        if (tf.header.frame_id.empty()) tf.header.frame_id = mapFrame;
        tf.child_frame_id = msg->child_frame_id.empty() ? poseChildFrame
                                                        : msg->child_frame_id;
        tf.transform.translation.x = msg->pose.pose.position.x;
        tf.transform.translation.y = msg->pose.pose.position.y;
        tf.transform.translation.z = msg->pose.pose.position.z;
        tf.transform.rotation      = msg->pose.pose.orientation;
        tfBuffer.setTransform(tf, "detection_node_pose_bridge", false);
    }

    void clusterRangeImage(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& organized,
        double lidarX, double lidarY, double lidarZ,
        int minPts, int maxPts,
        std::vector<pcl::PointIndices>& out)
    {
        if (!organized || organized->points.empty()) return;
        const int H = (int)organized->height;
        const int W = (int)organized->width;
        if (H <= 1 || W <= 1) {
            ROS_WARN_THROTTLE(2.0,
                "[detection] range_image: input cloud is not organized (h=%d w=%d). "
                "Use /airy_range_image/organized_points (auto_size_from_fov:=true).",
                H, W);
            return;
        }
        const int N = H * W;
        const double vFov = rangeImageVertFovDeg * M_PI / 180.0;
        const double vRes = vFov / (double)H;          // derived from publisher grid
        const double hRes = (2.0 * M_PI) / (double)W;  // 360° / cols
        const double angleThresh = rangeImageAngleThreshDeg * M_PI / 180.0;

        std::vector<float> rangeGrid(N, -1.0f);
        for (int i = 0; i < N; i++) {
            const auto& pt = organized->points[i];
            if (!std::isfinite(pt.x)) continue;
            double dx = pt.x - lidarX, dy = pt.y - lidarY, dz = pt.z - lidarZ;
            double r  = std::sqrt(dx*dx + dy*dy + dz*dz);
            if (r < 0.05) continue;
            rangeGrid[i] = (float)r;
        }

        std::vector<int> label(N, -1);
        int nextLabel = 0;
        const int dr[4] = {-1, 1,  0, 0};
        const int dc[4] = { 0, 0, -1, 1};
        const double alpha[4] = {vRes, vRes, hRes, hRes};

        for (int row0 = 0; row0 < H; row0++) {
            for (int col0 = 0; col0 < W; col0++) {
                int i0 = row0 * W + col0;
                if (rangeGrid[i0] < 0 || label[i0] >= 0) continue;
                std::queue<std::pair<int,int>> q;
                q.push({row0, col0});
                label[i0] = nextLabel;
                while (!q.empty()) {
                    auto rc = q.front(); q.pop();
                    int rr = rc.first, cc = rc.second;
                    int idx = rr * W + cc;
                    double d0 = rangeGrid[idx];
                    for (int k = 0; k < 4; k++) {
                        int nr = rr + dr[k];
                        int nc = cc + dc[k];
                        if (nr < 0 || nr >= H) continue;
                        if (nc < 0)  nc += W;
                        if (nc >= W) nc -= W;
                        int nidx = nr * W + nc;
                        if (rangeGrid[nidx] < 0 || label[nidx] >= 0) continue;
                        double d1 = rangeGrid[nidx];
                        double dMin = std::min(d0, d1);
                        double dMax = std::max(d0, d1);
                        double a    = alpha[k];
                        double angle = std::atan2(dMin * std::sin(a),
                                                  dMax - dMin * std::cos(a));
                        if (angle > angleThresh) {
                            label[nidx] = label[idx];
                            q.push({nr, nc});
                        }
                    }
                }
                nextLabel++;
            }
        }

        std::vector<std::vector<int>> buckets(nextLabel);
        for (int i = 0; i < N; i++) {
            int L = label[i];
            if (L >= 0 && rangeGrid[i] >= 0) buckets[L].push_back(i);
        }

        std::vector<char> passed(nextLabel, 0);
        for (int L = 0; L < nextLabel; L++) {
            int sz = (int)buckets[L].size();
            if (sz >= minPts && sz <= maxPts) passed[L] = 1;
        }
        for (int L = 0; L < nextLabel; L++) {
            if (!passed[L]) continue;
            pcl::PointIndices ind;
            ind.indices = std::move(buckets[L]);
            out.push_back(std::move(ind));
        }

        if (publishRangeImage) {
            rangeImgRows = H;
            rangeImgCols = W;
            rangeImgDepth.assign(N, 0.f);
            rangeImgLabels.assign(N, -1);
            for (int i = 0; i < N; i++) {
                if (rangeGrid[i] < 0) continue;
                rangeImgDepth[i] = rangeGrid[i];
                int L = label[i];
                rangeImgLabels[i] = (L >= 0 && passed[L]) ? L : -2;
            }
        } else {
            rangeImgRows = 0;
            rangeImgCols = 0;
        }
    }

    void publishRangeImages(const ros::Time& stamp, const std::string& frameId,
                            const pcl::PointCloud<pcl::PointXYZI>::Ptr& rawOrganized,
                            double lidarX, double lidarY, double lidarZ) {
        if (!publishRangeImage || rangeImgRows == 0) return;
        const int nRows = rangeImgRows;
        const int nCols = rangeImgCols;
        const int N = nRows * nCols;

        std::vector<float> rawDepth(N, 0.f);
        if (rawOrganized && (int)rawOrganized->height == nRows
                         && (int)rawOrganized->width  == nCols) {
            for (int i = 0; i < N; i++) {
                const auto& pt = rawOrganized->points[i];
                if (!std::isfinite(pt.x)) continue;
                double dx = pt.x - lidarX, dy = pt.y - lidarY, dz = pt.z - lidarZ;
                double r = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (r < 0.05) continue;
                rawDepth[i] = (float)r;
            }
        }

        sensor_msgs::Image depth;
        depth.header.stamp = stamp;
        depth.header.frame_id = frameId;
        depth.height = nRows;
        depth.width  = nCols;
        depth.encoding = "mono16";
        depth.is_bigendian = 0;
        depth.step = nCols * 2;
        depth.data.resize(N * 2);
        for (int i = 0; i < N; i++) {
            uint16_t v = 0;
            if (rawDepth[i] > 0.f) {
                int cm = (int)std::lround(rawDepth[i] * 100.0);
                if (cm < 0) cm = 0; else if (cm > 65535) cm = 65535;
                v = (uint16_t)cm;
            }
            depth.data[2*i + 0] = (uint8_t)(v & 0xFF);
            depth.data[2*i + 1] = (uint8_t)((v >> 8) & 0xFF);
        }
        pubRangeImgDepth.publish(depth);

        sensor_msgs::Image labels;
        labels.header.stamp = stamp;
        labels.header.frame_id = frameId;
        labels.height = nRows;
        labels.width  = nCols;
        labels.encoding = "rgb8";
        labels.is_bigendian = 0;
        labels.step = nCols * 3;
        labels.data.resize(N * 3);
        for (int i = 0; i < N; i++) {
            int L = rangeImgLabels[i];
            uint8_t R, G, B;
            if (L == -1) {
                if (rawDepth[i] > 0.f) { R = G = B = 25; }
                else                    { R = G = B = 0;  }
            } else if (L == -2) {        // BFS cluster, dropped by min/max gate
                R = G = B = 60;
            } else {                     // accepted cluster — hash to colour
                R = (uint8_t)((L * 73  + 11) % 256);
                G = (uint8_t)((L * 199 + 41) % 256);
                B = (uint8_t)((L * 313 + 91) % 256);
                if (R + G + B < 180) { R += 80; G += 80; B += 80; }
            }
            labels.data[3*i + 0] = R;
            labels.data[3*i + 1] = G;
            labels.data[3*i + 2] = B;
        }
        pubRangeImgLabels.publish(labels);
    }

    void cbScan(const sensor_msgs::PointCloud2::ConstPtr& msgRaw) {
        ros::WallTime t0 = ros::WallTime::now();

        if (!hasHeightMap || !hasWallGrid) {
            ROS_WARN_THROTTLE(2.0, "Waiting for %s%s%s",
                              !hasHeightMap ? "heightMap" : "",
                              (!hasHeightMap && !hasWallGrid) ? " + " : "",
                              !hasWallGrid ? "wallGrid" : "");
            return;
        }

        sensor_msgs::PointCloud2::ConstPtr msg = msgRaw;
        sensor_msgs::PointCloud2::Ptr msgCleaned;
        if (trailFilterEnable) {
            msgCleaned.reset(new sensor_msgs::PointCloud2);
            if (runTrailFilterMsg(msgRaw, *msgCleaned, trailFilterAngleDeg)) {
                msg = msgCleaned;
            }
        }

        Eigen::Isometry3d sensorToMap = Eigen::Isometry3d::Identity();
        bool needTransform = (msg->header.frame_id != mapFrame);
        if (needTransform) {
            ros::Time queryTime = msg->header.stamp;
            const ros::Duration stampTimeout(0.3), latestTimeout(0.2);
            if (!tfBuffer.canTransform(mapFrame, msg->header.frame_id,
                                       queryTime, stampTimeout)) {
                queryTime = ros::Time(0);
                if (!tfBuffer.canTransform(mapFrame, msg->header.frame_id,
                                           queryTime, latestTimeout)) {
                    ROS_WARN_THROTTLE(2.0,
                        "[detection] TF %s -> %s not available (yet)",
                        msg->header.frame_id.c_str(), mapFrame.c_str());
                    return;
                }
            }
            try {
                auto tf = tfBuffer.lookupTransform(
                    mapFrame, msg->header.frame_id, queryTime);
                sensorToMap.translation() << tf.transform.translation.x,
                                             tf.transform.translation.y,
                                             tf.transform.translation.z;
                Eigen::Quaterniond q(tf.transform.rotation.w,
                                     tf.transform.rotation.x,
                                     tf.transform.rotation.y,
                                     tf.transform.rotation.z);
                sensorToMap.linear() = q.toRotationMatrix();
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(2.0, "[detection] TF failed: %s", ex.what());
                return;
            }
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr curScan(new pcl::PointCloud<pcl::PointXYZI>);
        if (rangeImageEnable) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr sensorRaw(new pcl::PointCloud<pcl::PointXYZI>);
            pcl::fromROSMsg(*msg, *sensorRaw);

            std::string lidarFrame = lidarFrameOverride.empty()
                                      ? msg->header.frame_id
                                      : lidarFrameOverride;

            if (msg->header.frame_id != lidarFrame) {
                Eigen::Isometry3d msgToLidar = Eigen::Isometry3d::Identity();
                try {
                    auto tf = tfBuffer.lookupTransform(
                        lidarFrame, msg->header.frame_id,
                        ros::Time(0), ros::Duration(0.05));
                    msgToLidar.translation() << tf.transform.translation.x,
                                                 tf.transform.translation.y,
                                                 tf.transform.translation.z;
                    Eigen::Quaterniond q(tf.transform.rotation.w,
                                         tf.transform.rotation.x,
                                         tf.transform.rotation.y,
                                         tf.transform.rotation.z);
                    msgToLidar.linear() = q.toRotationMatrix();
                } catch (tf2::TransformException& ex) {
                    ROS_WARN_THROTTLE(2.0,
                        "[detection] range_image: TF %s→%s failed (%s) — "
                        "falling back to legacy KdTree path this scan",
                        msg->header.frame_id.c_str(), lidarFrame.c_str(),
                        ex.what());
                    goto legacy_path;  // skip range-image this frame
                }
                pcl::PointCloud<pcl::PointXYZI> tmp;
                pcl::transformPointCloud(*sensorRaw, tmp,
                                         msgToLidar.matrix().cast<float>());
                *sensorRaw = tmp;
            }

            const double vFov = rangeImageVertFovDeg  * M_PI / 180.0;
            const double hFov = rangeImageHorizFovDeg * M_PI / 180.0;
            const double vRes = rangeImageVertResDeg  * M_PI / 180.0;
            const double hRes = rangeImageHorizResDeg * M_PI / 180.0;
            int H = std::max(1, (int)std::round(vFov / vRes));
            int W = std::max(1, (int)std::round(hFov / hRes));

            pcl::PointCloud<pcl::PointXYZI>::Ptr orgSensor(new pcl::PointCloud<pcl::PointXYZI>);
            projectToOrganized(sensorRaw, orgSensor, H, W);

            if (lidarFrame != mapFrame) {
                Eigen::Isometry3d lidarToMap = Eigen::Isometry3d::Identity();
                try {
                    auto tf = tfBuffer.lookupTransform(
                        mapFrame, lidarFrame,
                        ros::Time(0), ros::Duration(0.05));
                    lidarToMap.translation() << tf.transform.translation.x,
                                                 tf.transform.translation.y,
                                                 tf.transform.translation.z;
                    Eigen::Quaterniond q(tf.transform.rotation.w,
                                         tf.transform.rotation.x,
                                         tf.transform.rotation.y,
                                         tf.transform.rotation.z);
                    lidarToMap.linear() = q.toRotationMatrix();
                } catch (tf2::TransformException& ex) {
                    ROS_WARN_THROTTLE(2.0,
                        "[detection] range_image: TF %s→%s failed (%s)",
                        lidarFrame.c_str(), mapFrame.c_str(), ex.what());
                    goto legacy_path;
                }
                pcl::transformPointCloud(*orgSensor, *curScan,
                                         lidarToMap.matrix().cast<float>());
            } else {
                *curScan = *orgSensor;
            }
            curScan->height = H;
            curScan->width  = W;
            curScan->is_dense = false;
        } else {
            legacy_path:;
            if (needTransform) {
                pcl::PointCloud<pcl::PointXYZI> in;
                pcl::fromROSMsg(*msg, in);
                pcl::transformPointCloud(in, *curScan, sensorToMap.matrix().cast<float>());
            } else {
                pcl::fromROSMsg(*msg, *curScan);
            }
        }

        const bool useOrganizedRangeImage =
            rangeImageEnable && curScan->height > 1 && curScan->width > 1;

        pcl::PointCloud<pcl::PointXYZI>::Ptr input;
        if (useOrganizedRangeImage) {
            input = curScan;  // single frame, organized preserved
        } else {
            scanBuffer.push_back(curScan);
            while ((int)scanBuffer.size() > accumFrames) {
                scanBuffer.pop_front();
            }
            if (scanBuffer.size() == 1) {
                input = scanBuffer.front();  // accum_frames==1: alias, skip the full-cloud copy
            } else {
                input.reset(new pcl::PointCloud<pcl::PointXYZI>);
                for (const auto& scan : scanBuffer) {
                    *input += *scan;
                }
            }
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr heightPass(new pcl::PointCloud<pcl::PointXYZI>);
        std::vector<int> orgToFlat;
        if (useOrganizedRangeImage) orgToFlat.assign(input->points.size(), -1);
        int cntNoGround = 0, cntBelow = 0, cntAbove = 0, cntCeiling = 0, cntPass = 0, cntFilledReject = 0;
        {
            lock_guard<mutex> lk(mapMutex);
            const size_t nPts = input->points.size();
            std::vector<char> keep(nPts, 0);
            #pragma omp parallel for schedule(static) \
                reduction(+:cntNoGround,cntBelow,cntAbove,cntCeiling,cntPass,cntFilledReject)
            for (size_t pi = 0; pi < nPts; pi++) {
                const auto& pt = input->points[pi];
                if (!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)) continue;
                float queryN = groundNormal.dot(Eigen::Vector3f(pt.x, pt.y, pt.z));
                float ceiling = NAN;
                float gN = getGroundN(pt.x, pt.y, pt.z, &ceiling);
                if (std::isnan(gN)) { cntNoGround++; continue; }
                float dn = queryN - gN;

                if (!std::isnan(ceiling)) {
                    float distToCeiling = ceiling - queryN;
                    if (distToCeiling >= 0 && distToCeiling < ceilingMargin) {
                        cntCeiling++;
                        continue;
                    }
                    float maxFromCeiling = (ceiling - gN) - ceilingMargin;
                    if (maxFromCeiling > 0 && maxFromCeiling < maxObjHeight) {
                        if (dn >= maxFromCeiling) { cntCeiling++; continue; }
                    }
                }

                double effMinH = minObjHeight;
                double effMaxH = maxObjHeight;
                if (!filledCells.empty()) {
                    int ci = worldToCell(pt.x, pt.y, pt.z);
                    if (ci >= 0 && ci < (int)filledCells.size() && filledCells[ci] == 1) {
                        effMinH = minObjHeight + filledHeightMargin;
                        effMaxH = maxObjHeight - filledHeightMargin;
                        if (effMaxH <= effMinH) {
                            cntFilledReject++;
                            continue;
                        }
                    }
                }

                if (dn <= effMinH) { cntBelow++; continue; }
                if (dn >= effMaxH) { cntAbove++; continue; }
                cntPass++;
                keep[pi] = 1;
            }
            heightPass->points.reserve(cntPass);
            for (size_t pi = 0; pi < nPts; pi++) {
                if (!keep[pi]) continue;
                if (!orgToFlat.empty()) orgToFlat[pi] = (int)heightPass->points.size();
                heightPass->points.push_back(input->points[pi]);
            }
        }

        heightPass->width = heightPass->points.size();
        heightPass->height = 1;
        heightPass->is_dense = true;
        if (pubHeightPass.getNumSubscribers() > 0) {
            sensor_msgs::PointCloud2 hpMsg;
            pcl::toROSMsg(*heightPass, hpMsg);
            hpMsg.header.stamp = msg->header.stamp;
            hpMsg.header.frame_id = mapFrame;
            pubHeightPass.publish(hpMsg);
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>);
        int ransacRemoved = 0;
        if (!useOrganizedRangeImage && ransacEnable && ransacDistThresh > 0
            && heightPass->points.size() > 20) {
            pcl::SACSegmentation<pcl::PointXYZI> seg;
            seg.setOptimizeCoefficients(true);
            seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
            seg.setMethodType(pcl::SAC_RANSAC);
            seg.setDistanceThreshold(ransacDistThresh);
            seg.setMaxIterations(100);
            seg.setAxis(groundNormal);
            seg.setEpsAngle(0.3);  // ~17deg
            seg.setInputCloud(heightPass);

            pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
            pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
            seg.segment(*inliers, *coeffs);

            if (!inliers->indices.empty()) {
                pcl::ExtractIndices<pcl::PointXYZI> extract;
                extract.setInputCloud(heightPass);
                extract.setIndices(inliers);
                extract.setNegative(true);
                extract.filter(*filtered);
                ransacRemoved = heightPass->points.size() - filtered->points.size();
            } else {
                *filtered = *heightPass;
            }
        } else {
            *filtered = *heightPass;
        }

        size_t preVoxel = filtered->points.size();
        if (!useOrganizedRangeImage && voxelLeaf > 0.0) {
            pcl::VoxelGrid<pcl::PointXYZI> vg;
            vg.setInputCloud(filtered);
            vg.setLeafSize(voxelLeaf, voxelLeaf, voxelLeaf);
            pcl::PointCloud<pcl::PointXYZI>::Ptr ds(new pcl::PointCloud<pcl::PointXYZI>);
            vg.filter(*ds);
            filtered = ds;
        }

        ROS_INFO_THROTTLE(2.0, "Scan %lu | noMap=%d floor=%d above=%d ceiling=%d filled=%d pass=%d ransac=%d voxel=%lu->%lu",
                          input->points.size(), cntNoGround, cntBelow, cntAbove, cntCeiling, cntFilledReject, cntPass,
                          ransacRemoved, preVoxel, filtered->points.size());
        filtered->width = filtered->points.size();
        filtered->height = 1;
        filtered->is_dense = true;

        if (pubFiltered.getNumSubscribers() > 0) {
            sensor_msgs::PointCloud2 filteredMsg;
            pcl::toROSMsg(*filtered, filteredMsg);
            filteredMsg.header.stamp = msg->header.stamp;
            filteredMsg.header.frame_id = mapFrame;
            pubFiltered.publish(filteredMsg);
        }

        if (publishScanOccupancy && pubScanOcc.getNumSubscribers() > 0) {
            double egoX = 0, egoY = 0;
            bool hasEgo = false;
            try {
                auto tf = tfBuffer.lookupTransform(
                    mapFrame, baseFrame, ros::Time(0), ros::Duration(0.05));
                egoX = tf.transform.translation.x;
                egoY = tf.transform.translation.y;
                hasEgo = true;
            } catch (tf2::TransformException&) {}
            if (hasEgo) {
                nav_msgs::OccupancyGrid occ;
                occ.header.stamp = msg->header.stamp;
                occ.header.frame_id = mapFrame;
                occ.info.resolution = (float)scanOccResolution;
                int w = (int)std::ceil(2.0 * scanOccRange / scanOccResolution);
                occ.info.width  = w;
                occ.info.height = w;
                occ.info.origin.position.x = egoX - scanOccRange;
                occ.info.origin.position.y = egoY - scanOccRange;
                occ.info.origin.position.z = 0.0;
                occ.info.origin.orientation.w = 1.0;
                occ.data.assign((size_t)w * (size_t)w, 0);
                const double ox = occ.info.origin.position.x;
                const double oy = occ.info.origin.position.y;
                const double invRes = 1.0 / scanOccResolution;
                const double EGO_EXCLUDE_R = 0.50;  // [m] ego footprint radius
                const double egoExclR2 = EGO_EXCLUDE_R * EGO_EXCLUDE_R;
                for (const auto& pt : heightPass->points) {
                    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
                    double dxE = pt.x - egoX;
                    double dyE = pt.y - egoY;
                    if (dxE*dxE + dyE*dyE < egoExclR2) continue;
                    int cx = (int)((pt.x - ox) * invRes);
                    int cy = (int)((pt.y - oy) * invRes);
                    if (cx < 0 || cx >= w || cy < 0 || cy >= w) continue;
                    occ.data[cx + cy * w] = 100;
                }
                pubScanOcc.publish(occ);
            }
        }

        if (filtered->points.size() < (size_t)clusterMinPts) {
            double dtMs = (ros::WallTime::now() - t0).toSec() * 1000.0;
            ROS_INFO_THROTTLE(1.0, "No clusters (<%d pts) [%.1fms]", clusterMinPts, dtMs);
            return;
        }

        vector<pcl::PointIndices> clusterIndices;
        int ecMinPts = twoStageEnable ? twoStageStage1MinPts : clusterMinPts;

        bool adaptiveActive = false;
        double aTolEgoX = 0, aTolEgoY = 0;
        if (adaptiveTolEnable && !rangeImageEnable) {
            try {
                auto tf = tfBuffer.lookupTransform(
                    mapFrame, baseFrame, ros::Time(0), ros::Duration(0.05));
                aTolEgoX = tf.transform.translation.x;
                aTolEgoY = tf.transform.translation.y;
                adaptiveActive = true;
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(2.0,
                    "[detection] adaptive_tolerance: TF %s→%s failed (%s), using fixed cluster_tolerance",
                    baseFrame.c_str(), mapFrame.c_str(), ex.what());
            }
        }

        bool rangeImageActive = false;
        Eigen::Affine3d worldToLidar = Eigen::Affine3d::Identity();
        std::string lidarFrame = lidarFrameOverride.empty()
                                 ? msg->header.frame_id
                                 : lidarFrameOverride;
        if (rangeImageEnable) {
            try {
                auto tf = tfBuffer.lookupTransform(
                    mapFrame, lidarFrame,
                    ros::Time(0), ros::Duration(0.2));
                Eigen::Vector3d t(tf.transform.translation.x,
                                  tf.transform.translation.y,
                                  tf.transform.translation.z);
                Eigen::Quaterniond q(tf.transform.rotation.w,
                                     tf.transform.rotation.x,
                                     tf.transform.rotation.y,
                                     tf.transform.rotation.z);
                Eigen::Affine3d lidarPose = Eigen::Translation3d(t) * q;
                worldToLidar = lidarPose.inverse();
                rangeImageActive = true;
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(2.0,
                    "[detection] range_image: TF %s→%s failed (%s), falling back",
                    lidarFrame.c_str(), mapFrame.c_str(), ex.what());
            }
        }

        if (rangeImageActive) {
            const Eigen::Vector3d lidarPos = worldToLidar.inverse().translation();
            std::vector<pcl::PointIndices> orgClusters;
            if (useOrganizedRangeImage && !orgToFlat.empty()) {
                clusterRangeImage(input, lidarPos.x(), lidarPos.y(), lidarPos.z(),
                                  ecMinPts, clusterMaxPts, orgClusters);
                clusterIndices.clear();
                clusterIndices.reserve(orgClusters.size());
                for (auto& ci : orgClusters) {
                    pcl::PointIndices flat;
                    flat.indices.reserve(ci.indices.size());
                    for (int oi : ci.indices) {
                        if (oi < 0 || oi >= (int)orgToFlat.size()) continue;
                        int fi = orgToFlat[oi];
                        if (fi >= 0) flat.indices.push_back(fi);
                    }
                    if ((int)flat.indices.size() >= clusterMinPts) {
                        clusterIndices.push_back(std::move(flat));
                    }
                }
            } else {
                ROS_WARN_THROTTLE(2.0,
                    "[detection] range_image_enable=true but input cloud is not "
                    "organized (h=%u w=%u). Remap cloud_in to "
                    "/airy_range_image/organized_points or disable range_image.",
                    (unsigned)input->height, (unsigned)input->width);
            }
            publishRangeImages(msg->header.stamp, lidarFrame,
                               input, lidarPos.x(), lidarPos.y(), lidarPos.z());
        } else if (adaptiveActive) {
            double base  = adaptiveTolBase;
            double slope = adaptiveTolSlope;
            double tMax  = adaptiveTolMax;
            double egoX  = aTolEgoX;
            double egoY  = aTolEgoY;
            auto cond = [base, slope, tMax, egoX, egoY](
                const pcl::PointXYZI& a, const pcl::PointXYZI& b, float sqd) -> bool {
                double dA = std::sqrt((a.x - egoX)*(a.x - egoX) + (a.y - egoY)*(a.y - egoY));
                double dB = std::sqrt((b.x - egoX)*(b.x - egoX) + (b.y - egoY)*(b.y - egoY));
                double avgD = 0.5 * (dA + dB);
                double tol = base + slope * avgD;
                if (tol > tMax) tol = tMax;
                return (double)sqd <= tol * tol;
            };
            pcl::ConditionalEuclideanClustering<pcl::PointXYZI> cec(true);
            cec.setInputCloud(filtered);
            cec.setClusterTolerance(tMax);     // KdTree search radius (upper bound)
            cec.setMinClusterSize(ecMinPts);
            cec.setMaxClusterSize(clusterMaxPts);
            cec.setConditionFunction(cond);
            pcl::IndicesClusters out;
            cec.segment(out);
            clusterIndices.reserve(out.size());
            for (const auto& c : out) {
                pcl::PointIndices pi;
                pi.indices = c.indices;
                clusterIndices.push_back(std::move(pi));
            }
        } else {
            pcl::search::KdTree<pcl::PointXYZI>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZI>);
            tree->setInputCloud(filtered);
            pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
            ec.setClusterTolerance(clusterTol);
            ec.setMinClusterSize(ecMinPts);
            ec.setMaxClusterSize(clusterMaxPts);
            ec.setSearchMethod(tree);
            ec.setInputCloud(filtered);
            ec.extract(clusterIndices);
        }

        if (twoStageEnable || rangeAdaptiveEnable) {
            double egoX = 0, egoY = 0;
            bool hasEgo = false;
            if (rangeAdaptiveEnable) {
                try {
                    auto tf = tfBuffer.lookupTransform(
                        mapFrame, baseFrame, ros::Time(0), ros::Duration(0.05));
                    egoX = tf.transform.translation.x;
                    egoY = tf.transform.translation.y;
                    hasEgo = true;
                } catch (tf2::TransformException& ex) {
                    ROS_WARN_THROTTLE(2.0, "[detection] TF %s→%s lookup failed: %s",
                                      baseFrame.c_str(), mapFrame.c_str(), ex.what());
                }
            }
            vector<pcl::PointIndices> kept;
            kept.reserve(clusterIndices.size());
            int dropFragSize = 0, dropFarMinPts = 0;
            for (const auto& indices : clusterIndices) {
                if (indices.indices.empty()) continue;
                float xMn=INFINITY, xMx=-INFINITY, yMn=INFINITY, yMx=-INFINITY;
                float cx=0, cy=0;
                for (int idx : indices.indices) {
                    const auto& pt = filtered->points[idx];
                    xMn=min(xMn,pt.x); xMx=max(xMx,pt.x);
                    yMn=min(yMn,pt.y); yMx=max(yMx,pt.y);
                    cx+=pt.x; cy+=pt.y;
                }
                cx /= indices.indices.size();
                cy /= indices.indices.size();
                if (twoStageEnable) {
                    if ((xMx - xMn) > twoStageMaxFragmentXY ||
                        (yMx - yMn) > twoStageMaxFragmentXY) {
                        dropFragSize++;
                        continue;
                    }
                }
                if (rangeAdaptiveEnable) {
                    int minRequired = clusterMinPts;
                    if (hasEgo) {
                        double dx = cx - egoX, dy = cy - egoY;
                        double dist = std::sqrt(dx*dx + dy*dy);
                        double dEff = std::max((double)rangeAdaptiveRefDist, dist);
                        double scale = (double)rangeAdaptiveRefDist / dEff;
                        minRequired = std::max(rangeAdaptiveMinPtsFar,
                                               (int)std::round(clusterMinPts * scale * scale));
                    }
                    if ((int)indices.indices.size() < minRequired) {
                        dropFarMinPts++;
                        continue;
                    }
                } else if (twoStageEnable) {
                }
                kept.push_back(indices);
            }
            if (dropFragSize || dropFarMinPts) {
                ROS_INFO_THROTTLE(2.0,
                    "[detection] pre-merge drop: %d frag>size, %d below adaptive min_pts",
                    dropFragSize, dropFarMinPts);
            }
            clusterIndices = std::move(kept);
        }

        struct ClusterInfo {
            float cx, cy, cz;  // centroid
            vector<int> pointIndices;  // indices into filtered
        };
        vector<ClusterInfo> clusters;
        for (const auto& indices : clusterIndices) {
            ClusterInfo ci;
            ci.cx = ci.cy = ci.cz = 0;
            ci.pointIndices = indices.indices;
            for (int idx : indices.indices) {
                ci.cx += filtered->points[idx].x;
                ci.cy += filtered->points[idx].y;
                ci.cz += filtered->points[idx].z;
            }
            float n = indices.indices.size();
            ci.cx /= n; ci.cy /= n; ci.cz /= n;
            clusters.push_back(ci);
        }

        vector<int> parent(clusters.size());
        iota(parent.begin(), parent.end(), 0);
        function<int(int)> find = [&](int x) {
            return parent[x] == x ? x : parent[x] = find(parent[x]);
        };
        for (size_t i = 0; i < clusters.size(); i++) {
            for (size_t j = i + 1; j < clusters.size(); j++) {
                float dx = clusters[i].cx - clusters[j].cx;
                float dy = clusters[i].cy - clusters[j].cy;
                if (sqrt(dx*dx + dy*dy) < clusterMergeDist) {
                    parent[find(i)] = find(j);
                }
            }
        }

        map<int, vector<int>> mergedGroups;
        for (size_t i = 0; i < clusters.size(); i++) {
            mergedGroups[find(i)].push_back(i);
        }

        pcl::PointCloud<pcl::PointXYZI>::Ptr objCloud(new pcl::PointCloud<pcl::PointXYZI>);
        visualization_msgs::MarkerArray markers;

        visualization_msgs::Marker clearMarker;
        clearMarker.action = visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(clearMarker);

        bool useClosestPoint = (measurementPointMode == "closest_point");
        bool useBoxFit       = (measurementPointMode == "box_fit");
        double egoX = 0, egoY = 0;
        bool hasEgo = false;
        if (useClosestPoint || useBoxFit) {
            try {
                auto tf = tfBuffer.lookupTransform(
                    mapFrame, baseFrame, ros::Time(0), ros::Duration(0.05));
                egoX = tf.transform.translation.x;
                egoY = tf.transform.translation.y;
                hasEgo = true;
            } catch (tf2::TransformException& ex) {
                ROS_WARN_THROTTLE(2.0,
                    "[detection] %s mode: TF %s→%s failed (%s), falling back to bbox_center",
                    measurementPointMode.c_str(),
                    baseFrame.c_str(), mapFrame.c_str(), ex.what());
            }
        }

        int id = 0;
        int dropSorEmpty = 0, dropIntensityWall = 0;
        for (const auto& [root, group] : mergedGroups) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr groupCloud(new pcl::PointCloud<pcl::PointXYZI>);
            for (int ci : group) {
                for (int idx : clusters[ci].pointIndices) {
                    groupCloud->points.push_back(filtered->points[idx]);
                }
            }
            if (groupCloud->points.empty()) continue;

            if (sorEnable && (int)groupCloud->points.size() > sorMeanK) {
                pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
                sor.setInputCloud(groupCloud);
                sor.setMeanK(sorMeanK);
                sor.setStddevMulThresh(sorStddev);
                pcl::PointCloud<pcl::PointXYZI>::Ptr cleaned(new pcl::PointCloud<pcl::PointXYZI>);
                sor.filter(*cleaned);
                if (cleaned->points.empty()) {
                    dropSorEmpty++;
                    continue;
                }
                groupCloud = cleaned;
            }

            float xMin = INFINITY, xMax = -INFINITY;
            float yMin = INFINITY, yMax = -INFINITY;
            float zMin = INFINITY, zMax = -INFINITY;
            for (const auto& pt : groupCloud->points) {
                xMin = min(xMin, pt.x); xMax = max(xMax, pt.x);
                yMin = min(yMin, pt.y); yMax = max(yMax, pt.y);
                zMin = min(zMin, pt.z); zMax = max(zMax, pt.z);
            }
            float sizeX = xMax - xMin;
            float sizeY = yMax - yMin;
            float sizeZ = zMax - zMin;
            if (sizeX > maxClusterXY || sizeY > maxClusterXY) continue;
            if (minClusterXY > 0.0 &&
                (sizeX < minClusterXY || sizeY < minClusterXY)) continue;
            bool skipMinZ = false;
            if (rangeZDisableDist > 0.0 && hasEgo) {
                float cx = 0.5f * (xMin + xMax);
                float cy = 0.5f * (yMin + yMax);
                double dEgo = std::sqrt((cx - egoX) * (cx - egoX)
                                      + (cy - egoY) * (cy - egoY));
                if (dEgo > rangeZDisableDist) skipMinZ = true;
            }
            if (!skipMinZ && sizeZ < minClusterZ) continue;

            if (intensityFilterEnable) {
                double sumI = 0.0, sumI2 = 0.0;
                for (const auto& pt : groupCloud->points) {
                    sumI  += pt.intensity;
                    sumI2 += (double)pt.intensity * pt.intensity;
                }
                double n = (double)groupCloud->points.size();
                double meanI = sumI / n;
                double varI  = std::max(0.0, sumI2 / n - meanI * meanI);
                double stdI  = std::sqrt(varI);
                if (meanI > intensityMaxMean && stdI < intensityMinStd) {
                    dropIntensityWall++;
                    continue;
                }
            }

            for (const auto& pt : groupCloud->points) {
                objCloud->points.push_back(pt);
            }

            visualization_msgs::Marker m;
            m.header.stamp = msg->header.stamp;
            m.header.frame_id = mapFrame;
            m.ns = "detection";
            m.id = id++;
            m.type = visualization_msgs::Marker::CUBE;
            m.action = visualization_msgs::Marker::ADD;
            double measX, measY, measZ;
            double measYaw = 0;        // box_fit publishes yaw; others leave 0
            bool   haveMeasYaw = false;

            if (useClosestPoint && hasEgo) {
                double dMin2 = std::numeric_limits<double>::infinity();
                for (const auto& pt : groupCloud->points) {
                    double dx = pt.x - egoX, dy = pt.y - egoY;
                    double d2 = dx*dx + dy*dy;
                    if (d2 < dMin2) dMin2 = d2;
                }
                double dMin = std::sqrt(dMin2);
                double dCut2 = (dMin + closestPointBand) * (dMin + closestPointBand);
                double sx = 0, sy = 0, sz = 0; int cnt = 0;
                for (const auto& pt : groupCloud->points) {
                    double dx = pt.x - egoX, dy = pt.y - egoY;
                    if (dx*dx + dy*dy <= dCut2) {
                        sx += pt.x; sy += pt.y; sz += pt.z; cnt++;
                    }
                }
                measX = sx / cnt;
                measY = sy / cnt;
                measZ = sz / cnt;
            } else if (useBoxFit && hasEgo && groupCloud->points.size() >= 3) {
                double mx = 0, my = 0;
                for (const auto& pt : groupCloud->points) { mx += pt.x; my += pt.y; }
                int Np = (int)groupCloud->points.size();
                mx /= Np; my /= Np;
                double Sxx = 0, Sxy = 0, Syy = 0;
                for (const auto& pt : groupCloud->points) {
                    double dx = pt.x - mx, dy = pt.y - my;
                    Sxx += dx*dx; Sxy += dx*dy; Syy += dy*dy;
                }
                double yawPCA = 0.5 * std::atan2(2.0 * Sxy, Sxx - Syy);

                double c = std::cos(yawPCA), s = std::sin(yawPCA);
                double uMn = std::numeric_limits<double>::infinity(), uMx = -uMn;
                double vMn = std::numeric_limits<double>::infinity(), vMx = -vMn;
                for (const auto& pt : groupCloud->points) {
                    double dx = pt.x - mx, dy = pt.y - my;
                    double u =  c*dx + s*dy;
                    double v = -s*dx + c*dy;
                    if (u < uMn) uMn = u; if (u > uMx) uMx = u;
                    if (v < vMn) vMn = v; if (v > vMx) vMx = v;
                }
                double egoLU =  c*(egoX - mx) + s*(egoY - my);
                double egoLV = -s*(egoX - mx) + c*(egoY - my);

                double L = boxFitLength, W = boxFitWidth;
                double extU = uMx - uMn, extV = vMx - vMn;
                if (extV > extU) { std::swap(L, W); }  // perp is the longer axis

                auto anchorAxis = [&](double mn, double mx, double ext,
                                      double sz, double egoL) -> double {
                    if (ext >= sz) return (mn + mx) * 0.5;            // box fully visible
                    if (egoL < mn) return mn + 0.5 * sz;              // ego on min side → far face hidden
                    if (egoL > mx) return mx - 0.5 * sz;              // ego on max side → far face hidden
                    return (mn + mx) * 0.5;                            // ego "inside" — fallback
                };
                double uC = anchorAxis(uMn, uMx, extU, L, egoLU);
                double vC = anchorAxis(vMn, vMx, extV, W, egoLV);

                measX = mx + c*uC - s*vC;
                measY = my + s*uC + c*vC;
                measZ = (zMin + zMax) / 2.0;
                measYaw = yawPCA;
                haveMeasYaw = true;

                xMin = -L * 0.5; xMax = L * 0.5;     // reused below for m.scale
                yMin = -W * 0.5; yMax = W * 0.5;
            } else {
                measX = (xMin + xMax) / 2.0;
                measY = (yMin + yMax) / 2.0;
                measZ = (zMin + zMax) / 2.0;
            }
            m.pose.position.x = measX;
            m.pose.position.y = measY;
            m.pose.position.z = measZ;
            if (haveMeasYaw) {
                m.pose.orientation.z = std::sin(measYaw * 0.5);
                m.pose.orientation.w = std::cos(measYaw * 0.5);
            } else {
                m.pose.orientation.w = 1.0;
            }
            m.scale.x = xMax - xMin;
            m.scale.y = yMax - yMin;
            m.scale.z = zMax - zMin;
            m.color.r = 1.0; m.color.g = 0.2; m.color.b = 0.0; m.color.a = 0.5;
            m.lifetime = ros::Duration(0.5);
            markers.markers.push_back(m);
        }
        if (dropSorEmpty || dropIntensityWall) {
            ROS_INFO_THROTTLE(2.0,
                "[detection] post-merge drop: %d SOR-empty, %d intensity-wall",
                dropSorEmpty, dropIntensityWall);
        }

        objCloud->width = objCloud->points.size();
        objCloud->height = 1;
        objCloud->is_dense = true;

        sensor_msgs::PointCloud2 objMsg;
        pcl::toROSMsg(*objCloud, objMsg);
        objMsg.header.stamp = msg->header.stamp;
        objMsg.header.frame_id = mapFrame;
        pubObjects.publish(objMsg);
        pubMarkers.publish(markers);

        double dtMs = (ros::WallTime::now() - t0).toSec() * 1000.0;
        ROS_INFO_THROTTLE(1.0, "Detected %lu objects (%lu filtered pts) [%.1fms = %.0fHz]",
                          clusterIndices.size(), filtered->points.size(),
                          dtMs, dtMs > 0 ? 1000.0 / dtMs : 0);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "detection_node");
    DetectionNode node;
    ros::spin();
    return 0;
}
