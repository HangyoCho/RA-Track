/**
 * ra_track_node.cpp — RA-Track: raceline-aware LiDAR opponent tracker
 *
 *   1. RacelineKF: single-model Kalman filter in the racing line's Frenet
 *      frame (speed-profile-shaped longitudinal model, lateral spring to the
 *      line, anisotropic R, robust update) — see raceline_kf.hpp
 *   2. Measurement update at the detection (scan) stamp; the published state
 *      is predicted to the publish stamp, so detection latency does not show
 *      up as lag
 *   3. 100 Hz predict tick, 30 Hz publish
 *   4. Hungarian data association + status-counter track lifecycle
 *   5. Confirmation once the speed estimate has converged
 *   6. Detection merge, lateral corridor gate, single-target selection
 *   7. Boundary / close-range phantom / visible-timeout track kill
 *   8. Raceline-based, d-aware trajectory prediction (time + distance)
 *
 * Subscribes:
 *   - detection/markers (MarkerArray)
 *   - detection/scan_occupancy (OccupancyGrid)
 *   - /global_waypoints (WpntArray) — required: no track is born before it
 *   - odom_topic (Odometry) — ego state
 *
 * Publishes:
 *   - tracking/obstacles (ObstacleArray)
 *   - tracking/prediction, tracking/prediction_dist (PoseArray)
 *   - /opponent_prediction/obstacles(_pred, _pred_dist)
 *   - tracking/markers, tracking/poses, tracking/relative_poses, tracking/zone
 *   - tracking/debug (Float64MultiArray, one row per measurement update)
 */

#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PoseArray.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <f110_msgs/Obstacle.h>
#include <f110_msgs/ObstacleArray.h>
#include <f110_msgs/Prediction.h>
#include <f110_msgs/PredictionArray.h>
#include <f110_msgs/WpntArray.h>
#include <dynamic_reconfigure/server.h>
#include <dynamic_reconfigure/Config.h>
#include <ros/package.h>
#include <std_msgs/Float64MultiArray.h>
#include <ra_track/TrackingConfig.h>
#include "raceline_kf.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

using namespace std;

static double normalizeAngle(double a) {
    while (a > M_PI)  a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct Detection {
    Eigen::Vector2d pos;
    double z;
    Eigen::Vector3d size;
    double stamp;   // scan stamp [s]
};

struct Track {
    int id;
    RacelineKF kf;

    // Cartesian view of the filter at its view time (TrackingNode::syncCartesian).
    double x = 0.0, y = 0.0, psi = 0.0, v = 0.0;
    Eigen::Matrix2d Pxy = Eigen::Matrix2d::Identity();

    bool confirmed = false;
    double lastZ;                       // raceline z at the track + obstacle_z_offset
    double sizeX = 0.3, sizeY = 0.3, sizeZ = 0.3;

    int statusCounter = 1;
    int statusCounterMax;               // upper threshold (prevents unlimited accumulation)
    int age = 0;                        // predict ticks since creation
    double lastMatchTime;
    double emptyOccSince = -1.0;

    double avgNIS = 0.0;
    double quality = 0.1;

    Track(int id_, double z, double t, int counterMax)
        : id(id_), lastZ(z), statusCounterMax(counterMax), lastMatchTime(t) {}

    void onMatch(int matchWeight = 2) {
        statusCounter = min(statusCounter + matchWeight, statusCounterMax);
    }
    void onMiss() { statusCounter -= 1; }
    bool isDead() const { return statusCounter <= 0; }

    void updateQuality() {
        double counterRatio = (double)statusCounter / statusCounterMax;
        double nisScore = (avgNIS > 0 && avgNIS < 7.0) ? 1.0 : 0.5;
        double ageScore = min(1.0, age / 30.0);
        quality = counterRatio * 0.4 + nisScore * 0.3 + ageScore * 0.3;
        quality = min(1.0, max(0.0, quality));
    }
};

class Hungarian {
public:
    static vector<int> solve(const vector<vector<double>>& cost, int nRows, int nCols) {
        if (nRows == 0 || nCols == 0) return vector<int>(nRows, -1);

        int n = max(nRows, nCols);
        vector<vector<double>> C(n, vector<double>(n, 0));
        for (int i = 0; i < nRows; i++)
            for (int j = 0; j < nCols; j++)
                C[i][j] = cost[i][j];

        vector<double> u(n+1), v(n+1);
        vector<int> p(n+1), way(n+1);

        for (int i = 1; i <= n; i++) {
            vector<double> minv(n+1, 1e18);
            vector<bool> used(n+1, false);
            p[0] = i;
            int j0 = 0;

            do {
                used[j0] = true;
                int i0 = p[j0], j1 = 0;
                double delta = 1e18;

                for (int j = 1; j <= n; j++) {
                    if (!used[j]) {
                        double cur = C[i0-1][j-1] - u[i0] - v[j];
                        if (cur < minv[j]) {
                            minv[j] = cur;
                            way[j] = j0;
                        }
                        if (minv[j] < delta) {
                            delta = minv[j];
                            j1 = j;
                        }
                    }
                }

                for (int j = 0; j <= n; j++) {
                    if (used[j]) {
                        u[p[j]] += delta;
                        v[j] -= delta;
                    } else {
                        minv[j] -= delta;
                    }
                }
                j0 = j1;
            } while (p[j0] != 0);

            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0);
        }

        vector<int> result(nRows, -1);
        for (int j = 1; j <= n; j++) {
            if (p[j] > 0 && p[j] <= nRows && j <= nCols) {
                if (cost[p[j]-1][j-1] < 1e9) {
                    result[p[j]-1] = j - 1;
                }
            }
        }
        return result;
    }
};

class TrackingNode {
private:
    ros::NodeHandle nh;
    ros::Subscriber subMarkers, subWaypoints, subOdom, subScanOcc;

    nav_msgs::OccupancyGrid lastOccGrid;
    bool hasOccGrid = false;
    ros::Publisher pubTracked, pubPoses, pubRelPoses, pubObstacles, pubPrediction, pubOppPredObstacles, pubOppPredArray;
    ros::Publisher pubPredictionDist, pubOppPredArrayDist;
    ros::Publisher pubTrackingZone;     // /tracking/zone — corridor + lateral-gate markers
    ros::Publisher pubDebug;            // /tracking/debug — one row per measurement update
    ros::Timer predictTimer;            // 100 Hz predict tick
    ros::Timer vizTimer;                // 30 Hz publish

    vector<f110_msgs::Wpnt> waypoints;
    bool hasFrenet = false;
    double trackLength = 0;

    tf2_ros::Buffer tfBuffer;
    tf2_ros::TransformListener tfListener;
    string baseFrame;
    string mapFrame;
    double tfTimeout;               // [s] TF lookup wait inside timers (0 = non-blocking)

    vector<Track> tracks;
    int nextId = 0;

    double egoX = 0, egoY = 0, egoYaw = 0;
    double egoVx = 0, egoVy = 0;
    bool hasEgo = false;

    // Filter
    RacelineKF::Params kfPrm;
    double confirmSigmaSdot;        // [m/s] confirm a track once its speed std is below this (0: off)
    int    confirmMaxUpdates;       // ... or after this many updates regardless
    double predictRate;             // [Hz] predict tick
    double detectionDelay;          // [s] fallback latency when a detection has no usable stamp

    // Association / lifecycle
    double gateDistance;            // max matching distance [m]
    int minConfirmCount;            // status counter threshold to confirm
    int statusCounterMax;           // max status counter value
    double mergeDistance;
    double obstacleZOffset;         // [m] cluster centroid z - this = ground-level z
    double assocLateralGate;        // corridor gate as a fraction of the wall distance
    double assocLateralJumpGate;    // [m] reject a pair whose lateral jump exceeds this (0: off)
    bool singleTargetMode;
    double vehicleSizeMin = 0.15;   // [m] below this max-dim a cluster is point-noise
    double vehicleSizeMax = 1.20;   // [m] above this it's a wall slab, not a car
    double vehicleSpeedRef = 1.5;   // [m/s] speed at which the motion score saturates
    double oppWQuality = 0.30, oppWCov = 0.25, oppWSize = 0.15, oppWMove = 0.30;

    // Kill rules
    double visibleNoMatchTimeoutSec;
    bool   visibleTimeoutUseDistance = true;
    double visibleTimeoutDistance = 5.0;  // [m] coast budget
    double visibleTimeoutMin = 0.5;       // [s] lower clamp on dist/speed
    double visibleTimeoutMax = 2.0;       // [s] upper clamp (static tracks exempt)
    double occupancyPoseMarginM = 0.20;   // [m] inflation around the track footprint
    bool   occupancyKillEnable = true;
    double phantomKillDistance = 2.5;     // [m] fixed fallback radius
    double phantomKillDistMin = 1.0;      // [m]
    double phantomKillDistMax = 2.5;      // [m]
    double phantomKillDistRefSpeed = 4.0; // [m/s] ego speed at which radius = max
    double phantomKillEmptySec = 0.25;    // [s]

    // Prediction
    int predictionHorizonSteps;
    double predictionDt;
    double predictionLateralClamp;      // [m] clamp |d| for the raceline-based prediction
    double maneuverLatVelThresh = 0.4;  // [m/s] |d_dot| above which the prediction diverges off the line
    double predictionAccelMax = 4.0;    // [m/s^2]
    bool   predictionSpeedProfile;      // scale prediction speed by raceline_v(future_s)
    bool   predictionLateralProfile;    // scale lateral d by the track bound at future_s
    int    oppPredLookaheadSteps;       // /opponent_prediction/obstacles lookahead [steps]
    bool   predictionOvertakeMode;      // hold the distance from the closer wall during an overtake
    double overtakeEngageDistance;      // [m]
    double overtakeLateralThreshold;    // [m]
    double predictionWallSafetyMargin;  // [m]
    bool   predictionWallClampEnable;

    // Visualization
    double covEllipseSigma;
    double covEllipseAlpha;

    boost::recursive_mutex dynMutex;   // shared with the server: updateConfig() may run inside dynCb
    std::unique_ptr<dynamic_reconfigure::Server<ra_track::TrackingConfig>> dynServer;

public:
    TrackingNode() : tfListener(tfBuffer) {
        ros::NodeHandle pnh("~");

        mapFrame           = pnh.param("map_frame", string("map"));
        baseFrame          = pnh.param("base_frame", string("base_link"));
        tfTimeout          = pnh.param("tf_timeout", 0.0);
        predictRate        = pnh.param("predict_rate", 100.0);
        detectionDelay     = pnh.param("detection_delay", 0.05);

        kfPrm.r_sigma_s       = pnh.param("kf_r_sigma_s", kfPrm.r_sigma_s);
        kfPrm.r_sigma_d       = pnh.param("kf_r_sigma_d", kfPrm.r_sigma_d);
        kfPrm.omega           = pnh.param("kf_omega", kfPrm.omega);
        kfPrm.q_lat           = pnh.param("kf_q_lat", kfPrm.q_lat);
        kfPrm.q_lon           = pnh.param("kf_q_lon", kfPrm.q_lon);
        kfPrm.a_max           = pnh.param("kf_a_max", kfPrm.a_max);
        kfPrm.init_sigma_sdot = pnh.param("kf_init_sigma_sdot", kfPrm.init_sigma_sdot);
        kfPrm.gate_chi2       = pnh.param("kf_gate_chi2", kfPrm.gate_chi2);
        confirmSigmaSdot      = pnh.param("confirm_sigma_sdot", 0.7);
        confirmMaxUpdates     = pnh.param("confirm_max_updates", 10);

        gateDistance       = pnh.param("gate_distance", 2.205);
        minConfirmCount    = pnh.param("min_confirm_count", 3);
        statusCounterMax   = pnh.param("status_counter_max", 10);
        mergeDistance      = pnh.param("merge_distance", 0.15);
        obstacleZOffset    = pnh.param("obstacle_z_offset", 0.15);
        assocLateralGate   = pnh.param("assoc_lateral_gate", 0.75);
        assocLateralJumpGate = pnh.param("assoc_lateral_jump_gate", 0.0);
        singleTargetMode   = pnh.param("single_target_mode", false);
        vehicleSizeMin     = pnh.param("vehicle_size_min", 0.15);
        vehicleSizeMax     = pnh.param("vehicle_size_max", 1.20);
        vehicleSpeedRef    = pnh.param("vehicle_speed_ref", 1.5);
        oppWQuality        = pnh.param("opp_w_quality", 0.30);
        oppWCov            = pnh.param("opp_w_cov", 0.25);
        oppWSize           = pnh.param("opp_w_size", 0.15);
        oppWMove           = pnh.param("opp_w_move", 0.30);

        visibleNoMatchTimeoutSec  = pnh.param("visible_no_match_timeout_sec", 1.5);
        visibleTimeoutUseDistance = pnh.param("visible_timeout_use_distance", true);
        visibleTimeoutDistance    = pnh.param("visible_timeout_distance", 5.0);
        visibleTimeoutMin         = pnh.param("visible_timeout_min", 0.5);
        visibleTimeoutMax         = pnh.param("visible_timeout_max", 2.0);
        occupancyKillEnable       = pnh.param("occupancy_kill_enable", true);
        occupancyPoseMarginM      = max(0.0, pnh.param("occupancy_pose_margin_m", 0.20));
        phantomKillDistance       = max(0.0, pnh.param("phantom_kill_distance", 2.5));
        phantomKillDistMin        = pnh.param("phantom_kill_dist_min", 1.0);
        phantomKillDistMax        = pnh.param("phantom_kill_dist_max", 2.5);
        phantomKillDistRefSpeed   = pnh.param("phantom_kill_dist_ref_speed", 4.0);
        phantomKillEmptySec       = pnh.param("phantom_kill_empty_sec", 0.25);

        predictionHorizonSteps     = pnh.param("prediction_horizon_steps", 30);
        predictionDt               = pnh.param("prediction_dt", 0.1);
        predictionLateralClamp     = pnh.param("prediction_lateral_clamp", 0.75);
        predictionSpeedProfile     = pnh.param("prediction_speed_profile", false);
        predictionLateralProfile   = pnh.param("prediction_lateral_profile", false);
        maneuverLatVelThresh       = pnh.param("maneuver_lat_vel_thresh", 0.4);
        predictionAccelMax         = pnh.param("prediction_accel_max", 4.0);
        oppPredLookaheadSteps      = max(0, pnh.param("opp_pred_lookahead_steps", 1));
        predictionOvertakeMode     = pnh.param("prediction_overtake_mode", false);
        overtakeEngageDistance     = pnh.param("overtake_engage_distance", 5.0);
        overtakeLateralThreshold   = pnh.param("overtake_lateral_threshold", 0.30);
        predictionWallSafetyMargin = max(0.0, pnh.param("prediction_wall_safety_margin", 0.10));
        predictionWallClampEnable  = pnh.param("prediction_wall_clamp_enable", true);

        covEllipseSigma = pnh.param("cov_ellipse_sigma", 1.0);
        covEllipseAlpha = pnh.param("cov_ellipse_alpha", 0.10);

        subMarkers   = nh.subscribe("detection/markers", 1, &TrackingNode::cbMarkers, this);
        subWaypoints = nh.subscribe("/global_waypoints", 1, &TrackingNode::cbWaypoints, this);
        std::string odomTopic = pnh.param("odom_topic", std::string("/car_state/odom"));
        subOdom      = nh.subscribe(odomTopic, 1, &TrackingNode::cbOdom, this);
        ROS_INFO("[RA-Track] Subscribing to odom topic: %s", odomTopic.c_str());
        subScanOcc   = nh.subscribe("detection/scan_occupancy", 1, &TrackingNode::cbScanOcc, this);

        pubTracked    = nh.advertise<visualization_msgs::MarkerArray>("tracking/markers", 5);
        pubPoses      = nh.advertise<geometry_msgs::PoseArray>("tracking/poses", 5);
        pubRelPoses   = nh.advertise<geometry_msgs::PoseArray>("tracking/relative_poses", 5);
        pubObstacles  = nh.advertise<f110_msgs::ObstacleArray>("tracking/obstacles", 5);
        pubDebug      = nh.advertise<std_msgs::Float64MultiArray>("tracking/debug", 50);
        pubTrackingZone = nh.advertise<visualization_msgs::MarkerArray>(
            "tracking/zone", 1, true);  // latched — republished on raceline / dyn-reconf changes
        pubPrediction = nh.advertise<geometry_msgs::PoseArray>("tracking/prediction", 5);
        pubOppPredObstacles = nh.advertise<f110_msgs::ObstacleArray>("/opponent_prediction/obstacles", 5);
        pubOppPredArray     = nh.advertise<f110_msgs::PredictionArray>("/opponent_prediction/obstacles_pred", 5);
        pubPredictionDist    = nh.advertise<geometry_msgs::PoseArray>("tracking/prediction_dist", 5);
        pubOppPredArrayDist  = nh.advertise<f110_msgs::PredictionArray>("/opponent_prediction/obstacles_pred_dist", 5);

        predictTimer = nh.createTimer(ros::Duration(1.0 / predictRate), &TrackingNode::cbPredict, this);
        vizTimer = nh.createTimer(ros::Duration(1.0 / 30.0),
            [this](const ros::TimerEvent&) { publishAll(); });

        {
            ros::NodeHandle dynNh("~");
            dynServer = std::make_unique<dynamic_reconfigure::Server<ra_track::TrackingConfig>>(dynMutex, dynNh);
            ra_track::TrackingConfig seed = ra_track::TrackingConfig::__getDefault__();
            seed.gate_distance                = gateDistance;
            seed.min_confirm_count            = minConfirmCount;
            seed.status_counter_max           = statusCounterMax;
            seed.visible_no_match_timeout_sec = visibleNoMatchTimeoutSec;
            seed.visible_timeout_use_distance = visibleTimeoutUseDistance;
            seed.visible_timeout_distance     = visibleTimeoutDistance;
            seed.visible_timeout_min          = visibleTimeoutMin;
            seed.visible_timeout_max          = visibleTimeoutMax;
            seed.occupancy_kill_enable        = occupancyKillEnable;
            seed.occupancy_pose_margin_m      = occupancyPoseMarginM;
            seed.phantom_kill_distance        = phantomKillDistance;
            seed.phantom_kill_dist_min        = phantomKillDistMin;
            seed.phantom_kill_dist_max        = phantomKillDistMax;
            seed.phantom_kill_dist_ref_speed  = phantomKillDistRefSpeed;
            seed.kf_r_sigma_s                 = kfPrm.r_sigma_s;
            seed.kf_r_sigma_d                 = kfPrm.r_sigma_d;
            seed.kf_omega                     = kfPrm.omega;
            seed.kf_q_lat                     = kfPrm.q_lat;
            seed.kf_q_lon                     = kfPrm.q_lon;
            seed.kf_gate_chi2                 = kfPrm.gate_chi2;
            seed.confirm_sigma_sdot           = confirmSigmaSdot;
            seed.confirm_max_updates          = confirmMaxUpdates;
            seed.assoc_lateral_gate           = assocLateralGate;
            seed.assoc_lateral_jump_gate      = assocLateralJumpGate;
            seed.maneuver_lat_vel_thresh      = maneuverLatVelThresh;
            seed.prediction_accel_max         = predictionAccelMax;
            seed.single_target_mode           = singleTargetMode;
            seed.prediction_overtake_mode     = predictionOvertakeMode;
            seed.overtake_engage_distance     = overtakeEngageDistance;
            seed.overtake_lateral_threshold   = overtakeLateralThreshold;
            seed.save_to_yaml                 = false;
            dynServer->updateConfig(seed);
            dynServer->setCallback(boost::bind(&TrackingNode::dynCb, this, _1, _2));
        }

        ROS_INFO("[RA-Track] Ready: gate=%.2fm, confirm=%d (+ sigma_sdot<%.2f), counterMax=%d, "
                 "predictRate=%.0fHz, singleTarget=%s",
                 gateDistance, minConfirmCount, confirmSigmaSdot, statusCounterMax,
                 predictRate, singleTargetMode ? "true" : "false");
        ROS_INFO("[RA-Track] KF: r_s=%.2f r_d=%.2f omega=%.2f q_lat=%.2f q_lon=%.2f gate=%.2f",
                 kfPrm.r_sigma_s, kfPrm.r_sigma_d, kfPrm.omega, kfPrm.q_lat,
                 kfPrm.q_lon, kfPrm.gate_chi2);
    }

    void dynCb(ra_track::TrackingConfig& cfg, uint32_t /*level*/) {
        gateDistance                = cfg.gate_distance;
        minConfirmCount             = cfg.min_confirm_count;
        statusCounterMax            = cfg.status_counter_max;
        visibleNoMatchTimeoutSec    = cfg.visible_no_match_timeout_sec;
        visibleTimeoutUseDistance   = cfg.visible_timeout_use_distance;
        visibleTimeoutDistance      = cfg.visible_timeout_distance;
        visibleTimeoutMin           = cfg.visible_timeout_min;
        visibleTimeoutMax           = cfg.visible_timeout_max;
        occupancyKillEnable         = cfg.occupancy_kill_enable;
        occupancyPoseMarginM        = max(0.0, (double)cfg.occupancy_pose_margin_m);
        phantomKillDistance         = max(0.0, (double)cfg.phantom_kill_distance);
        phantomKillDistMin          = cfg.phantom_kill_dist_min;
        phantomKillDistMax          = cfg.phantom_kill_dist_max;
        phantomKillDistRefSpeed     = cfg.phantom_kill_dist_ref_speed;
        kfPrm.r_sigma_s             = cfg.kf_r_sigma_s;
        kfPrm.r_sigma_d             = cfg.kf_r_sigma_d;
        kfPrm.omega                 = cfg.kf_omega;
        kfPrm.q_lat                 = cfg.kf_q_lat;
        kfPrm.q_lon                 = cfg.kf_q_lon;
        kfPrm.gate_chi2             = cfg.kf_gate_chi2;
        confirmSigmaSdot            = cfg.confirm_sigma_sdot;
        confirmMaxUpdates           = cfg.confirm_max_updates;
        assocLateralGate            = cfg.assoc_lateral_gate;
        assocLateralJumpGate        = cfg.assoc_lateral_jump_gate;
        maneuverLatVelThresh        = cfg.maneuver_lat_vel_thresh;
        predictionAccelMax          = cfg.prediction_accel_max;
        singleTargetMode            = cfg.single_target_mode;
        predictionOvertakeMode      = cfg.prediction_overtake_mode;
        overtakeEngageDistance      = cfg.overtake_engage_distance;
        overtakeLateralThreshold    = cfg.overtake_lateral_threshold;
        for (auto& trk : tracks) trk.kf.prm = kfPrm;
        ROS_INFO_THROTTLE(0.5, "[RA-Track] dynamic_reconfigure update applied");
        publishTrackingZone();

        if (cfg.save_to_yaml) {
            cfg.save_to_yaml = false;
            std::string path = ros::package::getPath("ra_track")
                             + "/config/ra_track_node_params.yaml";
            dumpCfgToYaml(cfg, path, "tracking");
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

    void cbOdom(const nav_msgs::Odometry::ConstPtr& msg) {
        egoX  = msg->pose.pose.position.x;
        egoY  = msg->pose.pose.position.y;
        egoVx = msg->twist.twist.linear.x;
        egoVy = msg->twist.twist.linear.y;
        double q_z = msg->pose.pose.orientation.z;
        double q_w = msg->pose.pose.orientation.w;
        egoYaw = 2.0 * atan2(q_z, q_w);
        hasEgo = true;
    }

    void cbScanOcc(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        lastOccGrid = *msg;
        hasOccGrid = true;
    }

    bool isOccupancyAtTrack(const Track& trk) const {
        if (!occupancyKillEnable) return true;
        if (!hasOccGrid) return true;
        const int w = (int)lastOccGrid.info.width;
        const int h = (int)lastOccGrid.info.height;
        if (w <= 0 || h <= 0) return true;
        const double ox = lastOccGrid.info.origin.position.x;
        const double oy = lastOccGrid.info.origin.position.y;
        const double res = lastOccGrid.info.resolution;
        if (res <= 0) return true;
        double radiusX = trk.sizeX * 0.5 + occupancyPoseMarginM;
        double radiusY = trk.sizeY * 0.5 + occupancyPoseMarginM;
        int rx = (int)std::ceil(radiusX / res);
        int ry = (int)std::ceil(radiusY / res);
        int cx = (int)((trk.x - ox) / res);
        int cy = (int)((trk.y - oy) / res);
        for (int dy = -ry; dy <= ry; dy++) {
            for (int dx = -rx; dx <= rx; dx++) {
                int x = cx + dx;
                int y = cy + dy;
                if (x < 0 || x >= w || y < 0 || y >= h) continue;
                if (lastOccGrid.data[x + y * w] >= 50) return true;
            }
        }
        return false;
    }

    void cbWaypoints(const f110_msgs::WpntArray::ConstPtr& msg) {
        const size_t nPrev = waypoints.size();
        const double lPrev = trackLength;
        waypoints = msg->wpnts;
        hasFrenet = waypoints.size() >= 2;
        if (hasFrenet) {
            trackLength = waypoints.back().s_m +
                (waypoints.back().s_m - waypoints[waypoints.size()-2].s_m);
        }
        // /global_waypoints is usually republished periodically: log and
        // redraw the corridor only when the line actually changes.
        if (waypoints.size() != nPrev || std::fabs(trackLength - lPrev) > 1e-6) {
            ROS_INFO("[RA-Track] Racing line loaded: %lu waypoints, track=%.1fm",
                     waypoints.size(), trackLength);
            publishTrackingZone();
        }
    }

    bool projectOntoRacelineNormal(double x, double y,
                                   double& sOut, double& dOut, int& idxOut) const {
        if (waypoints.empty()) return false;
        const int N = (int)waypoints.size();
        double bestDistSq = std::numeric_limits<double>::infinity();
        int    bestSeg    = 0;
        double bestT      = 0.0;
        for (int i = 0; i < N; i++) {
            const auto& A = waypoints[i];
            const auto& B = waypoints[(i + 1) % N];
            double abx = B.x_m - A.x_m;
            double aby = B.y_m - A.y_m;
            double abLenSq = abx * abx + aby * aby;
            if (abLenSq > 100.0 || abLenSq < 1e-9) continue;
            double apx = x - A.x_m;
            double apy = y - A.y_m;
            double t = (apx * abx + apy * aby) / abLenSq;
            if (t < 0.0) t = 0.0;
            if (t > 1.0) t = 1.0;
            double projX = A.x_m + t * abx;
            double projY = A.y_m + t * aby;
            double dx = x - projX;
            double dy = y - projY;
            double dsq = dx * dx + dy * dy;
            if (dsq < bestDistSq) {
                bestDistSq = dsq;
                bestSeg    = i;
                bestT      = t;
            }
        }
        const auto& A = waypoints[bestSeg];
        const auto& B = waypoints[(bestSeg + 1) % N];
        double abx = B.x_m - A.x_m;
        double aby = B.y_m - A.y_m;
        double abLen = std::sqrt(abx * abx + aby * aby);
        if (abLen < 1e-9) { sOut = A.s_m; dOut = 0.0; idxOut = bestSeg; return true; }
        double tx = abx / abLen;
        double ty = aby / abLen;
        double nx = -ty;
        double ny =  tx;
        double projX = A.x_m + bestT * abx;
        double projY = A.y_m + bestT * aby;
        dOut   = (x - projX) * nx + (y - projY) * ny;
        sOut   = A.s_m + bestT * abLen;
        idxOut = bestSeg;
        return true;
    }

    void publishTrackingZone() {
        if (!hasFrenet || waypoints.empty()) return;

        visualization_msgs::MarkerArray arr;
        const ros::Time stamp = ros::Time::now();

        auto makeStrip = [&](int id, const char* ns,
                             float r, float g, float b, float a, float width) {
            visualization_msgs::Marker m;
            m.header.frame_id = mapFrame;
            m.header.stamp = stamp;
            m.ns = ns;
            m.id = id;
            m.type = visualization_msgs::Marker::LINE_STRIP;
            m.action = visualization_msgs::Marker::ADD;
            m.pose.orientation.w = 1.0;
            m.scale.x = width;
            m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = a;
            m.lifetime = ros::Duration(0);
            return m;
        };

        auto boundL = makeStrip(0, "origin_bound", 1.0, 0.0, 0.0, 0.9, 0.06);
        auto boundR = makeStrip(1, "origin_bound", 1.0, 0.0, 0.0, 0.9, 0.06);
        auto gateL  = makeStrip(2, "assoc_gate",   1.0, 0.85, 0.0, 0.9, 0.05);
        auto gateR  = makeStrip(3, "assoc_gate",   1.0, 0.85, 0.0, 0.9, 0.05);

        const int Nwp = (int)waypoints.size();
        for (int i = 0; i < Nwp; i++) {
            const auto& A = waypoints[i];
            const auto& B = waypoints[(i + 1) % Nwp];
            double abx = B.x_m - A.x_m;
            double aby = B.y_m - A.y_m;
            double abLen = std::sqrt(abx * abx + aby * aby);
            if (abLen > 10.0 || abLen < 1e-9) continue;
            double nx = -aby / abLen;   // segment normal (left of tangent)
            double ny =  abx / abLen;

            auto add = [&](visualization_msgs::Marker& m, double d, int side, double dz) {
                geometry_msgs::Point p;
                p.x = A.x_m + side * nx * d;
                p.y = A.y_m + side * ny * d;
                p.z = A.z_m + dz;
                m.points.push_back(p);
            };
            add(boundL, (double)A.d_left,                     +1, 0.00);
            add(boundR, (double)A.d_right,                    -1, 0.00);
            add(gateL,  (double)A.d_left  * assocLateralGate, +1, 0.04);
            add(gateR,  (double)A.d_right * assocLateralGate, -1, 0.04);
        }
        for (auto* m : {&boundL, &boundR, &gateL, &gateR}) {
            if (!m->points.empty()) m->points.push_back(m->points.front());
            arr.markers.push_back(*m);
        }
        pubTrackingZone.publish(arr);
    }

    void updateEgoFromTf() {
        for (const std::string& frame : {std::string("imu_rot"), baseFrame}) {
            try {
                auto tf = tfBuffer.lookupTransform(mapFrame, frame, ros::Time(0),
                                                   ros::Duration(tfTimeout));
                egoX = tf.transform.translation.x;
                egoY = tf.transform.translation.y;
                egoYaw = 2.0 * std::atan2(tf.transform.rotation.z, tf.transform.rotation.w);
                hasEgo = true;
                return;
            } catch (tf2::TransformException&) {
            }
        }
    }

    // Close-range phantom kill: a track near the ego with no scan support for
    // phantom_kill_empty_sec is dropped.
    void checkPhantom(Track& trk, double t, bool logKill) {
        double pkd = effPhantomKillDist();   // ego-speed-adaptive radius
        if (!hasEgo || pkd <= 0.0) return;
        double egoDist = std::hypot(trk.x - egoX, trk.y - egoY);
        if (egoDist > pkd) { trk.emptyOccSince = -1.0; return; }
        if (isOccupancyAtTrack(trk)) { trk.emptyOccSince = -1.0; return; }
        if (trk.emptyOccSince < 0.0) trk.emptyOccSince = t;
        if (t - trk.emptyOccSince >= phantomKillEmptySec) {
            if (logKill) {
                ROS_WARN_THROTTLE(0.5,
                    "[phantom-kill] track %d: ego_dist=%.2fm <= %.2f, "
                    "occupancy empty for %.2fs >= %.2f, marking dead",
                    trk.id, egoDist, pkd, t - trk.emptyOccSince, phantomKillEmptySec);
            }
            trk.statusCounter = 0;
        }
    }

    void cbPredict(const ros::TimerEvent&) {
        const double t = ros::Time::now().toSec();
        updateEgoFromTf();

        for (auto& trk : tracks) {
            trk.kf.predictTo(t);
            syncCartesian(trk);
            trk.age++;

            checkPhantom(trk, t, true);

            // Corridor exit: the filter's d left the lateral gate.
            if (assocLateralGate > 0.0 && hasFrenet) {
                const int idx = findWaypointByS(trk.kf.s());
                if (idx >= 0 && idx < (int)waypoints.size()) {
                    const double dNow = trk.kf.d();
                    const double dLeftLim  =  (double)waypoints[idx].d_left  * assocLateralGate;
                    const double dRightLim = -(double)waypoints[idx].d_right * assocLateralGate;
                    if (dNow > dLeftLim || dNow < dRightLim) {
                        ROS_WARN_THROTTLE(0.5,
                            "[boundary-kill] track %d: d=%.2fm outside "
                            "corridor [%.2f, %.2f] (assoc_lateral_gate=%.2f), "
                            "marking dead",
                            trk.id, dNow, dRightLim, dLeftLim, assocLateralGate);
                        trk.statusCounter = 0;
                    }
                }
            }
        }

        tracks.erase(
            remove_if(tracks.begin(), tracks.end(),
                [](const Track& k) { return k.isDead(); }),
            tracks.end());

        if ((visibleTimeoutUseDistance || visibleNoMatchTimeoutSec > 0.0)
            && !tracks.empty()) {
            int nBefore = tracks.size();
            tracks.erase(
                remove_if(tracks.begin(), tracks.end(),
                    [this, t](const Track& trk) {
                        return (t - trk.lastMatchTime) > effVisibleTimeout(trk);
                    }),
                tracks.end());
            int nKilled = nBefore - (int)tracks.size();
            if (nKilled > 0) {
                ROS_INFO_THROTTLE(1.0,
                    "[RA-Track] visible-miss kill: erased %d track(s) "
                    "(coasted past speed-adaptive timeout / distance budget)",
                    nKilled);
            }
        }
    }

    void cbMarkers(const visualization_msgs::MarkerArray::ConstPtr& msg) {
        if (!hasFrenet || trackLength <= 0.0) {
            ROS_WARN_THROTTLE(2.0, "[RA-Track] waiting for /global_waypoints, "
                                   "detections ignored");
            return;
        }
        const double tNow = ros::Time::now().toSec();
        const double tFallback = tNow - detectionDelay;

        vector<Detection> rawDetections;
        for (const auto& m : msg->markers) {
            if (m.action != visualization_msgs::Marker::ADD) continue;
            Detection det;
            det.pos = Eigen::Vector2d(m.pose.position.x, m.pose.position.y);
            det.z = m.pose.position.z;
            det.size = Eigen::Vector3d(m.scale.x, m.scale.y, m.scale.z);
            det.stamp = m.header.stamp.isZero() ? tFallback : m.header.stamp.toSec();
            if (det.stamp > tNow + 0.05 || tNow - det.stamp > 1.0) det.stamp = tFallback;  // clock-offset guard
            rawDetections.push_back(det);
        }

        vector<Detection> detections = mergeDetections(rawDetections);

        // Lateral corridor gate + per-detection d (for the lateral jump gate).
        vector<double> detLateralD;
        {
            vector<Detection> kept;
            kept.reserve(detections.size());
            int dropped = 0;
            for (const auto& d : detections) {
                double sN = 0.0, dN = 0.0;
                int    idxN = 0;
                projectOntoRacelineNormal(d.pos(0), d.pos(1), sN, dN, idxN);
                if (assocLateralGate > 0.0) {
                    double dLeftLim  = waypoints[idxN].d_left  * assocLateralGate;
                    double dRightLim = waypoints[idxN].d_right * assocLateralGate;
                    if (dN > dLeftLim || dN < -dRightLim) {
                        dropped++;
                        continue;
                    }
                }
                double sD = 0.0, dD = 0.0;
                int idxD = 0;
                getFrenetBF(d.pos(0), d.pos(1), sD, dD, idxD);
                kept.push_back(d);
                detLateralD.push_back(dD);
            }
            if (dropped > 0) {
                ROS_INFO_THROTTLE(1.0,
                    "[RA-Track] lateral-gate dropped %d detection(s) (|d|>%.2f x wall)",
                    dropped, assocLateralGate);
            }
            detections.swap(kept);
        }

        const int nTrk = tracks.size();
        const int nDet = detections.size();
        vector<int> assignment(nTrk, -1);

        if (nTrk > 0 && nDet > 0) {
            // All markers of one message share the scan stamp.
            const double tDet = detections[0].stamp;
            vector<vector<double>> costMatrix(nTrk, vector<double>(nDet, 1e10));
            for (int ti = 0; ti < nTrk; ti++) {
                const RacelineKF::Vec xs = tracks[ti].kf.stateAt(tDet);
                double px, py, ppsi;
                if (!interpolateAtS(xs(0), xs(1), px, py, ppsi)) continue;
                for (int di = 0; di < nDet; di++) {
                    const double dist = std::hypot(px - detections[di].pos(0),
                                                   py - detections[di].pos(1));
                    if (dist >= gateDistance) continue;  // stays at 1e10
                    if (assocLateralJumpGate > 0.0) {
                        const double dDelta = std::fabs(detLateralD[di] - xs(1));
                        if (dDelta > assocLateralJumpGate) {
                            ROS_INFO_THROTTLE(1.0,
                                "[RA-Track] lateral-jump rejected pair (dd=%.2fm > %.2fm)",
                                dDelta, assocLateralJumpGate);
                            continue;
                        }
                    }
                    costMatrix[ti][di] = dist;
                }
            }
            assignment = Hungarian::solve(costMatrix, nTrk, nDet);
        }

        vector<bool> detUsed(nDet, false);

        for (int ti = 0; ti < nTrk; ti++) {
            Track& T = tracks[ti];
            const int di = assignment[ti];
            if (di < 0 || di >= nDet) {
                if (!hasEgo) T.onMiss();
                else checkPhantom(T, tNow, false);
                T.updateQuality();
                continue;
            }
            detUsed[di] = true;
            const Detection& D = detections[di];
            measurementUpdate(T, D, tNow);

            T.onMatch(2);
            T.lastMatchTime = tNow;
            T.sizeX = D.size(0);
            T.sizeY = D.size(1);
            T.sizeZ = D.size(2);

            bool confirmOk = T.statusCounter >= minConfirmCount;
            // A new track stays tentative until its speed is resolved, so the
            // initial convergence does not show up as jumps downstream.
            if (confirmOk && !T.confirmed && confirmSigmaSdot > 0.0
                && T.kf.sigmaSdot() > confirmSigmaSdot
                && T.kf.n_updates < confirmMaxUpdates) {
                confirmOk = false;
            }
            if (confirmOk) T.confirmed = true;
            T.updateQuality();
        }

        for (int di = 0; di < nDet; di++) {
            if (detUsed[di]) continue;
            const Detection& D = detections[di];

            double maxSzDi = std::max(D.size(0), D.size(1));
            bool reliableDet = (maxSzDi >= vehicleSizeMin && maxSzDi <= vehicleSizeMax);

            if (singleTargetMode) {
                bool activeOpponent = false;
                for (const auto& trk : tracks) {
                    if (trk.confirmed && trk.statusCounter > minConfirmCount
                        && trk.lastMatchTime >= tNow - 1e-6) {
                        activeOpponent = true;
                        break;
                    }
                }
                if (activeOpponent) continue;
                if (reliableDet) {
                    for (auto& trk : tracks) {
                        if (trk.confirmed && trk.lastMatchTime < tNow - 1e-6) {
                            trk.statusCounter = 0;  // drop phantom, re-lock here
                        }
                    }
                } else {
                    bool hasGoodTrack = false;
                    for (const auto& trk : tracks) {
                        if (trk.confirmed && trk.statusCounter > minConfirmCount) {
                            hasGoodTrack = true;
                            break;
                        }
                    }
                    if (hasGoodTrack) continue;
                }
            }

            double initS = 0, initD = 0;
            int initIdx = -1;
            getFrenetBF(D.pos(0), D.pos(1), initS, initD, initIdx);
            if (initIdx < 0 || initIdx >= (int)waypoints.size()) continue;

            tracks.emplace_back(nextId++, D.z, tNow, statusCounterMax);
            Track& T = tracks.back();
            T.kf.prm = kfPrm;
            T.kf.profileGain = [this](double sq) { return profileGainAt(sq); };
            // Speed prior: the racing line's profile speed at the birth point
            // (wide std, kf_init_sigma_sdot — the opponent's pace is unknown).
            T.kf.init(D.stamp, initS, initD, (double)waypoints[initIdx].vx_mps);
            T.kf.predictTo(tNow);
            syncCartesian(T);
        }

        tracks.erase(
            remove_if(tracks.begin(), tracks.end(),
                [](const Track& k) { return k.isDead(); }),
            tracks.end());

        if (singleTargetMode) pruneToSingleTarget();
    }

    // Update the track's filter with a detection at its scan stamp.
    void measurementUpdate(Track& T, const Detection& D, double tNow) {
        const double mx = D.pos(0), my = D.pos(1);
        double sZ, dZ;
        // Branch-safe projection: search only near the predicted s.
        if (!projectNearS(mx, my, T.kf.stateAt(D.stamp)(0), 3.0, sZ, dZ)) {
            int iZ = 0;
            getFrenetBF(mx, my, sZ, dZ, iZ);
        }
        const double nis = T.kf.update(D.stamp, sZ, dZ, trackLength);
        T.avgNIS = T.avgNIS * 0.9 + nis * 0.1;

        double px, py, ppsi;
        interpolateAtS(T.kf.lastPrior(0), T.kf.lastPrior(1), px, py, ppsi);
        Eigen::Matrix2d Rm;
        Rm << std::cos(ppsi), -std::sin(ppsi), std::sin(ppsi), std::cos(ppsi);
        const Eigen::Matrix2d priorP = Rm * T.kf.lastPriorP * Rm.transpose();

        T.kf.predictTo(tNow);
        syncCartesian(T);

        // Debug row (24 floats): [t_stamp, t_recv, id, variant(3), z_x, z_y,
        // prior_x, prior_y, Pxx, Pxy, Pyy, r_sigma_s, nis, x, y, psi, v,
        // psidot, a, 1, 0, 0, t_prior, confirmed]
        const int iw = findWaypointByS(T.kf.s());
        const double kap = (iw >= 0) ? (double)waypoints[iw].kappa_radpm : 0.0;
        std_msgs::Float64MultiArray dbg;
        dbg.data = {D.stamp, tNow, (double)T.id, 3.0, mx, my,
                    px, py, priorP(0, 0), priorP(0, 1), priorP(1, 1),
                    T.kf.prm.r_sigma_s, nis, T.x, T.y, T.psi, T.v,
                    kap * T.kf.sdot(), T.kf.profileAccel(),
                    1.0, 0.0, 0.0, D.stamp, T.confirmed ? 1.0 : 0.0};
        pubDebug.publish(dbg);
    }

    vector<Detection> mergeDetections(const vector<Detection>& raw) {
        if (raw.empty()) return {};

        int n = raw.size();
        vector<int> parent(n);
        iota(parent.begin(), parent.end(), 0);
        function<int(int)> find = [&](int x) {
            return parent[x] == x ? x : parent[x] = find(parent[x]);
        };

        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                double dx = raw[i].pos(0) - raw[j].pos(0);
                double dy = raw[i].pos(1) - raw[j].pos(1);
                if (sqrt(dx*dx + dy*dy) < mergeDistance) {
                    parent[find(i)] = find(j);
                }
            }
        }

        map<int, vector<int>> groups;
        for (int i = 0; i < n; i++) {
            groups[find(i)].push_back(i);
        }

        vector<Detection> merged;
        for (const auto& [root, indices] : groups) {
            double wx = 0, wy = 0, wz = 0;
            double maxSx = 0, maxSy = 0, maxSz = 0;
            int cnt = indices.size();

            for (int idx : indices) {
                wx += raw[idx].pos(0);
                wy += raw[idx].pos(1);
                wz += raw[idx].z;
                maxSx = max(maxSx, raw[idx].size(0));
                maxSy = max(maxSy, raw[idx].size(1));
                maxSz = max(maxSz, raw[idx].size(2));
            }

            Detection det;
            det.pos = Eigen::Vector2d(wx / cnt, wy / cnt);
            det.z = wz / cnt;
            det.size = Eigen::Vector3d(maxSx, maxSy, maxSz);
            det.stamp = raw[indices[0]].stamp;
            merged.push_back(det);
        }
        return merged;
    }

    double effPhantomKillDist() const {
        if (phantomKillDistMax <= phantomKillDistMin) return phantomKillDistance;
        double es = std::sqrt(egoVx * egoVx + egoVy * egoVy);
        double frac = (phantomKillDistRefSpeed > 1e-6)
                      ? std::min(1.0, es / phantomKillDistRefSpeed) : 1.0;
        return phantomKillDistMin + frac * (phantomKillDistMax - phantomKillDistMin);
    }

    double effVisibleTimeout(const Track& trk) const {
        if (!visibleTimeoutUseDistance) return visibleNoMatchTimeoutSec;
        double sp = std::fabs(trk.v);
        if (sp < 1e-3) return std::numeric_limits<double>::infinity();  // static → keep
        double teff = visibleTimeoutDistance / sp;
        if (teff < visibleTimeoutMin) teff = visibleTimeoutMin;
        if (teff > visibleTimeoutMax) teff = visibleTimeoutMax;
        return teff;
    }

    double opponentLikeness(const Track& trk) const {
        double q = trk.quality;                                  // 0..1
        double ptr = trk.Pxy.trace();                            // position cov trace
        double covScore = 1.0 / (1.0 + std::max(0.0, ptr));      // →1 when well-converged
        double sz = std::max(trk.sizeX, trk.sizeY);
        double sizeScore;
        if (sz < vehicleSizeMin)      sizeScore = (vehicleSizeMin > 1e-3) ? sz / vehicleSizeMin : 0.0;
        else if (sz > vehicleSizeMax) sizeScore = vehicleSizeMax / sz;
        else                          sizeScore = 1.0;
        double mv = (vehicleSpeedRef > 1e-3)
                    ? std::min(1.0, trk.v / vehicleSpeedRef) : 0.0;
        return oppWQuality * q + oppWCov * covScore
             + oppWSize * sizeScore + oppWMove * mv;
    }

    double wrapS(double s) const {
        return std::fmod(std::fmod(s, trackLength) + trackLength, trackLength);
    }

    // Project (x, y) onto the racing line, searching only segments whose s is
    // within +-win of sPred (avoids jumping to a nearby branch of the line).
    bool projectNearS(double px, double py, double sPred, double win,
                      double& sOut, double& dOut) const {
        const int N = (int)waypoints.size();
        if (N < 2 || trackLength <= 0.0) return false;
        const int i0 = findWaypointByS(wrapS(sPred));
        if (i0 < 0) return false;
        double ds = trackLength / N;
        const int K = (int)std::ceil(win / std::max(ds, 1e-3));
        double best = 1e18;
        for (int k = -K; k <= K; k++) {
            const int a = ((i0 + k) % N + N) % N, b = (a + 1) % N;
            const double ax = waypoints[a].x_m, ay = waypoints[a].y_m;
            const double bx = waypoints[b].x_m, by = waypoints[b].y_m;
            const double vx = bx - ax, vy = by - ay, l2 = vx * vx + vy * vy;
            if (l2 < 1e-9) continue;
            double u = ((px - ax) * vx + (py - ay) * vy) / l2;
            u = std::max(0.0, std::min(1.0, u));
            const double qx = ax + u * vx, qy = ay + u * vy;
            const double e2 = (px - qx) * (px - qx) + (py - qy) * (py - qy);
            if (e2 < best) {
                best = e2;
                const double l = std::sqrt(l2);
                sOut = (double)waypoints[a].s_m + u * l;
                dOut = ((px - ax) * (-vy) + (py - ay) * vx) / l;
            }
        }
        return best < 1e17;
    }

    // g(s) = v_rl'(s) / v_rl(s) of the racing line's speed profile [1/m].
    double profileGainAt(double sq) const {
        const int N = (int)waypoints.size();
        if (N < 3 || trackLength <= 0.0) return 0.0;
        const int i = findWaypointByS(wrapS(sq));
        if (i < 0 || i >= N) return 0.0;
        const int ip = (i + 1) % N, im = (i - 1 + N) % N;
        const double ds = std::hypot((double)waypoints[ip].x_m - (double)waypoints[im].x_m,
                                     (double)waypoints[ip].y_m - (double)waypoints[im].y_m);
        if (ds < 1e-3) return 0.0;
        const double v = std::max(0.5, (double)waypoints[i].vx_mps);
        return ((double)waypoints[ip].vx_mps - (double)waypoints[im].vx_mps) / ds / v;
    }

    // Filter view (Frenet) -> Cartesian view used for association, viz, publish.
    void syncCartesian(Track& trk) const {
        const auto& F = trk.kf;
        if (trackLength <= 0.0 || waypoints.empty()) return;
        const double sw = wrapS(F.s());
        double cx, cy, cpsi, cz;
        if (!interpolateAtS(sw, F.d(), cx, cy, cpsi, &cz)) return;
        const int i = findWaypointByS(sw);
        const double kap = (i >= 0 && i < (int)waypoints.size()) ? (double)waypoints[i].kappa_radpm : 0.0;
        const double vlon = F.sdot() * (1.0 - kap * F.d());
        trk.x = cx;
        trk.y = cy;
        trk.psi = normalizeAngle(cpsi + std::atan2(F.ddot(), std::max(vlon, 1e-3)));
        trk.v = std::hypot(vlon, F.ddot());
        Eigen::Matrix2d Rm;
        Rm << std::cos(cpsi), -std::sin(cpsi), std::sin(cpsi), std::cos(cpsi);
        trk.Pxy = Rm * F.P.topLeftCorner<2, 2>() * Rm.transpose();
        trk.lastZ = cz + obstacleZOffset;
    }

    void pruneToSingleTarget() {
        int confirmedCount = 0;
        int bestIdx = -1;
        double bestScore = -1;

        for (int i = 0; i < (int)tracks.size(); i++) {
            if (tracks[i].confirmed) {
                confirmedCount++;
                double sc = opponentLikeness(tracks[i]);
                if (sc > bestScore) {
                    bestScore = sc;
                    bestIdx = i;
                }
            }
        }

        if (confirmedCount <= 1) return;

        for (int i = 0; i < (int)tracks.size(); i++) {
            if (tracks[i].confirmed && i != bestIdx) {
                tracks[i].statusCounter = 0;  // mark for deletion
            }
        }
    }

    void publishPrediction(const Track& trk, const ros::Time& stamp,
                           int horizonSteps, double fixedArcStep,
                           ros::Publisher& posePub, ros::Publisher& predPub) {
        if (!hasFrenet || waypoints.empty()) return;

        geometry_msgs::PoseArray predArr;
        predArr.header.stamp = stamp;
        predArr.header.frame_id = mapFrame;

        f110_msgs::PredictionArray predArrMsg;
        predArrMsg.header.stamp = stamp;
        predArrMsg.header.frame_id = mapFrame;
        predArrMsg.id = trk.id;

        const double s = wrapS(trk.kf.s());
        const double d = trk.kf.d();
        const double dDot = trk.kf.ddot();
        const int idx = findWaypointByS(s);
        const double vs = std::max(0.0, trk.kf.sdot());

        double lateralOffset = d;
        if (predictionLateralClamp > 0.0) {
            if (lateralOffset >  predictionLateralClamp) lateralOffset =  predictionLateralClamp;
            if (lateralOffset < -predictionLateralClamp) lateralOffset = -predictionLateralClamp;
        }
        double speedRatio = 1.0;
        if (predictionSpeedProfile && idx >= 0 && idx < (int)waypoints.size()) {
            double rl_v_now = (double)waypoints[idx].vx_mps;
            if (rl_v_now > 1e-3) speedRatio = vs / rl_v_now;
            if (speedRatio < 0.0) speedRatio = 0.0;
            if (speedRatio > 1.5) speedRatio = 1.5;
        }

        double lateralRatio = 0.0;
        bool lateralIsLeftSide = (lateralOffset >= 0.0);
        if (predictionLateralProfile && idx >= 0 && idx < (int)waypoints.size()) {
            const auto& wpc = waypoints[idx];
            double dbound = lateralIsLeftSide ? (double)wpc.d_left : (double)wpc.d_right;
            if (dbound > 1e-3) lateralRatio = lateralOffset / dbound;
            if (lateralRatio >  1.0) lateralRatio =  1.0;
            if (lateralRatio < -1.0) lateralRatio = -1.0;
        }

        bool overtakeActive = false;
        double distFromWall = 0.0;  // perpendicular distance opp → near wall (into the corridor)
        if (predictionOvertakeMode && hasEgo && idx >= 0 && idx < (int)waypoints.size()) {
            double ego_s = 0, ego_d = 0;
            int ego_idx = 0;
            getFrenetBF(egoX, egoY, ego_s, ego_d, ego_idx);
            double gap = std::fmod(s - ego_s + trackLength, trackLength);
            double dlat = std::fabs(ego_d - lateralOffset);
            if (gap > 0.0 && gap < overtakeEngageDistance &&
                dlat > overtakeLateralThreshold) {
                overtakeActive = true;
                const auto& wpc = waypoints[idx];
                if (lateralIsLeftSide) {
                    distFromWall = (double)wpc.d_left - lateralOffset;
                } else {
                    distFromWall = lateralOffset + (double)wpc.d_right;
                }
                if (distFromWall < 0.0) distFromWall = 0.0;
                ROS_INFO_THROTTLE(1.0, "[overtake] gap=%.2fm |dd|=%.2fm -> opp-pred holds %.2fm from %s wall",
                                  gap, dlat, distFromWall,
                                  lateralIsLeftSide ? "left" : "right");
            }
        }

        if (horizonSteps < 1) horizonSteps = 1;
        const bool maneuvering = (maneuverLatVelThresh > 1e-9 &&
                                  std::fabs(dDot) > maneuverLatVelThresh);
        double accelPred = 0.0;
        if (predictionAccelMax > 1e-9) {
            accelPred = std::max(-predictionAccelMax,
                                 std::min(predictionAccelMax, trk.kf.profileAccel()));
        }
        if (maneuvering) {
            ROS_INFO_THROTTLE(0.5,
                "[maneuver] track %d OFF-LINE: d=%.2f d_dot=%.2f m/s -> "
                "lateral-divergence prediction (a=%.2f)",
                trk.id, lateralOffset, dDot, accelPred);
        }
        double predS = s;
        for (int step = 1; step <= horizonSteps; step++) {
            double tStep = step * predictionDt;
            double vEff  = std::max(0.0, vs + accelPred * tStep);
            int predIdx = findWaypointByS(predS);
            if (predIdx < 0) continue;

            const auto& wp = waypoints[predIdx];

            double dPred = lateralOffset;
            if (maneuvering) {
                dPred = lateralOffset + dDot * tStep;
            } else if (overtakeActive) {
                if (lateralIsLeftSide) {
                    dPred = (double)wp.d_left - distFromWall;
                } else {
                    dPred = distFromWall - (double)wp.d_right;
                }
            } else if (predictionLateralProfile) {
                double dboundFut = lateralIsLeftSide ? (double)wp.d_left : (double)wp.d_right;
                dPred = lateralRatio * dboundFut;
            }

            if (predictionWallClampEnable) {
                double dLeftLimit  = +(double)wp.d_left  - predictionWallSafetyMargin;
                double dRightLimit = -(double)wp.d_right + predictionWallSafetyMargin;
                if (dLeftLimit < dRightLimit) {
                    dPred = 0.5 * (dLeftLimit + dRightLimit);
                } else {
                    if (dPred > dLeftLimit)  dPred = dLeftLimit;
                    if (dPred < dRightLimit) dPred = dRightLimit;
                }
            }
            if (predictionLateralClamp > 0.0) {
                if (dPred >  predictionLateralClamp) dPred =  predictionLateralClamp;
                if (dPred < -predictionLateralClamp) dPred = -predictionLateralClamp;
            }

            double predX = wp.x_m + dPred * cos(wp.psi_rad + M_PI / 2.0);
            double predY = wp.y_m + dPred * sin(wp.psi_rad + M_PI / 2.0);

            geometry_msgs::Pose pose;
            pose.position.x = predX;
            pose.position.y = predY;
            pose.position.z = wp.z_m;
            pose.orientation.z = sin(wp.psi_rad / 2.0);
            pose.orientation.w = cos(wp.psi_rad / 2.0);
            predArr.poses.push_back(pose);

            f110_msgs::Prediction pr;
            pr.header.stamp = stamp;
            pr.header.frame_id = mapFrame;
            pr.id = trk.id;
            pr.pred_x = predX;
            pr.pred_y = predY;
            pr.pred_yaw = wp.psi_rad;
            double v_step_pub;
            if (predictionSpeedProfile) {
                int curIdx = findWaypointByS(predS);
                double rl_v = (curIdx >= 0 && curIdx < (int)waypoints.size())
                                ? (double)waypoints[curIdx].vx_mps : vs;
                v_step_pub = std::max(0.0, speedRatio * rl_v);
            } else {
                v_step_pub = vEff;
            }
            pr.pred_vx = v_step_pub;
            pr.pred_vs = v_step_pub;
            pr.pred_s  = predS;
            pr.pred_d  = dPred;
            pr.pred_epsi = 0.0;
            predArrMsg.predictions.push_back(pr);

            if (fixedArcStep > 0.0) {
                predS = std::fmod(s + step * fixedArcStep + trackLength, trackLength);
            } else if (predictionSpeedProfile) {
                int advIdx = findWaypointByS(predS);
                double rl_v_adv = (advIdx >= 0 && advIdx < (int)waypoints.size())
                                    ? (double)waypoints[advIdx].vx_mps : vs;
                double v_step = speedRatio * rl_v_adv;
                if (v_step < 0.0) v_step = 0.0;
                predS = std::fmod(predS + v_step * predictionDt + trackLength, trackLength);
            } else {
                double tEff = tStep;
                if (accelPred < -1e-9) {
                    double tStop = -vs / accelPred;     // time to v = 0
                    if (tEff > tStop) tEff = tStop;
                }
                double sAdv = vs * tEff + 0.5 * accelPred * tEff * tEff;
                if (sAdv < 0.0) sAdv = 0.0;
                predS = std::fmod(s + sAdv + trackLength, trackLength);
            }
        }

        posePub.publish(predArr);
        predPub.publish(predArrMsg);
    }

    int closestWaypointBF(double x, double y) const {
        int best = 0;
        double bestD2 = std::numeric_limits<double>::infinity();
        const int N = (int)waypoints.size();
        for (int i = 0; i < N; i++) {
            double dx = waypoints[i].x_m - x;
            double dy = waypoints[i].y_m - y;
            double d2 = dx*dx + dy*dy;
            if (d2 < bestD2) { bestD2 = d2; best = i; }
        }
        return best;
    }

    // Global (nearest-waypoint) Frenet projection.
    void getFrenetBF(double x, double y, double& s, double& d, int& idx) const {
        if (waypoints.empty()) { s = 0; d = 0; idx = -1; return; }
        idx = closestWaypointBF(x, y);
        const int N = (int)waypoints.size();
        const auto& a = waypoints[idx];
        const auto& b = waypoints[(idx + 1) % N];
        double tx = b.x_m - a.x_m;
        double ty = b.y_m - a.y_m;
        double tnorm = std::sqrt(tx*tx + ty*ty);
        if (tnorm > 1e-9) { tx /= tnorm; ty /= tnorm; }
        double dx = x - a.x_m;
        double dy = y - a.y_m;
        s = a.s_m + (dx * tx + dy * ty);
        if (trackLength > 0.0) {
            s = std::fmod(s + trackLength, trackLength);
            if (s < 0) s += trackLength;
        }
        double nx = -ty, ny = tx;
        d = dx * nx + dy * ny;
    }

    int findWaypointByS(double s) const {
        if (waypoints.empty()) return -1;
        s = fmod(s + trackLength, trackLength);
        int lo = 0, hi = waypoints.size() - 1;
        while (lo < hi) {
            int mid = (lo + hi) / 2;
            if (waypoints[mid].s_m < s) lo = mid + 1;
            else hi = mid;
        }
        return lo;
    }

    bool interpolateAtS(double s, double d,
                        double& x, double& y, double& psi,
                        double* zOut = nullptr) const {
        if (waypoints.empty()) return false;
        if (trackLength <= 0.0) return false;
        s = wrapS(s);
        int lo = 0, hi = (int)waypoints.size() - 1;
        while (lo < hi) {
            int mid = (lo + hi + 1) / 2;
            if (waypoints[mid].s_m <= s) lo = mid;
            else hi = mid - 1;
        }
        const auto& a = waypoints[lo];
        const auto& b = waypoints[(lo + 1) % waypoints.size()];
        double seg = b.s_m - a.s_m;
        if (seg <= 0) seg += trackLength;
        double ds = s - a.s_m;
        if (ds < 0) ds += trackLength;
        double u = (seg > 1e-9) ? std::max(0.0, std::min(1.0, ds / seg)) : 0.0;

        double dpsi = b.psi_rad - a.psi_rad;
        while (dpsi >  M_PI) dpsi -= 2 * M_PI;
        while (dpsi < -M_PI) dpsi += 2 * M_PI;
        psi = normalizeAngle(a.psi_rad + u * dpsi);

        double xc = a.x_m + u * (b.x_m - a.x_m);
        double yc = a.y_m + u * (b.y_m - a.y_m);
        x = xc + d * std::cos(psi + M_PI / 2.0);
        y = yc + d * std::sin(psi + M_PI / 2.0);
        if (zOut) *zOut = a.z_m + u * (b.z_m - a.z_m);
        return true;
    }

    void publishAll() {
        const ros::Time stamp = ros::Time::now();
        // Publish the state at the publish stamp, not at the last predict
        // tick / last update.
        for (auto& trk : tracks) {
            trk.kf.predictTo(stamp.toSec());
            syncCartesian(trk);
        }

        visualization_msgs::MarkerArray markerArr;
        geometry_msgs::PoseArray poseArr;
        poseArr.header.stamp = stamp;
        poseArr.header.frame_id = mapFrame;

        visualization_msgs::Marker clearM;
        clearM.action = visualization_msgs::Marker::DELETEALL;
        markerArr.markers.push_back(clearM);

        const Track* bestTrack = nullptr;
        double bestTrackScore = -1.0;

        for (const auto& trk : tracks) {
            if (!trk.confirmed) continue;
            double sc = opponentLikeness(trk);
            if (!bestTrack || sc > bestTrackScore) {
                bestTrack = &trk;
                bestTrackScore = sc;
            }

            float alpha = (trk.statusCounter > minConfirmCount) ? 0.8f
                        : max(0.2f, 0.4f + 0.1f * trk.statusCounter);
            const double psi = trk.psi;

            visualization_msgs::Marker m;
            m.header.stamp = stamp;
            m.header.frame_id = mapFrame;
            m.ns = "tracked";
            m.id = trk.id;
            m.type = visualization_msgs::Marker::CUBE;
            m.action = visualization_msgs::Marker::ADD;
            m.pose.position.x = trk.x;
            m.pose.position.y = trk.y;
            m.pose.position.z = trk.lastZ;
            m.pose.orientation.z = sin(psi / 2.0);
            m.pose.orientation.w = cos(psi / 2.0);
            m.scale.x = max(0.15, (double)trk.sizeX);
            m.scale.y = max(0.15, (double)trk.sizeY);
            m.scale.z = max(0.15, (double)trk.sizeZ);
            m.color.r = 1.0 - trk.quality;
            m.color.g = trk.quality;
            m.color.b = 0.0;
            m.color.a = alpha;
            m.lifetime = ros::Duration(0.05);
            markerArr.markers.push_back(m);

            visualization_msgs::Marker txt;
            txt.header = m.header;
            txt.ns = "tracked_id";
            txt.id = trk.id;
            txt.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
            txt.action = visualization_msgs::Marker::ADD;
            txt.pose.position.x = trk.x;
            txt.pose.position.y = trk.y;
            txt.pose.position.z = trk.lastZ + 0.4;
            char buf[128];
            snprintf(buf, sizeof(buf), "ID:%d v:%.2f cnt:%d q:%.0f%%",
                     trk.id, trk.v, trk.statusCounter, trk.quality * 100);
            txt.text = buf;
            txt.scale.z = 0.15;
            txt.color.r = 1.0; txt.color.g = 1.0; txt.color.b = 1.0; txt.color.a = 1.0;
            txt.lifetime = ros::Duration(0.05);
            markerArr.markers.push_back(txt);

            visualization_msgs::Marker arrow;
            arrow.header = m.header;
            arrow.ns = "tracked_heading";
            arrow.id = trk.id;
            arrow.type = visualization_msgs::Marker::ARROW;
            arrow.action = visualization_msgs::Marker::ADD;
            arrow.pose.position.x = trk.x;
            arrow.pose.position.y = trk.y;
            arrow.pose.position.z = trk.lastZ;
            arrow.pose.orientation.z = sin(psi / 2.0);
            arrow.pose.orientation.w = cos(psi / 2.0);
            arrow.scale.x = max(0.2, std::min(1.5, fabs(trk.v) * 0.1));
            arrow.scale.y = 0.05;
            arrow.scale.z = 0.05;
            arrow.color.r = 0.0; arrow.color.g = 1.0; arrow.color.b = 1.0; arrow.color.a = 0.9;
            arrow.lifetime = ros::Duration(0.05);
            markerArr.markers.push_back(arrow);

            publishCovEllipse(markerArr, trk, stamp);

            geometry_msgs::Pose pose;
            pose.position.x = trk.x;
            pose.position.y = trk.y;
            pose.position.z = trk.lastZ;
            pose.orientation.z = sin(psi / 2.0);
            pose.orientation.w = cos(psi / 2.0);
            poseArr.poses.push_back(pose);
        }

        double pkdViz = effPhantomKillDist();
        if (hasEgo && pkdViz > 0.0) {
            visualization_msgs::Marker ring;
            ring.header.stamp = stamp;
            ring.header.frame_id = mapFrame;
            ring.ns = "phantom_kill_ring";
            ring.id = 0;
            ring.type = visualization_msgs::Marker::LINE_STRIP;
            ring.action = visualization_msgs::Marker::ADD;
            ring.pose.orientation.w = 1.0;
            ring.scale.x = 0.05;
            ring.color.r = 1.0; ring.color.g = 0.4; ring.color.b = 0.0;
            ring.color.a = 0.9;
            ring.lifetime = ros::Duration(0.2);
            const int N = 48;
            for (int i = 0; i <= N; i++) {
                double a = (2.0 * M_PI * i) / N;
                geometry_msgs::Point p;
                p.x = egoX + pkdViz * std::cos(a);
                p.y = egoY + pkdViz * std::sin(a);
                p.z = 0.05;
                ring.points.push_back(p);
            }
            markerArr.markers.push_back(ring);
        }

        pubTracked.publish(markerArr);
        pubPoses.publish(poseArr);

        if (bestTrack) {
            publishPrediction(*bestTrack, stamp, predictionHorizonSteps, 0.0,
                              pubPrediction, pubOppPredArray);
            double teff      = effVisibleTimeout(*bestTrack);
            double vCoast    = std::fabs(bestTrack->v);
            double coastDist = std::isfinite(teff) ? vCoast * teff : 0.0;
            double arcStep   = (predictionHorizonSteps > 0)
                ? coastDist / predictionHorizonSteps : 0.0;
            publishPrediction(*bestTrack, stamp, predictionHorizonSteps, arcStep,
                              pubPredictionDist, pubOppPredArrayDist);
        }

        geometry_msgs::PoseArray relArr;
        relArr.header.stamp = stamp;
        relArr.header.frame_id = baseFrame;
        try {
            auto tf = tfBuffer.lookupTransform(baseFrame, mapFrame,
                                                ros::Time(0), ros::Duration(tfTimeout));
            for (const auto& pose : poseArr.poses) {
                geometry_msgs::PoseStamped ps_in, ps_out;
                ps_in.header = poseArr.header;
                ps_in.pose = pose;
                tf2::doTransform(ps_in, ps_out, tf);
                relArr.poses.push_back(ps_out.pose);
            }
        } catch (tf2::TransformException& ex) {
            ROS_WARN_THROTTLE(2.0, "TF failed: %s", ex.what());
        }
        pubRelPoses.publish(relArr);

        publishObstacles(stamp);
        publishOpponentPredictionObstacles(stamp);

        int confirmed = 0;
        for (const auto& trk : tracks) if (trk.confirmed) confirmed++;

        if (bestTrack) {
            ROS_INFO_THROTTLE(1.0, "[RA-Track] %d tracks, %d confirmed | "
                "Best: ID=%d v=%.2f psi=%.1fdeg cnt=%d q=%.0f%% NIS=%.1f",
                (int)tracks.size(), confirmed,
                bestTrack->id, bestTrack->v,
                bestTrack->psi * 180 / M_PI,
                bestTrack->statusCounter,
                bestTrack->quality * 100, bestTrack->avgNIS);
        } else {
            ROS_INFO_THROTTLE(1.0, "[RA-Track] %d tracks, %d confirmed",
                (int)tracks.size(), confirmed);
        }
    }

    void publishCovEllipse(visualization_msgs::MarkerArray& arr,
                           const Track& trk, const ros::Time& stamp) {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(trk.Pxy);
        if (es.info() != Eigen::Success) return;

        double ev0 = max(1e-6, es.eigenvalues()(0));
        double ev1 = max(1e-6, es.eigenvalues()(1));
        double scale = covEllipseSigma;

        visualization_msgs::Marker ell;
        ell.header.stamp = stamp;
        ell.header.frame_id = mapFrame;
        ell.ns = "tracked_cov";
        ell.id = trk.id;
        ell.type = visualization_msgs::Marker::CYLINDER;
        ell.action = visualization_msgs::Marker::ADD;
        ell.pose.position.x = trk.x;
        ell.pose.position.y = trk.y;
        ell.pose.position.z = trk.lastZ - 0.05;
        double angle = atan2(es.eigenvectors()(1,1), es.eigenvectors()(0,1));
        ell.pose.orientation.z = sin(angle / 2.0);
        ell.pose.orientation.w = cos(angle / 2.0);
        ell.scale.x = scale * 2.0 * sqrt(ev1);
        ell.scale.y = scale * 2.0 * sqrt(ev0);
        ell.scale.z = 0.01;
        ell.color.r = 1.0; ell.color.g = 1.0; ell.color.b = 0.0;
        ell.color.a = static_cast<float>(covEllipseAlpha);
        ell.lifetime = ros::Duration(0.05);
        arr.markers.push_back(ell);
    }

    void publishObstacles(const ros::Time& stamp) {
        f110_msgs::ObstacleArray obsMsg;
        obsMsg.header.stamp = stamp;
        obsMsg.header.frame_id = mapFrame;

        for (const auto& trk : tracks) {
            if (!trk.confirmed) continue;
            const auto& F = trk.kf;

            f110_msgs::Obstacle obs;
            obs.id = singleTargetMode ? 0 : trk.id;  // single mode: pin the id
            obs.x_m = trk.x;
            obs.y_m = trk.y;
            obs.z_m = trk.lastZ;
            obs.s_center = wrapS(F.s());
            obs.d_center = F.d();

            double halfSize = max(trk.sizeX, trk.sizeY) * 0.5 + 0.05;
            obs.s_start = fmod(obs.s_center - halfSize + trackLength, trackLength);
            obs.s_end   = fmod(obs.s_center + halfSize, trackLength);
            obs.d_left  = obs.d_center + halfSize;
            obs.d_right = obs.d_center - halfSize;
            obs.size = max(trk.sizeX, trk.sizeY);

            obs.vs = F.sdot();
            obs.vd = F.ddot();
            obs.s_var  = F.P(0, 0);
            obs.d_var  = F.P(1, 1);
            obs.vs_var = F.P(2, 2);
            obs.vd_var = F.P(3, 3);
            if (maneuverLatVelThresh > 1e-9 && std::fabs(F.ddot()) > maneuverLatVelThresh) {
                double extra = F.ddot() * F.ddot();  // (m/s)^2 → m^2 over ~1 s
                obs.d_var  += extra;
                obs.vd_var += extra;
            }

            obs.is_static = (fabs(trk.v) < 0.15);
            obs.is_visible = (trk.statusCounter > minConfirmCount);
            obs.is_actually_a_gap = false;
            obs.sector_id = -1;
            obs.in_static_obs_sector = false;

            obsMsg.obstacles.push_back(obs);
        }

        pubObstacles.publish(obsMsg);
    }

    void publishOpponentPredictionObstacles(const ros::Time& stamp) {
        f110_msgs::ObstacleArray obsMsg;
        obsMsg.header.stamp = stamp;
        obsMsg.header.frame_id = mapFrame;

        if (!hasFrenet || waypoints.empty()) {
            pubOppPredObstacles.publish(obsMsg);
            return;
        }

        const double dt_total = oppPredLookaheadSteps * predictionDt;

        for (const auto& trk : tracks) {
            if (!trk.confirmed) continue;
            if (fabs(trk.v) < 0.15) continue;  // static handled by /tracking/obstacles
            const auto& F = trk.kf;

            const double s_now = wrapS(F.s());
            const int idx_now = findWaypointByS(s_now);
            const double vs = std::max(0.0, F.sdot());

            double dPred = F.d();
            if (predictionLateralClamp > 0.0) {
                if (dPred >  predictionLateralClamp) dPred =  predictionLateralClamp;
                if (dPred < -predictionLateralClamp) dPred = -predictionLateralClamp;
            }

            double predS = s_now;
            if (predictionSpeedProfile && idx_now >= 0 && idx_now < (int)waypoints.size()) {
                double rl_v_now = (double)waypoints[idx_now].vx_mps;
                double speedRatio = (rl_v_now > 1e-3) ? (vs / rl_v_now) : 1.0;
                if (speedRatio < 0.0) speedRatio = 0.0;
                if (speedRatio > 1.5) speedRatio = 1.5;
                for (int k = 0; k < oppPredLookaheadSteps; k++) {
                    int curIdx = findWaypointByS(predS);
                    double rl_v = (curIdx >= 0 && curIdx < (int)waypoints.size())
                                    ? (double)waypoints[curIdx].vx_mps : vs;
                    double v_step = speedRatio * rl_v;
                    if (v_step < 0.0) v_step = 0.0;
                    predS = fmod(predS + v_step * predictionDt + trackLength, trackLength);
                }
            } else {
                predS = fmod(s_now + vs * dt_total + trackLength, trackLength);
            }

            int predIdx = findWaypointByS(predS);
            double predX, predY, predZ;
            if (predIdx >= 0 && predIdx < (int)waypoints.size()) {
                const auto& wp = waypoints[predIdx];
                predX = wp.x_m + dPred * cos(wp.psi_rad + M_PI / 2.0);
                predY = wp.y_m + dPred * sin(wp.psi_rad + M_PI / 2.0);
                predZ = wp.z_m;
            } else {
                predX = trk.x + trk.v * cos(trk.psi) * dt_total;
                predY = trk.y + trk.v * sin(trk.psi) * dt_total;
                predZ = trk.lastZ;
            }

            f110_msgs::Obstacle obs;
            obs.id = singleTargetMode ? 0 : trk.id;  // single mode: pin the id
            obs.x_m = predX;
            obs.y_m = predY;
            obs.z_m = predZ;
            obs.s_center = fmod(predS + trackLength, trackLength);
            obs.d_center = dPred;

            double halfSize = max(trk.sizeX, trk.sizeY) * 0.5 + 0.05;
            obs.s_start = fmod(obs.s_center - halfSize + trackLength, trackLength);
            obs.s_end   = fmod(obs.s_center + halfSize, trackLength);
            obs.d_left  = dPred + halfSize;
            obs.d_right = dPred - halfSize;
            obs.size    = max(trk.sizeX, trk.sizeY);

            obs.vs = vs;
            obs.vd = F.ddot();

            const double growth = 1.0 + dt_total;
            obs.s_var  = F.P(0, 0) * growth;
            obs.d_var  = F.P(1, 1) * growth;
            obs.vs_var = F.P(2, 2);
            obs.vd_var = F.P(3, 3);

            obs.is_static = false;
            obs.is_visible = (trk.statusCounter > minConfirmCount);
            obs.is_actually_a_gap = false;
            obs.sector_id = -1;
            obs.in_static_obs_sector = false;

            obsMsg.obstacles.push_back(obs);
        }

        pubOppPredObstacles.publish(obsMsg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "ra_track_node");
    TrackingNode node;
    ros::spin();
    return 0;
}
