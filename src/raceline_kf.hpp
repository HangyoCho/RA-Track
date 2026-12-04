// RacelineKF — single-model Kalman filter in the racing line's Frenet frame.
//
// State x = (s, d, sdot, ddot)
//   s    : arc length along the racing line [m] (kept unwrapped)
//   d    : signed lateral offset from the racing line [m] (+ left)
//
// Motion model (the racing line as a *prior on the dynamics*):
//   longitudinal : s'' = sdot^2 * v_rl'(s) / v_rl(s) + w_s
//                  the opponent keeps a constant ratio to the racing line's
//                  speed profile v_rl(s), so it brakes / accelerates where the
//                  profile does, scaled to its own pace (no ratio to estimate).
//   lateral      : d'' = -omega^2 d - 2 omega d' + w_d
//                  a critically damped spring toward the line; the white
//                  lateral acceleration w_d lets it leave the line (overtake /
//                  defend) and the spring brings it back.
// Measurement: z = (s, d) of the detection projected onto the racing line,
//   R = diag(r_sigma_s^2, r_sigma_d^2) — LiDAR cluster centroids are much
//   noisier along the car than across it.
// Robust update: an innovation beyond the chi-square gate is down-weighted by
//   inflating R by NIS / gate (Huber-type) instead of being trusted outright.
//
// Timing: the posterior lives at the time of the last measurement (t_post);
// predictTo() moves a *view* of it to any later time without touching it, so
// an update at a detection stamp always starts from the posterior.
#ifndef RA_TRACK_RACELINE_KF_HPP_
#define RA_TRACK_RACELINE_KF_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

class RacelineKF {
public:
    static constexpr int NX = 4;
    using Vec = Eigen::Matrix<double, NX, 1>;
    using Mat = Eigen::Matrix<double, NX, NX>;

    struct Params {
        double r_sigma_s       = 0.20;   // [m] along-track detection std
        double r_sigma_d       = 0.05;   // [m] cross-track detection std
        double omega           = 1.2;    // [rad/s] lateral return frequency
        double q_lat           = 0.15;   // [m^2/s^3] lateral accel PSD
        double q_lon           = 0.3;    // [m^2/s^3] longitudinal accel PSD
        double a_max           = 8.0;    // [m/s^2] clamp on the profile accel
        double max_substep     = 0.01;   // [s] integration substep
        double init_sigma_sdot = 3.0;    // [m/s] initial speed std
        double init_sigma_ddot = 0.5;    // [m/s] initial lateral-rate std
        double gate_chi2       = 9.21;   // robust-update gate (0: off)
    } prm;

    std::function<double(double)> profileGain;   // g(s) = v_rl'(s) / v_rl(s)  [1/m]

    // Posterior (at the last measurement time).
    Vec xPost = Vec::Zero();
    Mat PPost = Mat::Identity();
    double t_post = 0.0;
    // View of the posterior propagated to t_view (what the node publishes).
    Vec x = Vec::Zero();
    Mat P = Mat::Identity();
    double t_view = 0.0;

    // Diagnostics of the last update.
    Eigen::Vector2d lastPrior = Eigen::Vector2d::Zero();      // prior (s, d)
    Eigen::Matrix2d lastPriorP = Eigen::Matrix2d::Identity();
    double lastNis = std::numeric_limits<double>::quiet_NaN();
    double lastInflate = 1.0;
    int n_updates = 0;
    bool initialized = false;

    void init(double t, double s, double d, double sdot) {
        xPost << s, d, sdot, 0.0;
        PPost.setZero();
        const Eigen::Matrix2d R = measR();
        PPost(0, 0) = R(0, 0);
        PPost(1, 1) = R(1, 1);
        PPost(2, 2) = prm.init_sigma_sdot * prm.init_sigma_sdot;
        PPost(3, 3) = prm.init_sigma_ddot * prm.init_sigma_ddot;
        t_post = t;
        x = xPost; P = PPost; t_view = t;
        n_updates = 0;
        initialized = true;
    }

    // Move the view to time t (never before the posterior).
    void predictTo(double t) {
        if (!initialized) return;
        if (t < t_post) t = t_post;
        if (t < t_view) { x = xPost; P = PPost; t_view = t_post; }
        propagate(x, P, t - t_view);
        t_view = t;
    }

    // Predicted mean at time t, from the posterior (no side effects).
    Vec stateAt(double t) const {
        Vec v = xPost;
        Mat Pm = PPost;
        propagate(v, Pm, std::max(0.0, t - t_post));
        return v;
    }

    // z = (s, d) of the detection at t_meas; s may be wrapped — it is unwrapped
    // against the prediction using the track length L. Returns the NIS.
    double update(double t_meas, double zs, double zd, double L) {
        if (!initialized) return std::numeric_limits<double>::quiet_NaN();
        if (t_meas < t_post) t_meas = t_post;
        Vec xp = xPost;
        Mat Pp = PPost;
        propagate(xp, Pp, t_meas - t_post);
        if (L > 0.0) zs += L * std::round((xp(0) - zs) / L);

        const Eigen::Vector2d nu(zs - xp(0), zd - xp(1));
        Eigen::Matrix2d R = measR();
        lastPrior = xp.head<2>();
        lastPriorP = Pp.topLeftCorner<2, 2>();
        lastNis = nu.dot((lastPriorP + R).ldlt().solve(nu));
        lastInflate = 1.0;
        if (prm.gate_chi2 > 0.0 && lastNis > prm.gate_chi2) {
            lastInflate = lastNis / prm.gate_chi2;
            R *= lastInflate;
        }

        const Eigen::Matrix2d S = lastPriorP + R;
        const Eigen::Matrix<double, NX, 2> K = Pp.leftCols<2>() * S.inverse();
        Eigen::Matrix<double, 2, NX> H = Eigen::Matrix<double, 2, NX>::Zero();
        H(0, 0) = H(1, 1) = 1.0;
        const Mat IKH = Mat::Identity() - K * H;
        xp += K * nu;
        Pp = IKH * Pp * IKH.transpose() + K * R * K.transpose();   // Joseph form
        Pp = 0.5 * (Pp + Pp.transpose());

        xPost = xp; PPost = Pp; t_post = t_meas;
        x = xPost; P = PPost; t_view = t_meas;
        n_updates++;
        return lastNis;
    }

    double s() const { return x(0); }
    double d() const { return x(1); }
    double sdot() const { return x(2); }
    double ddot() const { return x(3); }
    double sigmaSdot() const { return std::sqrt(std::max(0.0, P(2, 2))); }
    // Longitudinal acceleration the motion model applies at the view state.
    double profileAccel() const { return accel(x); }

private:
    Eigen::Matrix2d measR() const {
        Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
        R(0, 0) = prm.r_sigma_s * prm.r_sigma_s;
        R(1, 1) = prm.r_sigma_d * prm.r_sigma_d;
        return R;
    }

    double accel(const Vec& v) const {
        if (!profileGain) return 0.0;
        const double a = v(2) * v(2) * profileGain(v(0));
        return std::max(-prm.a_max, std::min(prm.a_max, a));
    }

    void propagate(Vec& v, Mat& Pm, double dt) const {
        if (dt <= 0.0) return;
        int nsub = (int)std::ceil(dt / prm.max_substep - 1e-9);
        if (nsub < 1) nsub = 1;
        const double h = dt / nsub, h2 = h * h, h3 = h2 * h;
        const double w = prm.omega;
        Mat F = Mat::Identity();
        F(0, 2) = h;
        F(1, 3) = h;
        F(3, 1) = -w * w * h;
        F(3, 3) = 1.0 - 2.0 * w * h;
        Mat Q = Mat::Zero();   // white-acceleration (CWNA) noise per substep
        Q(0, 0) = prm.q_lon * h3 / 3.0; Q(0, 2) = Q(2, 0) = prm.q_lon * h2 / 2.0; Q(2, 2) = prm.q_lon * h;
        Q(1, 1) = prm.q_lat * h3 / 3.0; Q(1, 3) = Q(3, 1) = prm.q_lat * h2 / 2.0; Q(3, 3) = prm.q_lat * h;
        for (int k = 0; k < nsub; k++) {
            const double u = accel(v);   // profile accel enters as a known input
            Vec nv = F * v;
            nv(0) += 0.5 * u * h2;
            nv(2) += u * h;
            if (nv(2) < 0.0) nv(2) = 0.0;   // racing opponents do not reverse
            v = nv;
            Pm = F * Pm * F.transpose() + Q;
            Pm = 0.5 * (Pm + Pm.transpose());
        }
    }
};

#endif  // RA_TRACK_RACELINE_KF_HPP_
