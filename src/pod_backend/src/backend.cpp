// pod_backend: keyframe pose graph with loop closure (mapping) and map-based localization.
//
// Inputs: /pod/odometry (odom -> base_link, from pod_odom_adapter) and the estimator's deskewed scan
// (/cloud_registered, in the estimator frame; odom -> estimator frame comes from TF).
//
// mapping:      keyframes every kf_dist m / kf_angle deg -> Scan Context + radius candidates ->
//               small_gicp check against a candidate submap -> GTSAM iSAM2 (odometry between factors,
//               gravity attitude factors, Cauchy-robust loop factors) -> TF map -> odom.
//               The estimator's local map is never modified, so odom stays smooth for control.
// localization: load a saved map, relocalize globally (Scan Context + GICP, or /initialpose),
//               then track map -> odom with scan-to-map GICP every track_period s.
//
// Map folder: keyframes/NNNNNN.pcd (base_link frame), poses.tum (T_map_base per keyframe),
//             odom_poses.tum, loops.csv, map.pcd, info.yaml.
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <optional>
#include <thread>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

#include "pod_backend/cloud_utils.hpp"
#include "pod_backend/scan_context.hpp"

namespace fs = std::filesystem;
using Eigen::Isometry3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::PointCloud2;
using namespace pod_backend;

namespace {
double toSec(const builtin_interfaces::msg::Time& t) { return t.sec + 1e-9 * t.nanosec; }
builtin_interfaces::msg::Time toStamp(double t) {
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(std::floor(t));
  s.nanosec = static_cast<uint32_t>((t - s.sec) * 1e9);
  return s;
}
gtsam::Pose3 toGtsam(const Isometry3d& T) { return gtsam::Pose3(gtsam::Rot3(T.linear()), gtsam::Point3(T.translation())); }
Isometry3d fromGtsam(const gtsam::Pose3& P) {
  Isometry3d T = Isometry3d::Identity();
  T.linear() = P.rotation().matrix();
  T.translation() = P.translation();
  return T;
}
double yawOf(const Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }
// Rotation from base_link to its gravity-levelled frame (same origin and heading, z up).
Matrix3d levelling(const Matrix3d& R_odom_base) {
  return Eigen::AngleAxisd(-yawOf(R_odom_base), Vector3d::UnitZ()).toRotationMatrix() * R_odom_base;
}
double angleOf(const Matrix3d& R) { return Eigen::AngleAxisd(R).angle(); }
gtsam::Key X(int i) { return gtsam::Symbol('x', i); }
}  // namespace

struct Keyframe {
  int id = 0;
  double stamp = 0.0;
  Isometry3d T_odom = Isometry3d::Identity();  // odometry pose (odom -> base_link)
  double path = 0.0;                            // odometry path length at this keyframe
  Points pts;                                   // base_link frame, map_voxel
  Eigen::MatrixXf sc;
  Eigen::VectorXf rk;
};

struct Check {
  bool ok = false;
  Isometry3d T = Isometry3d::Identity();  // T_target_source
  double overlap = 0.0, rmse = 0.0;
};

class Backend : public rclcpp::Node {
 public:
  Backend() : Node("pod_backend"), tf_buf_(get_clock()), tf_listener_(tf_buf_), tf_br_(this) {
    mode_ = declare_parameter<std::string>("mode", "mapping");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    kf_dist_ = declare_parameter<double>("kf_dist", 1.0);
    kf_angle_ = declare_parameter<double>("kf_angle_deg", 10.0) * M_PI / 180;
    map_voxel_ = declare_parameter<double>("map_voxel", 0.1);
    reg_voxel_ = declare_parameter<double>("reg_voxel", 0.25);
    max_range_ = declare_parameter<double>("max_range", 60.0);
    sc_.rings = declare_parameter<int>("sc_rings", 20);
    sc_.sectors = declare_parameter<int>("sc_sectors", 60);
    sc_.max_range = declare_parameter<double>("sc_max_range", 40.0);
    sc_thresh_ = declare_parameter<double>("sc_thresh", 0.3);
    sc_candidates_ = declare_parameter<int>("sc_candidates", 10);
    loop_radius_ = declare_parameter<double>("loop_radius", 5.0);
    loop_exclude_s_ = declare_parameter<double>("loop_exclude_recent_s", 20.0);
    loop_min_gap_ = declare_parameter<int>("loop_min_gap_kf", 5);
    submap_kf_ = declare_parameter<int>("submap_kf", 5);
    inlier_dist_ = declare_parameter<double>("inlier_dist", 0.3);
    min_overlap_ = declare_parameter<double>("min_overlap", 0.6);
    max_rmse_ = declare_parameter<double>("max_rmse", 0.12);
    max_corr_abs_ = declare_parameter<double>("max_correction", 2.0);
    max_corr_rel_ = declare_parameter<double>("max_correction_per_m", 0.05);
    sig_odom_rot_ = declare_parameter<double>("odom_sigma_rot", 0.005);
    sig_odom_t_ = declare_parameter<double>("odom_sigma_trans", 0.02);
    sig_loop_rot_ = declare_parameter<double>("loop_sigma_rot", 0.02);
    sig_loop_t_ = declare_parameter<double>("loop_sigma_trans", 0.05);
    sig_grav_ = declare_parameter<double>("gravity_sigma", 0.02);
    threads_ = declare_parameter<int>("num_threads", 2);
    save_dir_ = declare_parameter<std::string>("save_dir", "");
    save_on_exit_ = declare_parameter<bool>("save_on_exit", true);
    map_dir_ = declare_parameter<std::string>("map_dir", "");
    track_period_ = declare_parameter<double>("track_period", 1.0);
    target_radius_ = declare_parameter<double>("target_radius", 30.0);
    lost_after_ = declare_parameter<int>("lost_after", 5);
    map_pub_period_ = declare_parameter<double>("map_publish_period", 10.0);

    pub_path_ = create_publisher<nav_msgs::msg::Path>("~/path", rclcpp::QoS(1).transient_local());
    pub_loops_ = create_publisher<visualization_msgs::msg::Marker>("~/loops", rclcpp::QoS(1).transient_local());
    pub_map_ = create_publisher<PointCloud2>("~/map", rclcpp::QoS(1).transient_local());
    pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));

    sub_odom_ = create_subscription<Odometry>("odometry", rclcpp::QoS(100),
                                              [this](Odometry::ConstSharedPtr m) { odomCb(m); });
    sub_cloud_ = create_subscription<PointCloud2>("cloud", rclcpp::QoS(20),
                                                  [this](PointCloud2::ConstSharedPtr m) { cloudCb(m); });
    srv_save_ = create_service<std_srvs::srv::Trigger>(
        "~/save_map", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr res) {
          std::string dir;
          res->success = saveMap(dir);
          res->message = dir;
        });
    timer_tf_ = create_wall_timer(std::chrono::milliseconds(50), [this] { publishTf(); });
    timer_diag_ = create_wall_timer(std::chrono::seconds(1), [this] { publishDiag(); });
    timer_map_ = create_wall_timer(std::chrono::duration<double>(map_pub_period_), [this] { publishMap(); });

    if (mode_ == "localization") {
      if (!loadMap(map_dir_)) throw std::runtime_error("cannot load map from '" + map_dir_ + "'");
      sub_init_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/initialpose", 1, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
            Isometry3d T_map_base;
            tf2::fromMsg(m->pose.pose, T_map_base);
            std::lock_guard<std::mutex> lk(mtx_);
            init_guess_ = T_map_base;
            RCLCPP_INFO(get_logger(), "initial pose received");
          });
    } else if (mode_ != "mapping") {
      throw std::runtime_error("mode must be mapping or localization");
    }
    worker_ = std::thread([this] { work(); });
    RCLCPP_INFO(get_logger(), "mode %s, keyframe every %.1f m / %.0f deg", mode_.c_str(), kf_dist_,
                kf_angle_ * 180 / M_PI);
  }

  ~Backend() override {
    stop_ = true;
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    if (mode_ == "mapping" && save_on_exit_) {
      std::string dir;
      saveMap(dir);
    }
    if (mode_ == "localization") {
      const Eigen::Vector3d t = T_map_odom_.translation();
      RCLCPP_INFO(get_logger(),
                  "localization summary: %d tracking updates accepted, %d rejected, mean overlap %.2f; "
                  "final map->odom t [%.3f %.3f %.3f] yaw %.2f deg",
                  n_track_ok_, n_track_bad_, n_track_ok_ ? sum_overlap_ / n_track_ok_ : 0.0, t.x(), t.y(), t.z(),
                  yawOf(T_map_odom_.linear()) * 180 / M_PI);
    }
  }

 private:
  // ---------------------------------------------------------------- input
  void odomCb(const Odometry::ConstSharedPtr& m) {
    Isometry3d T;
    tf2::fromMsg(m->pose.pose, T);
    odoms_.emplace_back(toSec(m->header.stamp), T);
    while (odoms_.size() > 200) odoms_.pop_front();
    last_stamp_ = m->header.stamp;
    have_stamp_ = true;
    match();
  }
  void cloudCb(const PointCloud2::ConstSharedPtr& m) {
    clouds_.push_back(m);
    while (clouds_.size() > 20) clouds_.pop_front();
    match();
  }
  // Pairs each scan with the odometry of the same stamp (both carry the scan end time).
  void match() {
    while (!clouds_.empty()) {
      const double tc = toSec(clouds_.front()->header.stamp);
      std::optional<Isometry3d> T;
      for (const auto& o : odoms_)
        if (std::abs(o.first - tc) < 1e-3) T = o.second;
      if (!T) {
        if (!odoms_.empty() && odoms_.back().first > tc + 0.5) clouds_.pop_front();  // never comes
        return;
      }
      auto c = clouds_.front();
      clouds_.pop_front();
      onScan(tc, *T, *c);
    }
  }

  void onScan(double t, const Isometry3d& T_odom_base, const PointCloud2& msg) {
    if (!T_odom_cloud_ || cloud_frame_ != msg.header.frame_id) {
      try {
        T_odom_cloud_ = tf2::transformToEigen(tf_buf_.lookupTransform(odom_frame_, msg.header.frame_id, tf2::TimePointZero));
        cloud_frame_ = msg.header.frame_id;
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s <- %s", odom_frame_.c_str(),
                             msg.header.frame_id.c_str());
        return;
      }
    }
    const bool new_kf = !last_kf_T_ || (last_kf_T_->translation() - T_odom_base.translation()).norm() > kf_dist_ ||
                        angleOf(last_kf_T_->linear().transpose() * T_odom_base.linear()) > kf_angle_;
    const bool track = mode_ == "localization" && t - last_track_t_ >= track_period_;
    if (last_odom_) path_ += (T_odom_base.translation() - last_odom_->translation()).norm();
    last_odom_ = T_odom_base;
    if (!new_kf && !track) return;

    const Isometry3d T_base_cloud = T_odom_base.inverse() * (*T_odom_cloud_);
    Points pts;
    pts.reserve(msg.width * msg.height);
    const float r2 = static_cast<float>(max_range_ * max_range_);
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
    const Eigen::Isometry3f Tf = T_base_cloud.cast<float>();
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      const Eigen::Vector3f p = Tf * Eigen::Vector3f(*ix, *iy, *iz);
      if (std::isfinite(p.x()) && p.squaredNorm() < r2) pts.push_back(p);
    }
    auto kf = std::make_shared<Keyframe>();
    kf->stamp = t;
    kf->T_odom = T_odom_base;
    kf->path = path_;
    kf->pts = voxelDown(pts, map_voxel_);
    if (mode_ == "mapping") {
      last_kf_T_ = T_odom_base;
      addKeyframe(kf);
    } else {
      last_track_t_ = t;
      if (new_kf) last_kf_T_ = T_odom_base;
      std::lock_guard<std::mutex> lk(mtx_);
      job_ = kf;
      cv_.notify_all();
    }
  }

  // ---------------------------------------------------------------- mapping
  void addKeyframe(const std::shared_ptr<Keyframe>& kf) {
    const Matrix3d L = levelling(kf->T_odom.linear());
    kf->sc = sc_.make(transformed(kf->pts, Isometry3d(L)));
    kf->rk = ScanContext::ringKey(kf->sc);

    gtsam::NonlinearFactorGraph g;
    gtsam::Values v;
    std::lock_guard<std::mutex> lk(mtx_);
    kf->id = static_cast<int>(kfs_.size());
    const Vector3d up_body = kf->T_odom.linear().transpose() * Vector3d::UnitZ();
    if (kf->id == 0) {
      g.add(gtsam::PriorFactor<gtsam::Pose3>(X(0), toGtsam(kf->T_odom),
                                             gtsam::noiseModel::Isotropic::Sigma(6, 1e-4)));
      v.insert(X(0), toGtsam(kf->T_odom));
    } else {
      const auto& prev = *kfs_.back();
      const Isometry3d d = prev.T_odom.inverse() * kf->T_odom;
      g.add(gtsam::BetweenFactor<gtsam::Pose3>(
          X(prev.id), X(kf->id), toGtsam(d),
          gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << sig_odom_rot_, sig_odom_rot_, sig_odom_rot_,
                                               sig_odom_t_, sig_odom_t_, sig_odom_t_)
                                                  .finished())));
      g.add(gtsam::Pose3AttitudeFactor(X(kf->id), gtsam::Unit3(0, 0, 1),
                                       gtsam::noiseModel::Isotropic::Sigma(2, sig_grav_), gtsam::Unit3(up_body)));
      v.insert(X(kf->id), toGtsam(fromGtsam(est_.at<gtsam::Pose3>(X(prev.id))) * d));
    }
    isam_.update(g, v);
    est_ = isam_.calculateEstimate();
    kfs_.push_back(kf);
    T_map_odom_ = fromGtsam(est_.at<gtsam::Pose3>(X(kf->id))) * kf->T_odom.inverse();
    queue_.push_back(kf->id);
    cv_.notify_all();
    publishPath();
  }

  // Points of keyframes [c - n, c + n] in keyframe c's frame (graph estimate), or of the map keyframes.
  Points submap(int c, int n) const {
    Points out;
    const Isometry3d Tc_inv = pose(c).inverse();
    for (int j = std::max(0, c - n); j <= std::min<int>(kfs_.size() - 1, c + n); ++j) {
      auto p = transformed(kfs_[j]->pts, Tc_inv * pose(j));
      out.insert(out.end(), p.begin(), p.end());
    }
    return out;
  }
  Isometry3d pose(int i) const {
    if (mode_ == "localization") return map_poses_[i];
    return fromGtsam(est_.at<gtsam::Pose3>(X(i)));
  }

  // GICP of source (base frame points) against target, trying each initial guess; best overlap wins.
  Check verify(const Points& target, const Points& source, const std::vector<Isometry3d>& guesses) const {
    auto [tgt, tree] = small_gicp::preprocess_points(target, reg_voxel_, 10, threads_);
    auto [src, stree] = small_gicp::preprocess_points(source, reg_voxel_, 10, threads_);
    (void)stree;
    Check best;
    if (tgt->size() < 100 || src->size() < 100) return best;
    for (const auto& g : guesses) {
      small_gicp::RegistrationSetting s;
      s.type = small_gicp::RegistrationSetting::GICP;
      s.num_threads = threads_;
      s.max_correspondence_distance = 2.0;
      auto r = small_gicp::align(*tgt, *src, *tree, g, s);
      s.max_correspondence_distance = 0.5;
      r = small_gicp::align(*tgt, *src, *tree, r.T_target_source, s);
      if (!r.converged) continue;
      size_t in = 0;
      double se = 0.0;
      for (size_t i = 0; i < src->size(); ++i) {
        size_t k;
        double d2;
        if (tree->nearest_neighbor_search(r.T_target_source * src->point(i), &k, &d2) &&
            d2 < inlier_dist_ * inlier_dist_) {
          ++in;
          se += d2;
        }
      }
      Check c;
      c.T = r.T_target_source;
      c.overlap = static_cast<double>(in) / src->size();
      c.rmse = in ? std::sqrt(se / in) : 1e9;
      c.ok = c.overlap >= min_overlap_ && c.rmse <= max_rmse_;
      if (c.overlap > best.overlap) best = c;
    }
    return best;
  }

  void detectLoop(int cur) {
    std::shared_ptr<Keyframe> k;
    std::vector<std::pair<double, int>> cands;  // (score, id)
    Points target_src;
    Isometry3d X_cur;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      k = kfs_[cur];
      if (cur - last_loop_kf_ < loop_min_gap_) return;
      X_cur = pose(cur);
      // Scan Context: ring-key preselection, then full distance with yaw search.
      std::vector<std::pair<float, int>> rk;
      for (int j = 0; j < cur; ++j)
        if (k->stamp - kfs_[j]->stamp >= loop_exclude_s_) rk.emplace_back((kfs_[j]->rk - k->rk).norm(), j);
      if (rk.empty()) return;
      const size_t n = std::min<size_t>(sc_candidates_, rk.size());
      std::partial_sort(rk.begin(), rk.begin() + n, rk.end());
      for (size_t i = 0; i < n; ++i) {
        auto [d, s] = sc_.distance(kfs_[rk[i].second]->sc, k->sc);
        if (d < sc_thresh_) cands.emplace_back(d, rk[i].second * 1000 + s);  // pack the shift
      }
      std::sort(cands.begin(), cands.end());
      if (cands.size() > 2) cands.resize(2);
      // Radius search in the current graph estimate: nearest old keyframe.
      double best = loop_radius_;
      int near = -1;
      for (int j = 0; j < cur; ++j) {
        if (k->stamp - kfs_[j]->stamp < loop_exclude_s_) continue;
        const double d = (pose(j).translation() - X_cur.translation()).norm();
        if (d < best) best = d, near = j;
      }
      if (near >= 0) cands.emplace_back(-1.0, near * 1000 + 1000 - 1);  // shift sentinel: no SC yaw
    }
    for (const auto& [score, packed] : cands) {
      const int c = packed / 1000, s = packed % 1000;
      Points target;
      Isometry3d X_c;
      Matrix3d Lc, Lk;
      double path_gap;
      {
        std::lock_guard<std::mutex> lk(mtx_);
        target = submap(c, submap_kf_);
        X_c = pose(c);
        Lc = levelling(kfs_[c]->T_odom.linear());
        Lk = levelling(k->T_odom.linear());
        path_gap = k->path - kfs_[c]->path;
      }
      const Isometry3d T_graph = X_c.inverse() * X_cur;
      std::vector<Isometry3d> guesses{T_graph};
      if (s != 999) {
        Isometry3d T = Isometry3d::Identity();
        T.linear() = Lc.transpose() * Eigen::AngleAxisd(sc_.yawOfShift(s), Vector3d::UnitZ()).toRotationMatrix() * Lk;
        guesses.push_back(T);
      }
      const Check r = verify(target, k->pts, guesses);
      const Isometry3d corr = T_graph.inverse() * r.T;
      const double max_corr = std::max(max_corr_abs_, max_corr_rel_ * path_gap);
      const bool plausible = corr.translation().norm() < max_corr;
      RCLCPP_INFO(get_logger(), "loop %d -> %d (%s %.2f): overlap %.2f rmse %.3f correction %.2f m %.1f deg -> %s",
                  cur, c, score < 0 ? "radius" : "sc", score, r.overlap, r.rmse, corr.translation().norm(),
                  angleOf(corr.linear()) * 180 / M_PI, r.ok && plausible ? "ACCEPT" : "reject");
      if (!r.ok || !plausible) continue;
      std::lock_guard<std::mutex> lk(mtx_);
      gtsam::NonlinearFactorGraph g;
      auto base = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << sig_loop_rot_, sig_loop_rot_, sig_loop_rot_,
                                                       sig_loop_t_, sig_loop_t_, sig_loop_t_)
                                                          .finished());
      g.add(gtsam::BetweenFactor<gtsam::Pose3>(
          X(c), X(cur), toGtsam(r.T),
          gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(1.0), base)));
      isam_.update(g);
      for (int i = 0; i < 3; ++i) isam_.update();
      est_ = isam_.calculateEstimate();
      T_map_odom_ = pose(kfs_.back()->id) * kfs_.back()->T_odom.inverse();
      loops_.push_back({c, cur, r.overlap, r.rmse});
      last_loop_kf_ = cur;
      publishPath();
      return;
    }
  }

  // ---------------------------------------------------------------- localization
  bool loadMap(const std::string& dir) {
    std::ifstream f(fs::path(dir) / "poses.tum");
    if (!f) return false;
    double t, x, y, z, qx, qy, qz, qw;
    int i = 0;
    while (f >> t >> x >> y >> z >> qx >> qy >> qz >> qw) {
      auto kf = std::make_shared<Keyframe>();
      kf->id = i;
      kf->stamp = t;
      Isometry3d T = Isometry3d::Identity();
      T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
      T.translation() = Vector3d(x, y, z);
      char name[32];
      std::snprintf(name, sizeof(name), "%06d.pcd", i);
      if (!readPcd((fs::path(dir) / "keyframes" / name).string(), kf->pts)) return false;
      kf->T_odom = T;  // levelling uses the map pose (map is gravity-aligned too)
      kf->sc = sc_.make(transformed(kf->pts, Isometry3d(levelling(T.linear()))));
      kf->rk = ScanContext::ringKey(kf->sc);
      kfs_.push_back(kf);
      map_poses_.push_back(T);
      ++i;
    }
    RCLCPP_INFO(get_logger(), "loaded %d keyframes from %s", i, dir.c_str());
    return i > 0;
  }

  // Map points around `centre` (map frame), cached while the robot stays near.
  const Points& localTarget(const Vector3d& centre) {
    if (!target_centre_ || (*target_centre_ - centre).norm() > target_radius_ / 3) {
      target_.clear();
      for (size_t j = 0; j < kfs_.size(); ++j) {
        if ((map_poses_[j].translation() - centre).norm() > target_radius_) continue;
        auto p = transformed(kfs_[j]->pts, map_poses_[j]);
        target_.insert(target_.end(), p.begin(), p.end());
      }
      target_ = voxelDown(target_, reg_voxel_ / 2);
      target_centre_ = centre;
    }
    return target_;
  }

  void localize(const std::shared_ptr<Keyframe>& k) {
    std::optional<Isometry3d> guess;
    bool global = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (init_guess_) {
        guess = *init_guess_ * k->T_odom.inverse();  // as T_map_odom
        init_guess_.reset();
        global = true;
      } else if (localized_) {
        guess = T_map_odom_;
      }
    }
    if (guess) {
      const Isometry3d T0 = *guess * k->T_odom;  // T_map_base guess
      const Points& tgt = localTarget(T0.translation());
      const Check r = verify(tgt, k->pts, {T0});
      std::lock_guard<std::mutex> lk(mtx_);
      if (r.ok) {
        ++n_track_ok_;
        sum_overlap_ += r.overlap;
        T_map_odom_ = r.T * k->T_odom.inverse();
        if (!localized_) RCLCPP_INFO(get_logger(), "localized (overlap %.2f, rmse %.3f)", r.overlap, r.rmse);
        localized_ = true;
        fails_ = 0;
        last_overlap_ = r.overlap;
      } else if (++n_track_bad_, ++fails_ >= lost_after_ || global) {
        if (localized_) RCLCPP_WARN(get_logger(), "tracking lost (overlap %.2f): global relocalization", r.overlap);
        localized_ = false;
      }
      if (localized_ || global) return;
    }
    // Global relocalization: Scan Context against every map keyframe.
    const Matrix3d Lk = levelling(k->T_odom.linear());
    k->sc = sc_.make(transformed(k->pts, Isometry3d(Lk)));
    k->rk = ScanContext::ringKey(k->sc);
    std::vector<std::pair<float, int>> rk;
    for (size_t j = 0; j < kfs_.size(); ++j) rk.emplace_back((kfs_[j]->rk - k->rk).norm(), j);
    const size_t n = std::min<size_t>(sc_candidates_, rk.size());
    std::partial_sort(rk.begin(), rk.begin() + n, rk.end());
    std::vector<std::tuple<double, int, int>> cands;
    for (size_t i = 0; i < n; ++i) {
      auto [d, s] = sc_.distance(kfs_[rk[i].second]->sc, k->sc);
      cands.emplace_back(d, rk[i].second, s);
    }
    std::sort(cands.begin(), cands.end());
    for (size_t i = 0; i < std::min<size_t>(3, cands.size()); ++i) {
      auto [d, c, s] = cands[i];
      if (d > sc_thresh_) break;
      Isometry3d T = Isometry3d::Identity();  // T_c_k
      T.linear() = levelling(map_poses_[c].linear()).transpose() *
                   Eigen::AngleAxisd(sc_.yawOfShift(s), Vector3d::UnitZ()).toRotationMatrix() * Lk;
      const Check r = verify(submap(c, submap_kf_), k->pts, {T});
      RCLCPP_INFO(get_logger(), "relocalization vs keyframe %d (sc %.2f): overlap %.2f rmse %.3f", c, d, r.overlap,
                  r.rmse);
      if (!r.ok) continue;
      std::lock_guard<std::mutex> lk(mtx_);
      T_map_odom_ = map_poses_[c] * r.T * k->T_odom.inverse();
      localized_ = true;
      fails_ = 0;
      last_overlap_ = r.overlap;
      RCLCPP_INFO(get_logger(), "relocalized at keyframe %d", c);
      return;
    }
  }

  // ---------------------------------------------------------------- worker
  void work() {
    while (!stop_) {
      std::unique_lock<std::mutex> lk(mtx_);
      cv_.wait_for(lk, std::chrono::milliseconds(200), [this] { return stop_ || !queue_.empty() || job_; });
      if (stop_) break;
      if (mode_ == "mapping") {
        if (queue_.empty()) continue;
        if (queue_.size() > 10) queue_.erase(queue_.begin(), queue_.end() - 10);  // keep up: newest first
        const int id = queue_.front();
        queue_.pop_front();
        const auto kf = kfs_[id];  // keyframe contents are immutable after insertion
        lk.unlock();
        degeneracy_ = degeneracy(kf->pts);
        detectLoop(id);
      } else {
        auto job = job_;
        job_.reset();
        lk.unlock();
        if (job) {
          degeneracy_ = degeneracy(job->pts);
          localize(job);
        }
      }
    }
  }

  // Smallest / largest eigenvalue of sum(n n^T) over surface normals: near 0 in a featureless
  // corridor (translation along it is unobservable by point-to-plane matching).
  double degeneracy(const Points& pts) const {
    auto [c, tree] = small_gicp::preprocess_points(pts, reg_voxel_, 10, threads_);
    (void)tree;
    Matrix3d H = Matrix3d::Zero();
    for (size_t i = 0; i < c->size(); ++i) {
      const Vector3d n = c->normal(i).head<3>();
      H += n * n.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Matrix3d> es(H);
    return es.eigenvalues()(2) > 0 ? es.eigenvalues()(0) / es.eigenvalues()(2) : 0.0;
  }

  // ---------------------------------------------------------------- output
  void publishTf() {
    if (!have_stamp_) return;
    Isometry3d T;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (mode_ == "localization" && !localized_) return;
      T = T_map_odom_;
    }
    auto ts = tf2::eigenToTransform(T);
    ts.header.stamp = last_stamp_;
    ts.header.frame_id = map_frame_;
    ts.child_frame_id = odom_frame_;
    tf_br_.sendTransform(ts);
  }

  void publishPath() {  // caller holds mtx_
    nav_msgs::msg::Path p;
    p.header.frame_id = map_frame_;
    if (!kfs_.empty()) p.header.stamp = toStamp(kfs_.back()->stamp);
    for (const auto& k : kfs_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = p.header;
      ps.header.stamp = toStamp(k->stamp);
      ps.pose = tf2::toMsg(pose(k->id));
      p.poses.push_back(ps);
    }
    pub_path_->publish(p);
    visualization_msgs::msg::Marker m;
    m.header = p.header;
    m.ns = "loops";
    m.type = visualization_msgs::msg::Marker::LINE_LIST;
    m.scale.x = 0.05;
    m.color.r = 1.0;
    m.color.a = 1.0;
    m.pose.orientation.w = 1.0;
    for (const auto& l : loops_) {
      for (int i : {l.a, l.b}) {
        geometry_msgs::msg::Point q;
        const Vector3d t = pose(i).translation();
        q.x = t.x(), q.y = t.y(), q.z = t.z();
        m.points.push_back(q);
      }
    }
    pub_loops_->publish(m);
  }

  Points globalMap(double voxel) {
    Points all;
    std::lock_guard<std::mutex> lk(mtx_);
    for (const auto& k : kfs_) {
      auto p = transformed(k->pts, pose(k->id));
      all.insert(all.end(), p.begin(), p.end());
    }
    return voxelDown(all, voxel);
  }

  void publishMap() {
    if (pub_map_->get_subscription_count() == 0 || (mode_ == "localization" && map_published_)) return;
    const Points pts = globalMap(std::max(0.2, map_voxel_));
    PointCloud2 msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = last_stamp_;
    sensor_msgs::PointCloud2Modifier mod(msg);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");
    for (const auto& p : pts) *ix = p.x(), *iy = p.y(), *iz = p.z(), ++ix, ++iy, ++iz;
    pub_map_->publish(msg);
    map_published_ = true;
  }

  void publishDiag() {
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "pod_backend";
    s.hardware_id = "pod";
    auto kv = [&](const std::string& k, const std::string& v) {
      diagnostic_msgs::msg::KeyValue x;
      x.key = k, x.value = v;
      s.values.push_back(x);
    };
    std::lock_guard<std::mutex> lk(mtx_);
    kv("mode", mode_);
    kv("keyframes", std::to_string(kfs_.size()));
    kv("degeneracy", std::to_string(degeneracy_.load()));
    s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    if (mode_ == "mapping") {
      kv("loops", std::to_string(loops_.size()));
      s.message = std::to_string(kfs_.size()) + " keyframes, " + std::to_string(loops_.size()) + " loops";
    } else {
      kv("localized", localized_ ? "true" : "false");
      kv("overlap", std::to_string(last_overlap_));
      s.level = localized_ ? diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN;
      s.message = localized_ ? "localized" : "not localized";
    }
    if (degeneracy_ < 0.02 && !kfs_.empty()) {
      s.level = std::max<uint8_t>(s.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
      s.message += ", LiDAR geometry degenerate";
    }
    a.status.push_back(s);
    pub_diag_->publish(a);
  }

  bool saveMap(std::string& dir) {
    if (mode_ != "mapping" || kfs_.empty()) return false;
    dir = save_dir_;
    if (dir.empty()) {
      const std::time_t now = std::time(nullptr);
      char b[32];
      std::strftime(b, sizeof(b), "%Y%m%d_%H%M%S", std::localtime(&now));
      const char* home = std::getenv("HOME");
      dir = std::string(home ? home : ".") + "/pod_maps/" + b;
    }
    fs::create_directories(fs::path(dir) / "keyframes");
    const Points map = globalMap(map_voxel_);
    std::lock_guard<std::mutex> lk(mtx_);
    std::ofstream poses(fs::path(dir) / "poses.tum"), odom(fs::path(dir) / "odom_poses.tum"),
        loops(fs::path(dir) / "loops.csv"), info(fs::path(dir) / "info.yaml");
    auto tum = [](std::ofstream& f, double t, const Isometry3d& T) {
      const Eigen::Quaterniond q(T.linear());
      f << std::fixed << std::setprecision(9) << t << std::setprecision(6) << ' ' << T.translation().x() << ' '
        << T.translation().y() << ' ' << T.translation().z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' '
        << q.w() << '\n';
    };
    for (const auto& k : kfs_) {
      tum(poses, k->stamp, pose(k->id));
      tum(odom, k->stamp, k->T_odom);
      char name[32];
      std::snprintf(name, sizeof(name), "%06d.pcd", k->id);
      writePcd((fs::path(dir) / "keyframes" / name).string(), k->pts);
    }
    loops << "from,to,overlap,rmse\n";
    for (const auto& l : loops_) loops << l.a << ',' << l.b << ',' << l.overlap << ',' << l.rmse << '\n';
    writePcd((fs::path(dir) / "map.pcd").string(), map);
    info << "keyframes: " << kfs_.size() << "\nloops: " << loops_.size() << "\npath_length_m: " << path_
         << "\nmap_voxel: " << map_voxel_ << "\nframe: " << map_frame_
         << "\nkeyframe_cloud_frame: " << base_frame_ << "\n";
    RCLCPP_INFO(get_logger(), "saved %zu keyframes, %zu loops, %zu map points to %s", kfs_.size(), loops_.size(),
                map.size(), dir.c_str());
    return true;
  }

  // ---------------------------------------------------------------- state
  struct Loop {
    int a, b;
    double overlap, rmse;
  };
  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_br_;
  std::string mode_, map_frame_, odom_frame_, base_frame_, save_dir_, map_dir_, cloud_frame_;
  double kf_dist_, kf_angle_, map_voxel_, reg_voxel_, max_range_, sc_thresh_, loop_radius_, loop_exclude_s_;
  double inlier_dist_, min_overlap_, max_rmse_, max_corr_abs_, max_corr_rel_;
  double sig_odom_rot_, sig_odom_t_, sig_loop_rot_, sig_loop_t_, sig_grav_, track_period_, target_radius_,
      map_pub_period_;
  int sc_candidates_, loop_min_gap_, submap_kf_, threads_, lost_after_;
  bool save_on_exit_;
  ScanContext sc_;

  std::deque<std::pair<double, Isometry3d>> odoms_;
  std::deque<PointCloud2::ConstSharedPtr> clouds_;
  std::optional<Isometry3d> T_odom_cloud_, last_kf_T_, last_odom_;
  double path_ = 0.0, last_track_t_ = -1e9;
  builtin_interfaces::msg::Time last_stamp_;
  bool have_stamp_ = false;

  std::mutex mtx_;  // guards everything below
  std::condition_variable cv_;
  std::vector<std::shared_ptr<Keyframe>> kfs_;
  std::vector<Isometry3d> map_poses_;  // localization: fixed keyframe poses
  gtsam::ISAM2 isam_{[] {
    gtsam::ISAM2Params p;
    p.relinearizeThreshold = 0.01;
    p.relinearizeSkip = 1;
    return p;
  }()};
  gtsam::Values est_;
  Isometry3d T_map_odom_ = Isometry3d::Identity();
  std::deque<int> queue_;
  std::shared_ptr<Keyframe> job_;
  std::vector<Loop> loops_;
  int last_loop_kf_ = -1000;
  std::optional<Isometry3d> init_guess_;
  bool localized_ = false;
  int fails_ = 0, n_track_ok_ = 0, n_track_bad_ = 0;
  double sum_overlap_ = 0.0;
  double last_overlap_ = 0.0;
  Points target_;
  std::optional<Vector3d> target_centre_;
  bool map_published_ = false;
  std::atomic<double> degeneracy_{1.0};
  std::atomic<bool> stop_{false};
  std::thread worker_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_loops_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_map_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_init_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_save_;
  rclcpp::TimerBase::SharedPtr timer_tf_, timer_diag_, timer_map_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Backend>();
  rclcpp::spin(node);
  node.reset();  // saves the map (save_on_exit) before shutdown
  rclcpp::shutdown();
}
