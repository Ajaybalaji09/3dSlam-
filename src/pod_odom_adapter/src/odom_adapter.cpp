// odom_adapter: estimator odometry (IMU pose in the estimator's start-up frame) -> robot odometry.
//
// FAST-LIO2 / FAST-LIVO2 (gravity_align_en false) report T_w_imu, where w ("camera_init") is the IMU
// frame at start-up. On the pod that frame is tilted 20 deg, so it is not usable as `odom` directly.
//
// Start-up: as soon as the pod is still (accelerometer and gyro steady over `still_window` s), the
// measured specific force gives "up" in w:  up_w = R_w_imu * mean(acc).  That fixes
//   odom: z up (gravity), x = robot heading at that moment, origin = base_link at that moment.
// Until then nothing is published and /pod/ready is false.
//
// Output:
//   /pod/odometry  nav_msgs/Odometry, frame odom, child base_link, twist in base_link
//   TF odom -> base_link, static TF odom -> <estimator frame> (so the estimator's clouds line up)
//   /pod/ready     std_msgs/Bool (transient local)
//   optional /pod/odometry_fast at IMU rate (orientation from the gyro, position at constant velocity)
#include <cmath>
#include <deque>
#include <memory>
#include <optional>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

using nav_msgs::msg::Odometry;
using sensor_msgs::msg::Imu;
using Eigen::Isometry3d;
using Eigen::Matrix3d;
using Eigen::Vector3d;

static double toSec(const builtin_interfaces::msg::Time& t) { return t.sec + 1e-9 * t.nanosec; }

static Matrix3d expSO3(const Vector3d& w) {
  const double a = w.norm();
  if (a < 1e-12) return Matrix3d::Identity();
  return Eigen::AngleAxisd(a, w / a).toRotationMatrix();
}

class OdomAdapter : public rclcpp::Node {
 public:
  OdomAdapter() : Node("odom_adapter"), tf_buf_(get_clock()), tf_listener_(tf_buf_), tf_br_(this), tf_static_(this) {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "livox_imu");
    est_frame_ = declare_parameter<std::string>("estimator_frame", "camera_init");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    imu_rate_ = declare_parameter<bool>("imu_rate", false);
    still_window_ = declare_parameter<double>("still_window", 0.5);
    still_acc_rel_std_ = declare_parameter<double>("still_acc_rel_std", 0.02);
    still_gyro_max_ = declare_parameter<double>("still_gyro_max", 0.05);
    vel_alpha_ = declare_parameter<double>("velocity_lowpass", 0.5);
    pose_cov_ = declare_parameter<std::vector<double>>("pose_sigma", {0.02, 0.02, 0.02, 0.01, 0.01, 0.01});
    twist_cov_ = declare_parameter<std::vector<double>>("twist_sigma", {0.05, 0.05, 0.05, 0.02, 0.02, 0.02});

    pub_odom_ = create_publisher<Odometry>("/pod/odometry", rclcpp::QoS(50));
    if (imu_rate_) pub_fast_ = create_publisher<Odometry>("/pod/odometry_fast", rclcpp::QoS(200));
    pub_ready_ = create_publisher<std_msgs::msg::Bool>("/pod/ready", rclcpp::QoS(1).transient_local());
    publishReady(false);
    sub_imu_ = create_subscription<Imu>("imu", rclcpp::SensorDataQoS().keep_last(400),
                                        [this](Imu::ConstSharedPtr m) { imuCb(m); });
    sub_odom_ = create_subscription<Odometry>("odom_in", rclcpp::QoS(100),
                                              [this](Odometry::ConstSharedPtr m) { odomCb(m); });
  }

 private:
  struct ImuSample {
    double t;
    Vector3d acc, gyr;
  };

  void publishReady(bool r) {
    std_msgs::msg::Bool b;
    b.data = r;
    pub_ready_->publish(b);
  }

  void imuCb(const Imu::ConstSharedPtr& m) {
    ImuSample s{toSec(m->header.stamp),
                {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z},
                {m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z}};
    imu_.push_back(s);
    while (!imu_.empty() && imu_.front().t < s.t - 2.0) imu_.pop_front();
    if (imu_rate_ && last_ && s.t > last_->t) propagate(s, m->header.stamp);
  }

  // Mean specific force over the window ending at t, if the pod was still.
  std::optional<Vector3d> stillAcc(double t) {
    Vector3d sum = Vector3d::Zero(), sq = Vector3d::Zero();
    double gmax = 0.0;
    int n = 0;
    for (const auto& s : imu_) {
      if (s.t < t - still_window_ || s.t > t) continue;
      sum += s.acc;
      sq += s.acc.cwiseAbs2();
      gmax = std::max(gmax, s.gyr.norm());
      ++n;
    }
    if (n < 20) return std::nullopt;
    const Vector3d mean = sum / n;
    const Vector3d var = (sq / n - mean.cwiseAbs2()).cwiseMax(0.0);
    const double rel = std::sqrt(var.sum()) / mean.norm();
    if (rel > still_acc_rel_std_ || gmax > still_gyro_max_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "waiting for the pod to be still (acc rel std %.4f, max gyro %.3f rad/s)", rel, gmax);
      return std::nullopt;
    }
    return mean;
  }

  void odomCb(const Odometry::ConstSharedPtr& m) {
    const double t = toSec(m->header.stamp);
    const auto& p = m->pose.pose;
    Isometry3d T_w_imu = Isometry3d::Identity();
    T_w_imu.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                           .normalized()
                           .toRotationMatrix();
    T_w_imu.translation() = Vector3d(p.position.x, p.position.y, p.position.z);

    if (!T_base_imu_) {
      try {
        T_base_imu_ = tf2::transformToEigen(tf_buf_.lookupTransform(base_frame_, imu_frame_, tf2::TimePointZero));
        RCLCPP_INFO(get_logger(), "T_%s_%s: t [%.4f %.4f %.4f]", base_frame_.c_str(), imu_frame_.c_str(),
                    T_base_imu_->translation().x(), T_base_imu_->translation().y(), T_base_imu_->translation().z());
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s <- %s: %s", base_frame_.c_str(),
                             imu_frame_.c_str(), e.what());
        return;
      }
    }
    const Isometry3d T_w_base = T_w_imu * T_base_imu_->inverse();

    if (!T_odom_w_) {
      auto acc = stillAcc(t);
      if (!acc) return;
      const Vector3d up_w = (T_w_imu.linear() * (*acc)).normalized();
      const Matrix3d R_level = Eigen::Quaterniond::FromTwoVectors(up_w, Vector3d::UnitZ()).toRotationMatrix();
      const Matrix3d R1 = R_level * T_w_base.linear();
      const double yaw = std::atan2(R1(1, 0), R1(0, 0));
      Isometry3d T = Isometry3d::Identity();
      T.linear() = Eigen::AngleAxisd(-yaw, Vector3d::UnitZ()).toRotationMatrix() * R_level;
      T.translation() = -(T.linear() * T_w_base.translation());
      T_odom_w_ = T;
      const Matrix3d R_ob = T.linear() * T_w_base.linear();
      RCLCPP_INFO(get_logger(),
                  "odom initialised: %s tilted %.2f deg from gravity; base_link roll %.2f pitch %.2f deg at start",
                  est_frame_.c_str(), std::acos(std::clamp(up_w.z(), -1.0, 1.0)) * 180 / M_PI,
                  std::atan2(R_ob(2, 1), R_ob(2, 2)) * 180 / M_PI, -std::asin(std::clamp(R_ob(2, 0), -1.0, 1.0)) * 180 / M_PI);
      geometry_msgs::msg::TransformStamped ts = tf2::eigenToTransform(T);
      ts.header.stamp = m->header.stamp;
      ts.header.frame_id = odom_frame_;
      ts.child_frame_id = est_frame_;
      tf_static_.sendTransform(ts);
      publishReady(true);
    }

    const Isometry3d T_ob = (*T_odom_w_) * T_w_base;
    Vector3d v_odom = Vector3d::Zero();
    if (last_) {
      const double dt = t - last_->t;
      if (dt <= 1e-4) return;  // duplicate
      const Vector3d v = (T_ob.translation() - last_->T.translation()) / dt;
      v_odom = vel_alpha_ * v + (1.0 - vel_alpha_) * last_->v;
    }
    Vector3d gyr = imu_.empty() ? Vector3d::Zero() : imu_.back().gyr;
    const Vector3d w_base = T_base_imu_->linear() * gyr;
    last_ = State{t, T_ob, v_odom, w_base};
    prop_ = *last_;
    publish(*pub_odom_, m->header.stamp, T_ob, v_odom, w_base, publish_tf_ && !imu_rate_);
  }

  void propagate(const ImuSample& s, const builtin_interfaces::msg::Time& stamp) {
    const double dt = s.t - prop_.t;
    if (dt <= 0.0 || dt > 0.2) return;
    const Vector3d w_base = T_base_imu_->linear() * s.gyr;
    prop_.T.linear() = prop_.T.linear() * expSO3(w_base * dt);
    prop_.T.translation() += last_->v * dt;
    prop_.t = s.t;
    publish(*pub_fast_, stamp, prop_.T, last_->v, w_base, publish_tf_);
  }

  void publish(rclcpp::Publisher<Odometry>& pub, const builtin_interfaces::msg::Time& stamp, const Isometry3d& T,
               const Vector3d& v_odom, const Vector3d& w_base, bool tf) {
    Odometry o;
    o.header.stamp = stamp;
    o.header.frame_id = odom_frame_;
    o.child_frame_id = base_frame_;
    const Eigen::Quaterniond q(T.linear());
    o.pose.pose.position.x = T.translation().x();
    o.pose.pose.position.y = T.translation().y();
    o.pose.pose.position.z = T.translation().z();
    o.pose.pose.orientation.w = q.w();
    o.pose.pose.orientation.x = q.x();
    o.pose.pose.orientation.y = q.y();
    o.pose.pose.orientation.z = q.z();
    const Vector3d v_base = T.linear().transpose() * v_odom;
    o.twist.twist.linear.x = v_base.x();
    o.twist.twist.linear.y = v_base.y();
    o.twist.twist.linear.z = v_base.z();
    o.twist.twist.angular.x = w_base.x();
    o.twist.twist.angular.y = w_base.y();
    o.twist.twist.angular.z = w_base.z();
    for (int i = 0; i < 6; ++i) {
      o.pose.covariance[i * 7] = pose_cov_[i] * pose_cov_[i];
      o.twist.covariance[i * 7] = twist_cov_[i] * twist_cov_[i];
    }
    pub.publish(o);
    if (tf) {
      geometry_msgs::msg::TransformStamped ts = tf2::eigenToTransform(T);
      ts.header.stamp = stamp;
      ts.header.frame_id = odom_frame_;
      ts.child_frame_id = base_frame_;
      tf_br_.sendTransform(ts);
    }
  }

  struct State {
    double t;
    Isometry3d T;
    Vector3d v, w;
  };

  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_br_;
  tf2_ros::StaticTransformBroadcaster tf_static_;
  std::string odom_frame_, base_frame_, imu_frame_, est_frame_;
  bool publish_tf_, imu_rate_;
  double still_window_, still_acc_rel_std_, still_gyro_max_, vel_alpha_;
  std::vector<double> pose_cov_, twist_cov_;
  std::deque<ImuSample> imu_;
  std::optional<Isometry3d> T_base_imu_, T_odom_w_;
  std::optional<State> last_;
  State prop_{};
  rclcpp::Publisher<Odometry>::SharedPtr pub_odom_, pub_fast_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_ready_;
  rclcpp::Subscription<Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_odom_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomAdapter>());
  rclcpp::shutdown();
}
