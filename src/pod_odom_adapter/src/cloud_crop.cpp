// cloud_crop: removes the robot's own body (or the operator) from the Livox CustomMsg before odometry.
// Points inside an axis-aligned box given in `crop_frame` (pod_base) are dropped, as are points closer
// than `min_range` to the sensor. Per-point time, tag and line are kept, so deskewing still works.
#include <cmath>
#include <memory>
#include <optional>

#include <Eigen/Geometry>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using livox_ros_driver2::msg::CustomMsg;

class CloudCrop : public rclcpp::Node {
 public:
  CloudCrop() : Node("cloud_crop"), tf_buf_(get_clock()), tf_listener_(tf_buf_) {
    crop_frame_ = declare_parameter<std::string>("crop_frame", "pod_base");
    auto mn = declare_parameter<std::vector<double>>("crop_min", {0.0, 0.0, 0.0});
    auto mx = declare_parameter<std::vector<double>>("crop_max", {0.0, 0.0, 0.0});
    min_range_ = declare_parameter<double>("min_range", 0.0);
    if (mn.size() != 3 || mx.size() != 3) throw std::runtime_error("crop_min/crop_max need 3 values");
    min_ = Eigen::Vector3f(mn[0], mn[1], mn[2]);
    max_ = Eigen::Vector3f(mx[0], mx[1], mx[2]);
    box_on_ = (max_.array() > min_.array()).all();
    pub_ = create_publisher<CustomMsg>("output", rclcpp::QoS(20));
    sub_ = create_subscription<CustomMsg>("input", rclcpp::SensorDataQoS().keep_last(20),
                                          [this](CustomMsg::ConstSharedPtr m) { cb(m); });
    RCLCPP_INFO(get_logger(), "box %s in %s: min [%.2f %.2f %.2f] max [%.2f %.2f %.2f], min_range %.2f m",
                box_on_ ? "on" : "off", crop_frame_.c_str(), min_.x(), min_.y(), min_.z(), max_.x(), max_.y(),
                max_.z(), min_range_);
  }

 private:
  void cb(const CustomMsg::ConstSharedPtr& in) {
    if (box_on_ && !T_crop_sensor_) {
      try {
        auto tf = tf_buf_.lookupTransform(crop_frame_, in->header.frame_id, tf2::TimePointZero);
        T_crop_sensor_ = tf2::transformToEigen(tf).cast<float>();
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s <- %s: %s (passing scan through)",
                             crop_frame_.c_str(), in->header.frame_id.c_str(), e.what());
        pub_->publish(*in);
        return;
      }
    }
    auto out = std::make_unique<CustomMsg>();
    out->header = in->header;
    out->timebase = in->timebase;
    out->lidar_id = in->lidar_id;
    out->rsvd = in->rsvd;
    out->points.reserve(in->points.size());
    const float r2 = static_cast<float>(min_range_ * min_range_);
    for (const auto& p : in->points) {
      const Eigen::Vector3f ps(p.x, p.y, p.z);
      if (r2 > 0.f && ps.squaredNorm() < r2) continue;
      if (box_on_) {
        const Eigen::Vector3f q = (*T_crop_sensor_) * ps;
        if ((q.array() >= min_.array()).all() && (q.array() <= max_.array()).all()) continue;
      }
      out->points.push_back(p);
    }
    out->point_num = out->points.size();
    removed_ += in->points.size() - out->points.size();
    total_ += in->points.size();
    if (++n_ % 100 == 0) {
      RCLCPP_INFO(get_logger(), "removed %.1f %% of points (last 100 scans)",
                  100.0 * removed_ / std::max<size_t>(total_, 1));
      removed_ = total_ = 0;
    }
    pub_->publish(std::move(out));
  }

  tf2_ros::Buffer tf_buf_;
  tf2_ros::TransformListener tf_listener_;
  std::string crop_frame_;
  Eigen::Vector3f min_, max_;
  double min_range_;
  bool box_on_ = false;
  std::optional<Eigen::Isometry3f> T_crop_sensor_;
  size_t removed_ = 0, total_ = 0, n_ = 0;
  rclcpp::Publisher<CustomMsg>::SharedPtr pub_;
  rclcpp::Subscription<CustomMsg>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudCrop>());
  rclcpp::shutdown();
}
