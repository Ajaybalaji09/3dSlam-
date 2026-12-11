// Checks the Scan Context yaw convention: a scene seen from a frame rotated by +yaw must give
// p_a = Rz(yawOfShift(s)) * p_b.
#include <Eigen/Geometry>
#include <cstdio>
#include <random>
#include "pod_backend/scan_context.hpp"
using namespace pod_backend;
int main() {
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> u(-20, 20), h(-1.5, 2.5);
  std::vector<Eigen::Vector3f> a;
  for (int i = 0; i < 20000; ++i) a.emplace_back(u(rng), u(rng), h(rng));
  for (int i = 0; i < 4000; ++i) a.emplace_back(8 + 0.5f * u(rng) / 20, 3, 2 * h(rng));  // a tall object
  ScanContext sc;
  int fails = 0;
  for (double yaw_deg : {0.0, 30.0, 90.0, -60.0, 174.0}) {
    // frame b is frame a rotated by yaw: p_b = Rz(yaw)^T p_a
    const Eigen::Matrix3f R = Eigen::AngleAxisf(yaw_deg * M_PI / 180, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    std::vector<Eigen::Vector3f> b;
    for (auto& p : a) b.push_back(R.transpose() * p);
    auto [d, s] = sc.distance(sc.make(a), sc.make(b));
    double est = sc.yawOfShift(s) * 180 / M_PI;
    double err = std::remainder(est - yaw_deg, 360.0);
    bool ok = std::abs(err) <= 360.0 / sc.sectors && d < 0.05;
    fails += !ok;
    std::printf("yaw %7.1f -> est %7.1f dist %.3f %s\n", yaw_deg, est, d, ok ? "OK" : "FAIL");
  }
  return fails;
}
