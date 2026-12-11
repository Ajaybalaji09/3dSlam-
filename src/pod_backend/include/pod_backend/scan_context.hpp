// Scan Context (Kim & Kim, IROS 2018; polar context of Scan Context++, T-RO 2021) for loop candidates.
// Input points must be in a gravity-levelled frame centred on the sensor (yaw free): the pod's LiDAR is
// tilted 20 deg, so keyframes are levelled with their roll/pitch before building the descriptor.
#pragma once
#include <Eigen/Core>
#include <cmath>
#include <utility>
#include <vector>

namespace pod_backend {

struct ScanContext {
  int rings = 20;
  int sectors = 60;
  double max_range = 40.0;
  double z_offset = 2.0;      // heights below -z_offset are ignored; empty bins are 0
  double search_ratio = 0.1;  // fine yaw search around the sector-key alignment

  Eigen::MatrixXf make(const std::vector<Eigen::Vector3f>& pts) const {
    Eigen::MatrixXf d = Eigen::MatrixXf::Zero(rings, sectors);
    for (const auto& p : pts) {
      const double r = std::hypot(p.x(), p.y());
      if (r < 0.1 || r >= max_range) continue;
      const double a = std::atan2(p.y(), p.x()) + M_PI;  // [0, 2pi]
      const int ri = std::min(rings - 1, static_cast<int>(r / max_range * rings));
      const int si = std::min(sectors - 1, static_cast<int>(a / (2 * M_PI) * sectors));
      const float h = p.z() + z_offset;
      if (h > d(ri, si)) d(ri, si) = h;
    }
    return d;
  }
  static Eigen::VectorXf ringKey(const Eigen::MatrixXf& d) { return d.rowwise().mean(); }
  static Eigen::VectorXf sectorKey(const Eigen::MatrixXf& d) { return d.colwise().mean().transpose(); }

  // column j of the result = column (j - s) of d
  static Eigen::MatrixXf shift(const Eigen::MatrixXf& d, int s) {
    const int n = d.cols();
    Eigen::MatrixXf o(d.rows(), n);
    for (int j = 0; j < n; ++j) o.col(j) = d.col(((j - s) % n + n) % n);
    return o;
  }
  static double directDist(const Eigen::MatrixXf& a, const Eigen::MatrixXf& b) {
    double sum = 0.0;
    int n = 0;
    for (int j = 0; j < a.cols(); ++j) {
      const double na = a.col(j).norm(), nb = b.col(j).norm();
      if (na < 1e-6 || nb < 1e-6) continue;
      sum += 1.0 - a.col(j).dot(b.col(j)) / (na * nb);
      ++n;
    }
    return n ? sum / n : 1.0;
  }
  // Distance in [0, 1] and the shift s with a ~ shift(b, s). Then, in the levelled frames,
  // p_a = Rz(s * 2pi / sectors) * p_b, i.e. yaw of frame b in frame a = s * 2pi / sectors.
  std::pair<double, int> distance(const Eigen::MatrixXf& a, const Eigen::MatrixXf& b) const {
    const Eigen::VectorXf ka = sectorKey(a), kb = sectorKey(b);
    int s0 = 0;
    double best = 1e30;
    for (int s = 0; s < sectors; ++s) {
      double e = 0.0;
      for (int j = 0; j < sectors; ++j) {
        const double diff = ka(j) - kb(((j - s) % sectors + sectors) % sectors);
        e += diff * diff;
      }
      if (e < best) best = e, s0 = s;
    }
    const int r = std::max(1, static_cast<int>(std::round(search_ratio * sectors)));
    std::pair<double, int> out{1e30, 0};
    for (int s = s0 - r; s <= s0 + r; ++s) {
      const double dd = directDist(a, shift(b, s));
      if (dd < out.first) out = {dd, ((s % sectors) + sectors) % sectors};
    }
    return out;
  }
  double yawOfShift(int s) const { return s * 2.0 * M_PI / sectors; }
};

}  // namespace pod_backend
