#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace pod_backend {

using Points = std::vector<Eigen::Vector3f>;

inline Points voxelDown(const Points& in, double leaf) {
  struct Acc {
    Eigen::Vector3f s = Eigen::Vector3f::Zero();
    int n = 0;
  };
  std::unordered_map<uint64_t, Acc> grid;
  grid.reserve(in.size());
  const float inv = static_cast<float>(1.0 / leaf);
  for (const auto& p : in) {
    const int64_t x = static_cast<int64_t>(std::floor(p.x() * inv)) + (1 << 20);
    const int64_t y = static_cast<int64_t>(std::floor(p.y() * inv)) + (1 << 20);
    const int64_t z = static_cast<int64_t>(std::floor(p.z() * inv)) + (1 << 20);
    auto& a = grid[(static_cast<uint64_t>(x) << 42) | (static_cast<uint64_t>(y) << 21) | static_cast<uint64_t>(z)];
    a.s += p;
    ++a.n;
  }
  Points out;
  out.reserve(grid.size());
  for (const auto& kv : grid) out.push_back(kv.second.s / kv.second.n);
  return out;
}

inline Points transformed(const Points& in, const Eigen::Isometry3d& T) {
  const Eigen::Isometry3f Tf = T.cast<float>();
  Points out;
  out.reserve(in.size());
  for (const auto& p : in) out.push_back(Tf * p);
  return out;
}

// Binary PCD, fields x y z (float32).
inline bool writePcd(const std::string& path, const Points& pts) {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  f << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
       "COUNT 1 1 1\nWIDTH "
    << pts.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << pts.size() << "\nDATA binary\n";
  for (const auto& p : pts) f.write(reinterpret_cast<const char*>(p.data()), 12);
  return static_cast<bool>(f);
}

// Reads binary PCDs with float x y z (other float/uint fields are skipped).
inline bool readPcd(const std::string& path, Points& pts) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::string line, data;
  std::vector<std::string> fields;
  std::vector<int> sizes;
  size_t n = 0;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "FIELDS") {
      for (std::string s; ss >> s;) fields.push_back(s);
    } else if (key == "SIZE") {
      for (int s; ss >> s;) sizes.push_back(s);
    } else if (key == "POINTS") {
      ss >> n;
    } else if (key == "DATA") {
      ss >> data;
      break;
    }
  }
  if (data != "binary" || fields.size() != sizes.size()) return false;
  int stride = 0, ox = -1, oy = -1, oz = -1;
  for (size_t i = 0; i < fields.size(); ++i) {
    if (fields[i] == "x") ox = stride;
    if (fields[i] == "y") oy = stride;
    if (fields[i] == "z") oz = stride;
    stride += sizes[i];
  }
  if (ox < 0 || oy < 0 || oz < 0) return false;
  std::vector<char> buf(n * stride);
  f.read(buf.data(), buf.size());
  if (!f) return false;
  pts.resize(n);
  for (size_t i = 0; i < n; ++i) {
    std::memcpy(&pts[i].x(), &buf[i * stride + ox], 4);
    std::memcpy(&pts[i].y(), &buf[i * stride + oy], 4);
    std::memcpy(&pts[i].z(), &buf[i * stride + oz], 4);
  }
  return true;
}

}  // namespace pod_backend
