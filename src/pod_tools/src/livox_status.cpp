// livox_status: print the Livox LiDAR's own status push (JSON), including
// time_sync_type (key 0x800C) and time_offset (0x800B), to check PTP/GPS sync.
// Stop the ROS driver first (it holds the same UDP ports).
//   livox_status <MID360s_config.json> [seconds=8]
#include <livox_lidar_api.h>
#include <livox_lidar_def.h>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <thread>

#include <cstring>
#include <vector>
static int g_count = 0;
struct ImuRec { uint8_t time_type; uint64_t stamp; uint64_t host; };
static std::vector<ImuRec> g_imu;
static void OnImu(const uint32_t, const uint8_t, LivoxLidarEthernetPacket* p, void*) {
  if (g_imu.size() >= 2000) return;
  uint64_t st; std::memcpy(&st, p->timestamp, 8);
  uint64_t host = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  g_imu.push_back({p->time_type, st, host});
}
static void OnInfo(const uint32_t handle, const uint8_t dev_type, const char* info, void*) {
  if (g_count++ < 3)
    std::printf("handle=%u dev_type=%u info=%s\n\n", handle, dev_type, info ? info : "(null)");
  std::fflush(stdout);
}

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "usage: %s <config.json> [seconds]\n", argv[0]); return 1; }
  int secs = argc > 2 ? std::atoi(argv[2]) : 8;
  DisableLivoxSdkConsoleLogger();
  if (!LivoxLidarSdkInit(argv[1])) { std::fprintf(stderr, "SDK init failed\n"); return 2; }
  SetLivoxLidarInfoCallback(OnInfo, nullptr);
  SetLivoxLidarImuDataCallback(OnImu, nullptr);
  LivoxLidarSdkStart();
  std::this_thread::sleep_for(std::chrono::seconds(secs));
  LivoxLidarSdkUninit();
  // IMU packets: time_type 0 = no sync (driver then uses host time), 1 = PTP/gPTP, 2 = GPS
  if (g_imu.size() > 10) {
    int tt[4] = {0, 0, 0, 0};
    double dsum = 0, dsq = 0, lsum = 0, lsq = 0; size_t n = 0;
    for (size_t i = 1; i < g_imu.size(); ++i) {
      tt[g_imu[i].time_type & 3]++;
      double d = (double)(g_imu[i].stamp - g_imu[i - 1].stamp) * 1e-6;  // ms
      double l = ((double)g_imu[i].host - (double)g_imu[i].stamp) * 1e-6;  // host - sensor, ms
      dsum += d; dsq += d * d; lsum += l; lsq += l * l; ++n;
    }
    double dm = dsum / n, lm = lsum / n;
    std::printf("IMU packets: %zu  time_type counts: nosync=%d ptp=%d gps=%d\n", g_imu.size(), tt[0], tt[1], tt[2]);
    std::printf("sensor stamp dt: mean %.4f ms std %.4f ms\n", dm, std::sqrt(dsq / n - dm * dm));
    std::printf("host receive - sensor stamp: mean %.3f ms std %.3f ms\n", lm, std::sqrt(lsq / n - lm * lm));
    std::printf("first dts (ms):");
    for (size_t i = 1; i < 13; ++i) std::printf(" %.3f", (double)(g_imu[i].stamp - g_imu[i - 1].stamp) * 1e-6);
    std::printf("\n");
  }
  if (g_count == 0) { std::fprintf(stderr, "no status push received\n"); return 3; }
  return 0;
}
