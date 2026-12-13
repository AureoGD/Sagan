// Simulated Unitree L1 lidar: ray casting in MuJoCo with the L1 scan
// pattern, points in the lidar frame (z = dome axis, x = front of the
// sensor). Approximation of the real pattern, from Unitree's specs:
// 360 x 90 deg field of view, about 21600 points/s from an 11 Hz horizontal
// rotation and a 180 Hz vertical sweep, range 0.05 to 30 m.

#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace swerve_mujoco
{

struct LidarParams
{
  double points_per_second = 21600.0;
  double horizontal_rate = 11.0;     // Hz, rotation about the dome axis
  double vertical_rate = 180.0;      // Hz, sweep from 0 to 90 deg and back
  double max_elevation = M_PI / 2;   // rad above the sensor plane
  double min_range = 0.05;           // m
  double max_range = 30.0;           // m
  double range_noise = 0.01;         // m, standard deviation
  double frame_rate = 10.0;          // clouds published per second
};

struct LidarPoint
{
  float x, y, z;        // m, lidar frame
  float intensity;      // 0..255
  uint16_t ring;        // elevation in whole degrees
  float time;           // s since the start of the cloud
};

class LidarScanner
{
public:
  LidarScanner() = default;
  LidarScanner(const LidarParams & params, unsigned seed)
  : p_(params), rng_(seed), noise_(0.0, params.range_noise) {}

  void reset(double time)
  {
    frame_start_ = time;
    next_point_ = 0;
    clock_start_ = time;
    frame_.clear();
    world_.clear();
  }

  // Cast the rays of the time interval [t, t + dt). site: lidar frame;
  // exclude_body: the lidar housing (the rest of the robot can be hit, as
  // on the real robot).
  void scan(const mjModel * m, const mjData * d, int site, int exclude_body, double t, double dt)
  {
    const mjtNum * origin = d->site_xpos + 3 * site;
    const mjtNum * rot = d->site_xmat + 9 * site;
    const double end = t + dt;
    while (true) {
      const double t_point = clock_start_ + next_point_ / p_.points_per_second;
      if (t_point >= end) {
        break;
      }
      ++next_point_;
      const double phase_h = std::fmod(p_.horizontal_rate * (t_point - clock_start_), 1.0);
      const double phase_v = std::fmod(p_.vertical_rate * (t_point - clock_start_), 1.0);
      const double azimuth = 2.0 * M_PI * phase_h;
      const double elevation = p_.max_elevation * (1.0 - std::abs(2.0 * phase_v - 1.0));
      const mjtNum local[3] = {
        std::cos(elevation) * std::cos(azimuth),
        std::cos(elevation) * std::sin(azimuth),
        std::sin(elevation)};
      mjtNum dir[3];
      mju_mulMatVec3(dir, rot, local);

      int geom = -1;
      mjtNum normal[3];
      const double dist = mj_ray(m, d, origin, dir, nullptr, 1, exclude_body, &geom, normal);
      if (dist < p_.min_range || dist > p_.max_range) {
        continue;  // no return (sky, too close, too far)
      }
      const double measured = std::max(p_.min_range, dist + noise_(rng_));
      const double incidence = std::abs(mju_dot3(normal, dir));
      LidarPoint point;
      point.x = static_cast<float>(local[0] * measured);
      point.y = static_cast<float>(local[1] * measured);
      point.z = static_cast<float>(local[2] * measured);
      point.intensity = static_cast<float>(255.0 * (0.2 + 0.8 * incidence));
      point.ring = static_cast<uint16_t>(std::lround(elevation * 180.0 / M_PI));
      point.time = static_cast<float>(t_point - frame_start_);
      frame_.push_back(point);
      world_.push_back({
          static_cast<float>(origin[0] + dir[0] * dist),
          static_cast<float>(origin[1] + dir[1] * dist),
          static_cast<float>(origin[2] + dir[2] * dist)});
    }
  }

  // A full cloud is ready at time t.
  bool frame_ready(double t) const {return t >= frame_start_ + 1.0 / p_.frame_rate - 1e-9;}

  // Hand out the finished cloud and start the next one at time t.
  std::vector<LidarPoint> take_frame(double t, double & start)
  {
    start = frame_start_;
    std::vector<LidarPoint> out;
    out.swap(frame_);
    last_world_.swap(world_);
    world_.clear();
    frame_start_ = t;
    return out;
  }

  // Hit points of the last cloud, in world coordinates (for the viewer).
  const std::vector<std::array<float, 3>> & last_world_points() const {return last_world_;}

private:
  LidarParams p_;
  std::mt19937 rng_{1};
  std::normal_distribution<double> noise_{0.0, 0.01};
  double clock_start_ = 0.0;
  double frame_start_ = 0.0;
  uint64_t next_point_ = 0;
  std::vector<LidarPoint> frame_;
  std::vector<std::array<float, 3>> world_, last_world_;
};

}  // namespace swerve_mujoco
