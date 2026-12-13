// MuJoCo model and data, stepped in real time by a thread of its own.

#pragma once

#include <mujoco/mujoco.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace swerve_mujoco
{

struct RobotPose
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

class Physics
{
public:
  // Called with the mutex held: before every mj_step, and after a reset.
  using Hook = std::function<void(const mjModel *, mjData *)>;

  Physics(const std::string & model_file, const std::string & ground)
  {
    char error[1000] = "";
    model_ = mj_loadXML(model_file.c_str(), nullptr, error, sizeof(error));
    if (!model_) {
      throw std::runtime_error("Could not load " + model_file + ": " + error);
    }
    data_ = mj_makeData(model_);
    chassis_id_ = mj_name2id(model_, mjOBJ_BODY, "chassis");
    if (chassis_id_ < 0) {
      throw std::runtime_error("The model has no body named 'chassis'");
    }
    set_ground(ground);
    mj_forward(model_, data_);
  }

  ~Physics()
  {
    stop();
    mj_deleteData(data_);
    mj_deleteModel(model_);
  }

  Physics(const Physics &) = delete;
  Physics & operator=(const Physics &) = delete;

  void set_ground(const std::string & ground)
  {
    static const std::map<std::string, std::string> materials = {
      {"grass", "grass_mat"}, {"dirt", "dirt_mat"}, {"checker", "floor_mat"}};
    const auto it = materials.find(ground);
    if (it == materials.end()) {
      throw std::runtime_error("Unknown ground '" + ground + "' (grass, dirt, checker)");
    }
    const int floor = mj_name2id(model_, mjOBJ_GEOM, "floor");
    const int material = mj_name2id(model_, mjOBJ_MATERIAL, it->second.c_str());
    if (floor >= 0 && material >= 0) {
      model_->geom_matid[floor] = material;
    }
  }

  void set_hooks(Hook before_step, Hook after_reset)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    before_step_ = std::move(before_step);
    after_reset_ = std::move(after_reset);
    if (after_reset_) {
      after_reset_(model_, data_);
    }
  }

  // Run the physics thread. on_step is called (without the mutex) after each
  // loop that advanced the simulation, with the simulation time.
  void start(double real_time_factor, std::function<void(double)> on_step)
  {
    running_ = true;
    thread_ = std::thread([this, real_time_factor, on_step] {
        loop(real_time_factor, on_step);
      });
  }

  void stop()
  {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  // Advance as fast as possible (tests, screenshots).
  void advance(double seconds)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double end = data_->time + seconds;
    while (data_->time < end) {
      step_once();
    }
  }

  void toggle_pause() {paused_ = !paused_;}
  void request_reset() {reset_requested_ = true;}
  bool paused() const {return paused_;}

  // Call with the mutex held.
  RobotPose pose_unlocked() const
  {
    const mjtNum * p = data_->xpos + 3 * chassis_id_;
    const mjtNum * q = data_->xquat + 4 * chassis_id_;  // w, x, y, z
    RobotPose pose;
    pose.x = p[0];
    pose.y = p[1];
    pose.yaw = std::atan2(2.0 * (q[0] * q[3] + q[1] * q[2]),
        1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]));
    return pose;
  }

  mjModel * model() {return model_;}
  mjData * data() {return data_;}
  int chassis_id() const {return chassis_id_;}
  std::mutex & mutex() {return mutex_;}
  double real_time_ratio() const {return real_time_ratio_;}

private:
  void step_once()
  {
    if (before_step_) {
      before_step_(model_, data_);
    }
    mj_step(model_, data_);
  }

  void loop(double real_time_factor, const std::function<void(double)> & on_step)
  {
    using Clock = std::chrono::steady_clock;
    Clock::time_point wall_start = Clock::now();
    double sim_start = 0.0;
    bool resync = true;
    double last_published = -1.0;

    // For the real-time ratio shown in the viewer.
    Clock::time_point ratio_wall = Clock::now();
    double ratio_sim = 0.0;

    while (running_) {
      double sim_time;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (reset_requested_) {
          mj_resetData(model_, data_);
          mj_forward(model_, data_);
          if (after_reset_) {
            after_reset_(model_, data_);
          }
          reset_requested_ = false;
          resync = true;
          last_published = -1.0;
        }
        const Clock::time_point now = Clock::now();
        if (paused_) {
          resync = true;
        } else {
          if (resync) {
            wall_start = now;
            sim_start = data_->time;
            ratio_wall = now;
            ratio_sim = data_->time;
            resync = false;
          }
          const double wall = std::chrono::duration<double>(now - wall_start).count();
          const double target = sim_start + real_time_factor * wall;
          // At most 50 steps per loop so the viewer never waits long.
          for (int i = 0; i < 50 && data_->time < target; ++i) {
            step_once();
          }
          // Too far behind (slow computer): drop the backlog.
          if (target - data_->time > 0.1) {
            resync = true;
          }
          const double ratio_dt = std::chrono::duration<double>(now - ratio_wall).count();
          if (ratio_dt > 0.5) {
            real_time_ratio_ = (data_->time - ratio_sim) / ratio_dt;
            ratio_wall = now;
            ratio_sim = data_->time;
          }
        }
        sim_time = data_->time;
      }
      if (sim_time != last_published) {  // only new times, not repeats
        on_step(sim_time);
        last_published = sim_time;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }

  mjModel * model_ = nullptr;
  mjData * data_ = nullptr;
  int chassis_id_ = -1;
  Hook before_step_;
  Hook after_reset_;
  std::mutex mutex_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> paused_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<double> real_time_ratio_{0.0};
};

}  // namespace swerve_mujoco
