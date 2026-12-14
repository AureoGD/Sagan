// MuJoCo simulator of the 4WS (swerve) robot.
//
// Behaves like the real low level (swerve_driver): subscribes to LowCmd,
// publishes LowState. Inside, the commands go through models of the
// STS3215 servos and of the Yahboom board + 520 motors, with the timing of
// the real buses (update rate, latency, command timeout).
//
// Topics:
//   /swerve/low_cmd       swerve_msgs/LowCmd     (in)
//   /swerve/low_state     swerve_msgs/LowState   (out, state_rate)
//   /swerve/ground_truth  nav_msgs/Odometry      (out, sim only: true pose)
//   /swerve/movers        geometry_msgs/PoseArray (out, sim only: moving obstacles)
//   /unilidar/cloud       sensor_msgs/PointCloud2 (out, simulated Unitree L1)
//   /unilidar/imu         sensor_msgs/Imu        (out, IMU of the L1)
//   /trekking/light       std_msgs/Bool          (in, recolours the robot's signal light)
//   /clock                rosgraph_msgs/Clock    (out)
//
// Parameters: see config/sim.yaml. Viewer keys: Space pause, Backspace
// reset, T camera follows the robot, L lidar points, Esc quit. Mouse: left drag rotate,
// right drag pan, scroll zoom.

#include <mujoco/mujoco.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/bool.hpp>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <cstring>
#include <mutex>
#include <random>
#include <string>
#include <vector>
#include <thread>
#include <utility>

#include "swerve_mujoco/actuator_models.hpp"
#include "swerve_mujoco/lidar_sim.hpp"
#include "swerve_mujoco/moving_obstacles.hpp"
#include "swerve_mujoco/physics.hpp"
#include "swerve_mujoco/sim_hardware.hpp"
#include "swerve_mujoco/viewer.hpp"
#include "swerve_msgs/msg/low_cmd.hpp"
#include "swerve_msgs/msg/low_state.hpp"

namespace swerve_mujoco
{

using swerve_msgs::msg::LowCmd;
using swerve_msgs::msg::LowState;

builtin_interfaces::msg::Time to_msg_time(double seconds)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(seconds));
  stamp.nanosec = static_cast<uint32_t>((seconds - stamp.sec) * 1e9);
  return stamp;
}

double from_msg_time(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec + stamp.nanosec * 1e-9;
}

class SimulatorNode : public rclcpp::Node
{
public:
  SimulatorNode()
  : Node("swerve_mujoco"), cmd_delay_(0.0, LowCmd{})
  {
    const std::string default_model =
      ament_index_cpp::get_package_share_directory("swerve_description") +
      "/models/scene.xml";
    model_file_ = declare_parameter<std::string>("model_file", default_model);
    ground_ = declare_parameter<std::string>("ground", "grass");
    headless_ = declare_parameter<bool>("headless", false);
    real_time_factor_ = declare_parameter<double>("real_time_factor", 1.0);
    screenshot_file_ = declare_parameter<std::string>("screenshot_file", "");
    // Moving obstacles (mover_* mocap bodies): -1 = new random pattern each run.
    mover_seed_ = declare_parameter<int>("movers.seed", -1);
    screenshot_time_ = declare_parameter<double>("screenshot_time", 1.0);

    // Bus timing.
    cmd_period_ = 1.0 / declare_parameter<double>("cmd_rate", 100.0);
    const double cmd_latency = declare_parameter<double>("cmd_latency", 0.004);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    state_period_ = 1.0 / declare_parameter<double>("state_rate", 100.0);
    state_latency_ = declare_parameter<double>("state_latency", 0.004);
    truth_period_ = 1.0 / declare_parameter<double>("ground_truth_rate", 50.0);
    battery_voltage_ = declare_parameter<double>("battery_voltage", 12.0);
    temperature_ = declare_parameter<double>("steer.temperature", 30.0);
    cmd_delay_ = DelayLine<LowCmd>(cmd_latency, LowCmd{});

    servo_.stall_torque = declare_parameter<double>("steer.stall_torque", servo_.stall_torque);
    servo_.no_load_speed = declare_parameter<double>("steer.no_load_speed", servo_.no_load_speed);
    servo_.default_max_accel =
      declare_parameter<double>("steer.default_max_accel", servo_.default_max_accel);
    servo_.kp = declare_parameter<double>("steer.kp", servo_.kp);
    servo_.kd = declare_parameter<double>("steer.kd", servo_.kd);
    servo_.deadband_ticks = declare_parameter<int>("steer.deadband_ticks", servo_.deadband_ticks);
    servo_.ticks_per_rev = declare_parameter<int>("steer.ticks_per_rev", servo_.ticks_per_rev);

    wheel_.time_constant = declare_parameter<double>("wheel.time_constant", wheel_.time_constant);
    wheel_.dead_time = declare_parameter<double>("wheel.dead_time", wheel_.dead_time);
    wheel_.max_accel = declare_parameter<double>("wheel.max_accel", wheel_.max_accel);
    wheel_.max_speed = declare_parameter<double>("wheel.max_speed", wheel_.max_speed);
    wheel_.stall_torque = declare_parameter<double>("wheel.stall_torque", wheel_.stall_torque);
    wheel_.no_load_speed = declare_parameter<double>("wheel.no_load_speed", wheel_.no_load_speed);
    wheel_.tracking_gain = declare_parameter<double>("wheel.tracking_gain", wheel_.tracking_gain);
    wheel_.integral_gain = declare_parameter<double>("wheel.integral_gain", wheel_.integral_gain);
    wheel_.counts_per_rev = declare_parameter<int>("wheel.counts_per_rev", wheel_.counts_per_rev);
    wheel_.speed_period = declare_parameter<double>("wheel.speed_period", wheel_.speed_period);

    // Simulated Unitree L1 (topics and frames as the real driver: check them
    // against the driver's documentation).
    lidar_enabled_ = declare_parameter<bool>("lidar.enabled", true);
    lidar_.points_per_second =
      declare_parameter<double>("lidar.points_per_second", lidar_.points_per_second);
    lidar_.horizontal_rate = declare_parameter<double>("lidar.horizontal_rate", lidar_.horizontal_rate);
    lidar_.vertical_rate = declare_parameter<double>("lidar.vertical_rate", lidar_.vertical_rate);
    lidar_.min_range = declare_parameter<double>("lidar.min_range", lidar_.min_range);
    lidar_.max_range = declare_parameter<double>("lidar.max_range", lidar_.max_range);
    lidar_.range_noise = declare_parameter<double>("lidar.range_noise", lidar_.range_noise);
    lidar_.frame_rate = declare_parameter<double>("lidar.frame_rate", lidar_.frame_rate);
    cloud_frame_ = declare_parameter<std::string>("lidar.cloud_frame", "unilidar_lidar");
    imu_frame_ = declare_parameter<std::string>("lidar.imu_frame", "unilidar_imu");
    imu_period_ = 1.0 / declare_parameter<double>("lidar.imu_rate", 250.0);
    gyro_noise_ = declare_parameter<double>("lidar.gyro_noise", 0.002);
    {
      const auto bias = declare_parameter<std::vector<double>>(
        "lidar.gyro_bias", std::vector<double>{0.0, 0.0, 0.0});
      for (size_t i = 0; i < 3 && i < bias.size(); ++i) {gyro_bias_[i] = bias[i];}
    }
    accel_noise_ = declare_parameter<double>("lidar.accel_noise", 0.02);
    const std::string cloud_topic =
      declare_parameter<std::string>("lidar.cloud_topic", "/unilidar/cloud");
    const std::string imu_topic = declare_parameter<std::string>("lidar.imu_topic", "/unilidar/imu");
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic, 50);

    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    state_pub_ = create_publisher<LowState>("/swerve/low_state", 10);
    truth_pub_ = create_publisher<nav_msgs::msg::Odometry>("/swerve/ground_truth", 10);
    movers_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/swerve/movers", 10);
    cmd_sub_ = create_subscription<LowCmd>("/swerve/low_cmd", 10,
        [this](LowCmd::ConstSharedPtr msg) {on_cmd(*msg);});
    // Trekking signal light (rule 4.3): dark green off, light green on.
    const std::string light_topic =
      declare_parameter<std::string>("light_topic", "/trekking/light");
    light_sub_ = create_subscription<std_msgs::msg::Bool>(light_topic, 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {light_on_ = msg->data;});
  }

  int run()
  {
    Physics physics(model_file_, ground_);
    hardware_ = std::make_unique<SimHardware>(physics.model(), servo_, wheel_);
    chassis_id_ = physics.chassis_id();
    light_model_ = physics.model();
    light_geom_ = mj_name2id(light_model_, mjOBJ_GEOM, "signal_light");
    setup_lidar(physics.model());
    movers_.setup(physics.model(), mover_seed_);
    if (movers_.size() > 0) {
      RCLCPP_INFO(get_logger(), "%zu moving obstacle(s)", movers_.size());
    }
    physics.set_hooks(
      [this](const mjModel * m, mjData * d) {before_step(m, d);},
      [this](const mjModel *, mjData * d) {after_reset(d);});
    RCLCPP_INFO(get_logger(), "Loaded %s (ground: %s)", model_file_.c_str(), ground_.c_str());

    if (!screenshot_file_.empty()) {
      return screenshot(physics);
    }

    physics.start(real_time_factor_, [this](double t) {publish_clock(t);});
    if (headless_) {
      RCLCPP_INFO(get_logger(), "Running headless. Ctrl+C to stop.");
      while (rclcpp::ok()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    } else {
      Viewer viewer(physics, false, [this] {return status_text();},
        [this](mjvScene * scene) {draw_lidar(scene);});
      RCLCPP_INFO(get_logger(), "Viewer open. Esc or Ctrl+C to quit.");
      while (rclcpp::ok() && !viewer.should_close()) {
        viewer.render();
      }
    }
    physics.stop();
    return 0;
  }

private:
  // ROS thread: a command arrives at the hardware after cmd_latency.
  void on_cmd(const LowCmd & msg)
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    const double now = sim_time_;
    cmd_delay_.push(now, msg);
    last_cmd_time_ = now;
    have_cmd_ = true;
  }

  // Physics thread (mutex held).
  void after_reset(mjData * d)
  {
    hardware_->reset(d);
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      cmd_delay_.reset(LowCmd{});
      have_cmd_ = false;
      last_cmd_time_ = 0.0;
    }
    sim_time_ = d->time;
    next_cmd_ = next_state_ = next_truth_ = next_imu_ = d->time;
    state_queue_.clear();
    scanner_.reset(d->time);
    movers_.reset(d);
    timed_out_ = true;
  }

  // Physics thread (mutex held), before every mj_step.
  void before_step(const mjModel * m, mjData * d)
  {
    const double t = d->time;
    sim_time_ = t;
    movers_.step(d, m->opt.timestep);
    update_light();

    // The driver writes to the servos and the board at cmd_rate.
    if (t >= next_cmd_ - 1e-9) {
      next_cmd_ += cmd_period_;
      LowCmd cmd;
      bool have;
      double last;
      {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd = cmd_delay_.get(t);
        have = have_cmd_;
        last = last_cmd_time_;
      }
      timed_out_ = !have || t - last > cmd_timeout_;
      hardware_->apply(t, cmd, !timed_out_);
    }

    hardware_->step(d, m->opt.timestep);

    // The hardware is read at state_rate; the reading arrives state_latency later.
    if (t >= next_state_ - 1e-9) {
      next_state_ += state_period_;
      LowState state = hardware_->state(temperature_, battery_voltage_);
      state.stamp = to_msg_time(t);
      if (timed_out_) {
        state.error_flags |= LowState::ERROR_CMD_TIMEOUT;
      }
      if (!hardware_->enabled()) {
        state.error_flags |= LowState::ERROR_DISABLED;
      }
      state_queue_.push_back(state);
    }
    while (!state_queue_.empty() &&
      from_msg_time(state_queue_.front().stamp) + state_latency_ <= t + 1e-9)
    {
      state_pub_->publish(state_queue_.front());
      state_queue_.pop_front();
    }

    if (t >= next_truth_ - 1e-9) {
      next_truth_ += truth_period_;
      publish_ground_truth(m, d);
    }

    if (lidar_site_ >= 0) {
      scanner_.scan(m, d, lidar_site_, lidar_body_, t, m->opt.timestep);
      if (scanner_.frame_ready(t)) {
        // Two statements: argument evaluation order is unspecified, and
        // reading start before take_frame sets it stamps the cloud 0.1 s late.
        double start = t;
        const auto points = scanner_.take_frame(t, start);
        publish_cloud(points, start);
      }
      if (imu_accel_ >= 0 && t >= next_imu_ - 1e-9) {
        next_imu_ += imu_period_;
        publish_imu(d, t);
      }
    }
  }

  void setup_lidar(const mjModel * m)
  {
    lidar_site_ = -1;
    const int site = mj_name2id(m, mjOBJ_SITE, "lidar_frame");
    if (!lidar_enabled_ || site < 0) {
      RCLCPP_INFO(get_logger(), "Lidar %s", site < 0 ? "not in the model" : "disabled");
      return;
    }
    lidar_site_ = site;
    lidar_body_ = m->site_bodyid[site];
    const int accel = mj_name2id(m, mjOBJ_SENSOR, "lidar_accel");
    const int gyro = mj_name2id(m, mjOBJ_SENSOR, "lidar_gyro");
    imu_accel_ = accel >= 0 ? m->sensor_adr[accel] : -1;
    imu_gyro_ = gyro >= 0 ? m->sensor_adr[gyro] : -1;
    if (imu_accel_ < 0 || imu_gyro_ < 0) {
      imu_accel_ = -1;
      RCLCPP_WARN(get_logger(), "No lidar_accel / lidar_gyro sensors: lidar IMU off");
    }
    scanner_ = LidarScanner(lidar_, 7);
    RCLCPP_INFO(get_logger(), "Lidar: %.0f points/s, cloud on %s at %.0f Hz",
      lidar_.points_per_second, cloud_pub_->get_topic_name(), lidar_.frame_rate);
  }

  // PointCloud2 with x, y, z, intensity (float32), ring (uint16), time
  // (float32, s since the cloud stamp).
  void publish_cloud(const std::vector<LidarPoint> & points, double start)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = to_msg_time(start);
    cloud.header.frame_id = cloud_frame_;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(points.size());
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = 24;
    cloud.row_step = cloud.point_step * cloud.width;
    auto field = [](const char * name, uint32_t offset, uint8_t type) {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = type;
        f.count = 1;
        return f;
      };
    using sensor_msgs::msg::PointField;
    cloud.fields = {
      field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
      field("z", 8, PointField::FLOAT32), field("intensity", 12, PointField::FLOAT32),
      field("ring", 16, PointField::UINT16), field("time", 20, PointField::FLOAT32)};
    cloud.data.assign(cloud.row_step, 0);
    for (size_t i = 0; i < points.size(); ++i) {
      uint8_t * out = cloud.data.data() + i * cloud.point_step;
      const LidarPoint & p = points[i];
      std::memcpy(out + 0, &p.x, 4);
      std::memcpy(out + 4, &p.y, 4);
      std::memcpy(out + 8, &p.z, 4);
      std::memcpy(out + 12, &p.intensity, 4);
      std::memcpy(out + 16, &p.ring, 2);
      std::memcpy(out + 20, &p.time, 4);
    }
    cloud_pub_->publish(cloud);
  }

  // IMU in the lidar housing: angular velocity and specific force (gravity
  // included, as a real accelerometer), in the IMU frame. No orientation.
  void publish_imu(const mjData * d, double t)
  {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = to_msg_time(t);
    imu.header.frame_id = imu_frame_;
    imu.orientation_covariance[0] = -1.0;  // not provided
    const mjtNum * a = d->sensordata + imu_accel_;
    const mjtNum * w = d->sensordata + imu_gyro_;
    imu.angular_velocity.x = w[0] + gyro_bias_[0] + gyro_noise_ * gauss_(rng_);
    imu.angular_velocity.y = w[1] + gyro_bias_[1] + gyro_noise_ * gauss_(rng_);
    imu.angular_velocity.z = w[2] + gyro_bias_[2] + gyro_noise_ * gauss_(rng_);
    imu.linear_acceleration.x = a[0] + accel_noise_ * gauss_(rng_);
    imu.linear_acceleration.y = a[1] + accel_noise_ * gauss_(rng_);
    imu.linear_acceleration.z = a[2] + accel_noise_ * gauss_(rng_);
    for (int i : {0, 4, 8}) {
      imu.angular_velocity_covariance[i] = gyro_noise_ * gyro_noise_;
      imu.linear_acceleration_covariance[i] = accel_noise_ * accel_noise_;
    }
    imu_pub_->publish(imu);
  }

  // Viewer: the last cloud as small spheres, coloured by height.
  void draw_lidar(mjvScene * scene) const
  {
    const mjtNum size[3] = {0.012, 0.0, 0.0};
    for (const auto & p : scanner_.last_world_points()) {
      if (scene->ngeom >= scene->maxgeom) {
        break;
      }
      const double h = std::clamp(static_cast<double>(p[2]) / 1.0, 0.0, 1.0);  // 0..1 m
      const float rgba[4] = {
        static_cast<float>(std::min(1.0, 2.0 * h)),
        static_cast<float>(std::min(1.0, 2.0 - 2.0 * h)) * 0.9f,
        static_cast<float>(1.0 - h) * 0.3f, 1.0f};
      const mjtNum pos[3] = {p[0], p[1], p[2]};
      mjvGeom * g = scene->geoms + scene->ngeom;
      mjv_initGeom(g, mjGEOM_SPHERE, size, pos, nullptr, rgba);
      g->category = mjCAT_DECOR;
      ++scene->ngeom;
    }
  }

  void publish_ground_truth(const mjModel * m, const mjData * d)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = to_msg_time(d->time);
    odom.header.frame_id = "world";
    odom.child_frame_id = "base_link";
    const mjtNum * p = d->xpos + 3 * chassis_id_;
    const mjtNum * q = d->xquat + 4 * chassis_id_;
    odom.pose.pose.position.x = p[0];
    odom.pose.pose.position.y = p[1];
    odom.pose.pose.position.z = p[2];
    odom.pose.pose.orientation.w = q[0];
    odom.pose.pose.orientation.x = q[1];
    odom.pose.pose.orientation.y = q[2];
    odom.pose.pose.orientation.z = q[3];
    // Velocity in world axes (local mode would use the body's inertia
    // frame, which is not the chassis frame), rotated into the chassis frame.
    mjtNum world[6];  // angular, then linear
    mj_objectVelocity(m, d, mjOBJ_BODY, chassis_id_, world, 0);
    mjtNum angular[3], linear[3];
    const mjtNum * rotation = d->xmat + 9 * chassis_id_;
    mju_mulMatTVec3(angular, rotation, world);
    mju_mulMatTVec3(linear, rotation, world + 3);
    odom.twist.twist.angular.x = angular[0];
    odom.twist.twist.angular.y = angular[1];
    odom.twist.twist.angular.z = angular[2];
    odom.twist.twist.linear.x = linear[0];
    odom.twist.twist.linear.y = linear[1];
    odom.twist.twist.linear.z = linear[2];
    truth_pub_->publish(odom);
    if (movers_.size() > 0) {
      geometry_msgs::msg::PoseArray poses;
      poses.header = odom.header;
      for (const auto & xy : movers_.positions()) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = xy[0];
        pose.position.y = xy[1];
        pose.orientation.w = 1.0;
        poses.poses.push_back(pose);
      }
      movers_pub_->publish(poses);
    }
  }

  // Viewer overlay (physics mutex held).
  std::pair<std::string, std::string> status_text() const
  {
    const char * mode = !hardware_->enabled() ? "disabled" :
      timed_out_ ? "enabled, TIMEOUT (wheels stopped)" : "enabled";
    char values[300];
    const double deg = 180.0 / M_PI;
    std::snprintf(values, sizeof(values),
        "%s\n%.0f  %.0f  %.0f  %.0f\n%.1f  %.1f  %.1f  %.1f", mode,
        hardware_->servo(0).measured_position() * deg,
        hardware_->servo(1).measured_position() * deg,
        hardware_->servo(2).measured_position() * deg,
        hardware_->servo(3).measured_position() * deg,
        hardware_->wheel(0).measured_speed(), hardware_->wheel(1).measured_speed(),
        hardware_->wheel(2).measured_speed(), hardware_->wheel(3).measured_speed());
    return {"Low-level command\nSteering fl fr rl rr (deg)\nWheels fl fr rl rr (rad/s)", values};
  }

  int screenshot(Physics & physics)
  {
    physics.advance(screenshot_time_);
    Viewer viewer(physics, true, [this] {return status_text();},
      [this](mjvScene * scene) {draw_lidar(scene);});
    viewer.save_screenshot(screenshot_file_);
    const RobotPose pose = physics.pose_unlocked();
    RCLCPP_INFO(get_logger(), "Saved %s at t=%.2f s; robot x=%.4f y=%.4f z=%.4f yaw=%.3f deg",
        screenshot_file_.c_str(), physics.data()->time, pose.x, pose.y,
        physics.data()->xpos[3 * physics.chassis_id() + 2], pose.yaw * 180.0 / M_PI);
    return 0;
  }

  void publish_clock(double sim_time)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = to_msg_time(sim_time);
    clock_pub_->publish(msg);
  }

  // Parameters.
  std::string model_file_;
  std::string ground_;
  bool headless_ = false;
  double real_time_factor_ = 1.0;
  std::string screenshot_file_;
  double screenshot_time_ = 1.0;
  double cmd_period_ = 0.01;
  double cmd_timeout_ = 0.5;
  double state_period_ = 0.01;
  double state_latency_ = 0.004;
  double truth_period_ = 0.02;
  double battery_voltage_ = 12.0;
  double temperature_ = 30.0;
  ServoParams servo_;
  WheelParams wheel_;
  bool lidar_enabled_ = true;
  LidarParams lidar_;
  std::string cloud_frame_, imu_frame_;
  double imu_period_ = 0.004;
  double gyro_noise_ = 0.002;
  double gyro_bias_[3] = {0.0, 0.0, 0.0};  // rad/s, constant offset
  double accel_noise_ = 0.02;

  // Physics thread (mutex held): the viewer reads geom_rgba under the same mutex.
  void update_light()
  {
    const bool on = light_on_;
    if (light_geom_ < 0 || on == light_shown_) {return;}
    light_shown_ = on;
    static const float off_rgba[4] = {0.0f, 0.25f, 0.05f, 1.0f};
    static const float on_rgba[4] = {0.45f, 1.0f, 0.45f, 1.0f};
    std::memcpy(light_model_->geom_rgba + 4 * light_geom_, on ? on_rgba : off_rgba,
      sizeof(off_rgba));
  }

  // Signal light: set by the ROS thread, shown by the physics thread.
  std::atomic<bool> light_on_{false};
  bool light_shown_ = false;
  mjModel * light_model_ = nullptr;
  int light_geom_ = -1;

  // Simulated hardware (physics thread / physics mutex).
  std::unique_ptr<SimHardware> hardware_;
  int chassis_id_ = -1;
  double next_cmd_ = 0.0;
  double next_state_ = 0.0;
  double next_truth_ = 0.0;
  bool timed_out_ = true;
  std::deque<LowState> state_queue_;
  LidarScanner scanner_;
  MovingObstacles movers_;
  long mover_seed_ = -1;
  int lidar_site_ = -1;
  int lidar_body_ = -1;
  int imu_accel_ = -1;
  int imu_gyro_ = -1;
  double next_imu_ = 0.0;
  std::mt19937 rng_{11};
  std::normal_distribution<double> gauss_{0.0, 1.0};

  // Commands from the ROS thread.
  std::mutex cmd_mutex_;
  DelayLine<LowCmd> cmd_delay_;
  bool have_cmd_ = false;
  double last_cmd_time_ = 0.0;
  std::atomic<double> sim_time_{0.0};

  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<LowState>::SharedPtr state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr truth_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr movers_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<LowCmd>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr light_sub_;
};

}  // namespace swerve_mujoco

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<swerve_mujoco::SimulatorNode>();

  // ROS callbacks run in their own thread; the main thread owns the viewer
  // (GLFW must run on the main thread).
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor] {executor.spin();});

  int code = 0;
  try {
    code = node->run();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    code = 1;
  }
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return code;
}
