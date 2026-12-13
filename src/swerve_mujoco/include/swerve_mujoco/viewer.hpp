// GLFW window with the usual MuJoCo mouse camera and a text overlay.

#pragma once

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "swerve_mujoco/physics.hpp"

namespace swerve_mujoco
{

class Viewer
{
public:
  // Extra overlay lines: {titles, values}, newline separated. Called with
  // the physics mutex held.
  using StatusText = std::function<std::pair<std::string, std::string>()>;
  // Adds extra geoms (e.g. lidar points) to the scene. Called with the
  // physics mutex held.
  using Decorate = std::function<void(mjvScene *)>;

  Viewer(Physics & physics, bool hidden, StatusText status = nullptr, Decorate decorate = nullptr)
  : physics_(physics), status_(std::move(status)), decorate_(std::move(decorate))
  {
    if (!glfwInit()) {
      throw std::runtime_error("Could not initialize GLFW (no display?)");
    }
    if (hidden) {
      glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    }
    glfwWindowHint(GLFW_SAMPLES, 4);
    window_ = glfwCreateWindow(1280, 720, "Swerve robot - MuJoCo", nullptr, nullptr);
    if (!window_) {
      glfwTerminate();
      throw std::runtime_error("Could not create the GLFW window");
    }
    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    mjv_defaultCamera(&camera_);
    mjv_defaultOption(&option_);
    mjv_defaultScene(&scene_);
    mjr_defaultContext(&context_);
    mjv_makeScene(physics_.model(), &scene_, 8000);  // room for lidar points
    mjr_makeContext(physics_.model(), &context_, mjFONTSCALE_150);

    // Start looking at the robot from the front-left, following it.
    camera_.type = mjCAMERA_TRACKING;
    camera_.trackbodyid = physics_.chassis_id();
    camera_.distance = 2.2;
    camera_.azimuth = 135.0;
    camera_.elevation = -25.0;

    glfwSetWindowUserPointer(window_, this);
    glfwSetKeyCallback(window_, [](GLFWwindow * w, int key, int, int act, int) {
        static_cast<Viewer *>(glfwGetWindowUserPointer(w))->on_key(key, act);
      });
    glfwSetMouseButtonCallback(window_, [](GLFWwindow * w, int, int, int) {
        static_cast<Viewer *>(glfwGetWindowUserPointer(w))->on_button();
      });
    glfwSetCursorPosCallback(window_, [](GLFWwindow * w, double x, double y) {
        static_cast<Viewer *>(glfwGetWindowUserPointer(w))->on_move(x, y);
      });
    glfwSetScrollCallback(window_, [](GLFWwindow * w, double, double dy) {
        static_cast<Viewer *>(glfwGetWindowUserPointer(w))->on_scroll(dy);
      });
  }

  ~Viewer()
  {
    mjv_freeScene(&scene_);
    mjr_freeContext(&context_);
    glfwDestroyWindow(window_);
    glfwTerminate();
  }

  Viewer(const Viewer &) = delete;
  Viewer & operator=(const Viewer &) = delete;

  bool should_close() const {return glfwWindowShouldClose(window_);}

  // Draw one frame in the window.
  void render()
  {
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);
    draw(viewport, true);
    glfwSwapBuffers(window_);
    glfwPollEvents();
  }

  // Draw one frame off screen and save it as a binary PPM image.
  void save_screenshot(const std::string & file)
  {
    mjr_setBuffer(mjFB_OFFSCREEN, &context_);
    const mjrRect viewport = {0, 0, context_.offWidth, context_.offHeight};
    draw(viewport, false);
    std::vector<unsigned char> rgb(3 * viewport.width * viewport.height);
    mjr_readPixels(rgb.data(), nullptr, viewport, &context_);

    FILE * out = std::fopen(file.c_str(), "wb");
    if (!out) {
      throw std::runtime_error("Could not write " + file);
    }
    std::fprintf(out, "P6\n%d %d\n255\n", viewport.width, viewport.height);
    // OpenGL rows start at the bottom: write them top first.
    for (int row = viewport.height - 1; row >= 0; --row) {
      std::fwrite(rgb.data() + 3 * viewport.width * row, 1, 3 * viewport.width, out);
    }
    std::fclose(out);
  }

private:
  void draw(const mjrRect & viewport, bool with_help)
  {
    double time;
    RobotPose pose;
    std::pair<std::string, std::string> extra;
    {
      std::lock_guard<std::mutex> lock(physics_.mutex());
      mjv_updateScene(physics_.model(), physics_.data(), &option_, nullptr,
          &camera_, mjCAT_ALL, &scene_);
      time = physics_.data()->time;
      pose = physics_.pose_unlocked();
      if (status_) {
        extra = status_();
      }
      if (decorate_ && show_decorations_) {
        decorate_(&scene_);
      }
    }
    mjr_render(viewport, &scene_, &context_);

    char values[300];
    std::snprintf(values, sizeof(values), "%.2f s%s\n%.2f\n%.2f  %.2f m\n%.1f deg",
        time, physics_.paused() ? "  (paused)" : "", physics_.real_time_ratio(),
        pose.x, pose.y, pose.yaw * 180.0 / M_PI);
    std::string titles = "Time\nReal-time ratio\nRobot x, y\nRobot heading";
    std::string all_values = values;
    if (!extra.first.empty()) {
      titles += "\n" + extra.first;
      all_values += "\n" + extra.second;
    }
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, titles.c_str(), all_values.c_str(),
        &context_);
    if (with_help) {
      const char * follow = camera_.type == mjCAMERA_TRACKING ? "on" : "off";
      const char * points = show_decorations_ ? "on" : "off";
      char keys[200];
      std::snprintf(keys, sizeof(keys),
          "pause / run\nreset\nfollow robot (%s)\nlidar points (%s)\nrotate / pan / zoom\nquit",
          follow, points);
      mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
          "Space\nBackspace\nT\nL\nMouse L / R / wheel\nEsc", keys, &context_);
    }
  }

  void on_key(int key, int action)
  {
    if (action != GLFW_PRESS) {
      return;
    }
    switch (key) {
      case GLFW_KEY_SPACE:
        physics_.toggle_pause();
        break;
      case GLFW_KEY_BACKSPACE:
        physics_.request_reset();
        break;
      case GLFW_KEY_T:
        if (camera_.type == mjCAMERA_TRACKING) {
          camera_.type = mjCAMERA_FREE;
        } else {
          camera_.type = mjCAMERA_TRACKING;
          camera_.trackbodyid = physics_.chassis_id();
        }
        break;
      case GLFW_KEY_L:
        show_decorations_ = !show_decorations_;
        break;
      case GLFW_KEY_ESCAPE:
        glfwSetWindowShouldClose(window_, GLFW_TRUE);
        break;
      default:
        break;
    }
  }

  void on_button()
  {
    left_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    right_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    middle_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    glfwGetCursorPos(window_, &last_x_, &last_y_);
  }

  void on_move(double x, double y)
  {
    const double dx = x - last_x_;
    const double dy = y - last_y_;
    last_x_ = x;
    last_y_ = y;
    if (!left_ && !right_ && !middle_) {
      return;
    }
    int width, height;
    glfwGetWindowSize(window_, &width, &height);
    const bool shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
      glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    int action;
    if (right_) {
      action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    } else if (left_) {
      action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    } else {
      action = mjMOUSE_ZOOM;
    }
    mjv_moveCamera(physics_.model(), action, dx / height, dy / height, &camera_);
  }

  void on_scroll(double dy)
  {
    mjv_moveCamera(physics_.model(), mjMOUSE_ZOOM, 0.0, -0.05 * dy, &camera_);
  }

  Physics & physics_;
  StatusText status_;
  Decorate decorate_;
  bool show_decorations_ = false;  // lidar points: off by default, L to show
  GLFWwindow * window_ = nullptr;
  mjvCamera camera_;
  mjvOption option_;
  mjvScene scene_;
  mjrContext context_;
  bool left_ = false, right_ = false, middle_ = false;
  double last_x_ = 0.0, last_y_ = 0.0;
};

}  // namespace swerve_mujoco
