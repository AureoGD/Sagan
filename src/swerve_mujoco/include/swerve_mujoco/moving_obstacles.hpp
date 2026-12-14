// Moving obstacles (Trekking rule 3.13-3.15): every mocap body named
// "mover_<id>" wanders inside a box with a random, unpredictable pattern.
//
// The box and top speed come from a custom numeric of the model:
//   <custom><numeric name="mover_<id>" data="xmin ymin xmax ymax max_speed"/></custom>
// The body's centre is kept inside the box; the scene must leave a 0.60 m
// opening beside it wherever it is (rule 3.15).
//
// Motion: pick a random point in the box and a random speed (30-100 % of
// max_speed), go there in a straight line, sometimes pause 0.5-3 s, repeat.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <random>
#include <string>
#include <vector>

namespace swerve_mujoco
{

class MovingObstacles
{
public:
  // seed < 0: different pattern every run (std::random_device).
  void setup(const mjModel * m, long seed)
  {
    movers_.clear();
    rng_.seed(seed < 0 ? std::random_device{}() : static_cast<unsigned>(seed));
    for (int b = 0; b < m->nbody; ++b) {
      const char * name = mj_id2name(m, mjOBJ_BODY, b);
      if (!name || std::strncmp(name, "mover_", 6) != 0 || m->body_mocapid[b] < 0) {
        continue;
      }
      const int n = mj_name2id(m, mjOBJ_NUMERIC, name);
      if (n < 0 || m->numeric_size[n] < 5) {
        continue;
      }
      const mjtNum * p = m->numeric_data + m->numeric_adr[n];
      Mover mv;
      mv.mocap = m->body_mocapid[b];
      mv.name = name;
      mv.xmin = p[0]; mv.ymin = p[1]; mv.xmax = p[2]; mv.ymax = p[3];
      mv.max_speed = std::min<double>(p[4], 1.0);  // rule 3.13: at most 1 m/s
      movers_.push_back(mv);
    }
  }

  std::size_t size() const {return movers_.size();}

  // Current (x, y) of every obstacle, in model order.
  std::vector<std::array<double, 2>> positions() const
  {
    std::vector<std::array<double, 2>> out;
    for (const auto & mv : movers_) {
      out.push_back({mv.x, mv.y});
    }
    return out;
  }

  void reset(mjData * d)
  {
    for (auto & mv : movers_) {
      mv.x = d->mocap_pos[3 * mv.mocap];
      mv.y = d->mocap_pos[3 * mv.mocap + 1];
      mv.pause = 0.0;
      new_target(mv);
    }
  }

  // Move every obstacle by one time step.
  void step(mjData * d, double dt)
  {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (auto & mv : movers_) {
      if (mv.pause > 0.0) {
        mv.pause -= dt;
      } else {
        const double dx = mv.tx - mv.x, dy = mv.ty - mv.y;
        const double dist = std::hypot(dx, dy);
        const double stride = mv.speed * dt;
        if (dist <= stride) {
          mv.x = mv.tx; mv.y = mv.ty;
          if (u(rng_) < 0.3) {
            mv.pause = 0.5 + 2.5 * u(rng_);
          }
          new_target(mv);
        } else {
          mv.x += dx / dist * stride;
          mv.y += dy / dist * stride;
        }
      }
      d->mocap_pos[3 * mv.mocap] = mv.x;
      d->mocap_pos[3 * mv.mocap + 1] = mv.y;
    }
  }

private:
  struct Mover
  {
    int mocap = -1;
    std::string name;
    double xmin = 0, ymin = 0, xmax = 0, ymax = 0, max_speed = 0;
    double x = 0, y = 0, tx = 0, ty = 0, speed = 0, pause = 0;
  };

  void new_target(Mover & mv)
  {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    mv.tx = mv.xmin + (mv.xmax - mv.xmin) * u(rng_);
    mv.ty = mv.ymin + (mv.ymax - mv.ymin) * u(rng_);
    mv.speed = mv.max_speed * (0.3 + 0.7 * u(rng_));
  }

  std::vector<Mover> movers_;
  std::mt19937 rng_{1};
};

}  // namespace swerve_mujoco
