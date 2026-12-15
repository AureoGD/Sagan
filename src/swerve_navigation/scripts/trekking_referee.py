#!/usr/bin/env python3
"""Runs one timed Trekking attempt on a simulated course and scores it with
the Copa Pinhao rules (revision 08/05/2026).

  ros2 launch swerve_navigation navigation.launch.py world:=trek1
  ros2 run swerve_navigation trekking_referee.py --course trek1 [--bonus]
  ros2 run swerve_navigation trekking_referee.py --course trek1 --judge-only
      (only judges: the robot is driven by something else, e.g.
       trekking_mission.py on a planned route; the clock starts when the
       robot first moves)

Mission (the robot's part): drive marker 1 -> 2 -> 3 -> 4 with Nav2
(NavigateThroughPoses). With --bonus each leg also goes through its optional
passages (the leg field of the course file). The next leg starts as soon as
the robot touches the current marker (rule 4.4: it need not stop).

Referee (judged on the simulator's ground truth, /swerve/ground_truth):
  4.3  marker reached when the robot's footprint overlaps the 1 x 1 m plate
  3.12 passage counted when the whole robot crosses its line, through it
  4.7  multipliers count only if taken before the last marker reached
  4.14 attempt ends if the robot is stuck (no marker for --leg-timeout s)
       or tips over
  4.15 attempt ends on touching an obstacle or the border, or leaving the arena
  4.17 10 minute limit
Score: time to the last marker reached x product of the multipliers.
Obstacles and the border are judged on the robot's real outline: the
0.42 m chassis square, the lidar and the four 130 x 50 mm wheels at their
steering angles (/joint_states, wheel centres at +-0.185 m). A 0.50 m square
(--square-collisions) left only 5 cm a side in a 0.60 m channel, where the
real robot with straight wheels has 9 cm. Markers and passages are judged
on a --robot-size square (default 0.50 m, the worst case
over all steering angles: the real outline is smaller when driving straight).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
import rclpy.executors
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def square_corners(x, y, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * dx - s * dy, y + s * dx + c * dy)
                     for dx, dy in ((half, half), (half, -half), (-half, -half), (-half, half))])


# Real outline (body frame, m): see the robot models in swerve_description.
CHASSIS_HALF = 0.21
LIDAR_BOX = (0.17, 0.25, 0.04)          # x from, x to, half width
WHEEL_POS = 0.185
WHEEL_R, WHEEL_HALF_W = 0.060, 0.025
STEER_JOINTS = {"steer_fl": (1, 1), "steer_fr": (1, -1), "steer_rl": (-1, 1), "steer_rr": (-1, -1)}


def rect_corners(cx, cy, ang, hx, hy):
    c, s = math.cos(ang), math.sin(ang)
    return np.array([(cx + c * dx - s * dy, cy + s * dx + c * dy)
                     for dx, dy in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))])


def polygon_edges_points(corners, n=12):
    """Points along the outline of a polygon (for distance checks)."""
    pts = []
    for i in range(len(corners)):
        a, b = corners[i], corners[(i + 1) % len(corners)]
        for t in np.linspace(0, 1, n, endpoint=False):
            pts.append(a + t * (b - a))
    return np.array(pts)


def dist_to_obstacle(o, px, py):
    if o["kind"] == "cylinder":
        return np.hypot(px - o["x"], py - o["y"]) - o["r"]
    c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
    lx = c * (px - o["x"]) + s * (py - o["y"])
    ly = -s * (px - o["x"]) + c * (py - o["y"])
    dx = np.maximum(np.abs(lx) - o["hx"], 0)
    dy = np.maximum(np.abs(ly) - o["hy"], 0)
    return np.hypot(dx, dy)


def inside_arena(poly, px, py):
    d = np.full(np.shape(px), np.inf)
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        L = math.hypot(x2 - x1, y2 - y1)
        d = np.minimum(d, ((x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)) / L)
    return d


class Passage:
    """Crossing of a passage line by the whole robot, through the line."""

    def __init__(self, p):
        self.p = p
        self.a = np.array(p["p1"], float)
        b = np.array(p["p2"], float)
        self.length = float(np.linalg.norm(b - self.a))
        self.t = (b - self.a) / self.length
        self.n = np.array([self.t[1], -self.t[0]])
        self.side = 0
        self.done_at = None

    def update(self, center, corners, now):
        rel = center - self.a
        along, across = float(rel @ self.t), float(rel @ self.n)
        if not (0.0 <= along <= self.length and abs(across) < 1.0):
            self.side = 0       # left the corridor through the line: start over
            return False
        d = (corners - self.a) @ self.n
        side = 1 if np.all(d > 0) else (-1 if np.all(d < 0) else 0)
        if side == 0:
            return False
        crossed = self.side != 0 and side != self.side and self.done_at is None
        self.side = side
        if crossed:
            self.done_at = now
        return crossed


class Referee(Node):
    def __init__(self, course, args):
        super().__init__("trekking_referee")
        self.c, self.args = course, args
        self.half = args.robot_size / 2
        self.pose = None          # (t, x, y, yaw, roll, pitch)
        self.movers = []
        self.track = []
        self.create_subscription(Odometry, "/swerve/ground_truth", self.on_truth, 50)
        self.create_subscription(PoseArray, "/swerve/movers", self.on_movers, 10)
        self.steer = {}
        self.create_subscription(JointState, "/joint_states", self.on_joints, 20)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        # The robot's light (rule 4.3), shown on the simulated robot. Only when
        # the referee drives: with --judge-only the driver (the mission) owns it.
        self.light_pub = self.create_publisher(Bool, "/trekking/light", 10)
        self.goal_handle = None
        self.result_future = None
        self.goal_status = None
        self.goal_seq = 0

    # --- inputs ---
    def on_joints(self, m):
        for n, p in zip(m.name, m.position):
            if n in STEER_JOINTS:
                self.steer[n] = p

    def real_outline(self, x, y, yaw):
        """Points on the outline of the chassis, lidar and wheels (world)."""
        c, s = math.cos(yaw), math.sin(yaw)
        polys = [rect_corners(x, y, yaw, CHASSIS_HALF, CHASSIS_HALF)]
        lx = (LIDAR_BOX[0] + LIDAR_BOX[1]) / 2
        polys.append(rect_corners(x + c * lx, y + s * lx, yaw,
                                  (LIDAR_BOX[1] - LIDAR_BOX[0]) / 2, LIDAR_BOX[2]))
        for name, (sx, sy) in STEER_JOINTS.items():
            bx, by = sx * WHEEL_POS, sy * WHEEL_POS
            polys.append(rect_corners(x + c * bx - s * by, y + s * bx + c * by,
                                      yaw + self.steer.get(name, 0.0), WHEEL_R, WHEEL_HALF_W))
        return np.vstack([polygon_edges_points(p, 6) for p in polys])

    def on_truth(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pose = (t, m.pose.pose.position.x, m.pose.pose.position.y, yaw, roll, pitch)

    def on_movers(self, m):
        self.movers = [(p.position.x, p.position.y) for p in m.poses]

    # --- mission ---
    def leg_poses(self, k, start):
        """Poses for the leg to marker k (2..4) from point `start`."""
        mk = self.c["markers"][k - 1]
        target = np.array([mk["x"], mk["y"]], float)
        pts = []
        if self.args.bonus:
            vias = [p for p in self.c["passages"] if p.get("leg") == k]
            d = target - start
            vias.sort(key=lambda p: float((np.add(p["p1"], p["p2"]) / 2 - start) @ d))
            for p in vias:
                a, b = np.array(p["p1"], float), np.array(p["p2"], float)
                mid = (a + b) / 2
                t = (b - a) / np.linalg.norm(b - a)
                n = np.array([t[1], -t[0]])
                prev = pts[-1][:2] if pts else start
                if (prev - mid) @ n > 0:
                    n = -n            # go from the side we come from
                yaw = math.atan2(n[1], n[0])
                pts.append((*(mid - 0.7 * n), yaw))
                pts.append((*(mid + 0.7 * n), yaw))
        prev = np.array(pts[-1][:2]) if pts else start
        d = target - prev
        yaw = math.atan2(d[1], d[0])
        if mk.get("cone"):
            # Cone on the centre: aim at the plate 0.45 m short of it.
            target = target - 0.45 * d / max(1e-6, np.linalg.norm(d))
        pts.append((target[0], target[1], yaw))
        return pts

    def send(self, pts):
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw in pts:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = yaw_quat(yaw)
            goal.poses.append(ps)
        self.goal_status = None
        self.goal_seq += 1
        seq = self.goal_seq
        fut = self.nav.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_accept(f, seq))

    def on_accept(self, fut, seq):
        # Results of a goal that was replaced (cancelled) are ignored.
        gh = fut.result()
        if seq != self.goal_seq:
            if gh.accepted:
                gh.cancel_goal_async()
            return
        if not gh.accepted:
            self.goal_status = GoalStatus.STATUS_ABORTED
            return
        self.goal_handle = gh
        self.result_future = gh.get_result_async()
        self.result_future.add_done_callback(lambda f: self.on_result(f, seq))

    def on_result(self, fut, seq):
        if seq == self.goal_seq:
            self.goal_status = fut.result().status

    def cancel(self, wait=False):
        """Cancel the running goal. With wait, also wait (up to 3 s) until
        Nav2 has finished it: a new goal sent while the old one runs is a
        preemption, and Nav2 Humble may then finish the new goal at once
        because the controller reaches the end of the old path."""
        if self.goal_handle is None:
            return
        self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        if wait and self.result_future is not None:
            end = time.time() + 3.0
            while rclpy.ok() and not self.result_future.done() and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.02)

    # --- referee ---
    def touching_marker(self, corners, k):
        mk = self.c["markers"][k - 1]
        lo = np.array([mk["x"] - 0.5, mk["y"] - 0.5]); hi = lo + 1.0
        # Separating-axis test: square plate vs rotated square robot.
        if np.any(corners.max(0) < lo) or np.any(corners.min(0) > hi):
            return False
        plate = np.array([lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]])
        for i in range(4):
            e = corners[(i + 1) % 4] - corners[i]
            ax = np.array([-e[1], e[0]])
            if (corners @ ax).max() < (plate @ ax).min() or (corners @ ax).min() > (plate @ ax).max():
                return False
        return True

    def collision(self, outline, center):
        if np.any(inside_arena(self.c["arena"], outline[:, 0], outline[:, 1]) <= 0):
            return "left the arena / hit the border"
        for o in self.c["obstacles"]:
            if np.any(dist_to_obstacle(o, outline[:, 0], outline[:, 1]) <= 0.0):
                return f"hit obstacle {o['name']}"
            if o["kind"] == "cylinder" and float(dist_to_obstacle(o, *center)) <= 0:
                return f"hit obstacle {o['name']}"
        for (mx, my), mv in zip(self.movers, self.c.get("movers", [])):
            if np.any(np.hypot(outline[:, 0] - mx, outline[:, 1] - my) <= mv["radius"]):
                return f"hit moving obstacle {mv['name']}"
        return None

    def run(self):
        a = self.args
        log = self.get_logger()
        log.info(f"Course {self.c['name']}: {self.c['title']}")
        while rclpy.ok() and (self.pose is None or not self.nav.server_is_ready()):
            rclpy.spin_once(self, timeout_sec=0.2)
        if a.judge_only:
            log.info("Judging only: waiting for the robot to move")
            x0, y0 = self.pose[1:3]
            while rclpy.ok() and math.hypot(self.pose[1] - x0, self.pose[2] - y0) < 0.02:
                rclpy.spin_once(self, timeout_sec=0.02)
        t0 = self.pose[0]
        log.info("Horn! (attempt starts, rule 4.12)")
        passages = [Passage(p) for p in self.c["passages"]]
        reached = {1: 0.0}
        k = 2
        start = np.array(self.pose[1:3])
        if not a.judge_only:
            self.send(self.leg_poses(k, start))
        leg_start, retries, last_moved = t0, 0, (t0, start)
        end_reason = None
        light_off_at = None
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.02)
                t, x, y, yaw, roll, pitch = self.pose
                now = t - t0
                if light_off_at is not None and now >= light_off_at:
                    self.light_pub.publish(Bool(data=False))
                    light_off_at = None
                center = np.array([x, y])
                corners = square_corners(x, y, yaw, self.half)
                self.track.append((round(now, 2), round(x, 3), round(y, 3), round(yaw, 3)))
                for p in passages:
                    if p.update(center, corners, now):
                        log.info(f"[{now:6.1f}s] passage {p.p['name']} crossed (x{p.p['multiplier']})")
                if self.args.square_collisions or not self.steer:
                    outline = polygon_edges_points(corners)
                else:
                    outline = self.real_outline(x, y, yaw)
                reason = self.collision(outline, center)
                if reason:
                    end_reason = f"{reason} (rule 4.15)"
                    break
                if abs(roll) > 1.0 or abs(pitch) > 1.0:
                    end_reason = "tipped over (rule 4.14)"
                    break
                if now > a.time_limit:
                    end_reason = "10 minute limit (rule 4.17)"
                    break
                if self.touching_marker(corners, k):
                    reached[k] = now
                    log.info(f"[{now:6.1f}s] marker {k} reached: light on (rule 4.3)")
                    if not a.judge_only:
                        self.light_pub.publish(Bool(data=True))
                        light_off_at = now + 1.0
                    if k == 4:
                        end_reason = "finished"
                        break
                    k += 1
                    if not a.judge_only:
                        self.cancel(wait=True)
                        self.send(self.leg_poses(k, center))
                    leg_start, retries = now, 0
                    continue
                if np.linalg.norm(center - last_moved[1]) > 0.3:
                    last_moved = (now, center)
                if now - leg_start > a.leg_timeout or now - last_moved[0] > a.stuck_time:
                    end_reason = f"stuck on the way to marker {k} (rule 4.14)"
                    break
                if self.goal_status is not None and self.goal_status != GoalStatus.STATUS_SUCCEEDED:
                    if retries >= a.retries:
                        end_reason = f"navigation gave up on the way to marker {k}"
                        break
                    retries += 1
                    log.warn(f"[{now:6.1f}s] Nav2 failed (status {self.goal_status}): retry {retries}")
                    self.send(self.leg_poses(k, center))
                elif self.goal_status == GoalStatus.STATUS_SUCCEEDED:
                    # Arrived at the goal without touching the plate: aim at the centre.
                    log.warn(f"[{now:6.1f}s] goal reached but marker {k} not touched: retry")
                    mk = self.c["markers"][k - 1]
                    self.send([(mk["x"], mk["y"], yaw)])
                    retries += 1
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            # Ctrl+C (or the driver script stopping us): still give the result.
            end_reason = "stopped (Ctrl+C) before the end"
        if end_reason is None:
            end_reason = "stopped before the end"
        if rclpy.ok():
            self.cancel()
            if light_off_at is not None:  # the last marker's light: 1 s, then off
                time.sleep(1.0)
                self.light_pub.publish(Bool(data=False))
        last = max(reached)
        mult = 1.0
        bonus = []
        for p in passages:
            if p.done_at is not None and p.done_at <= reached[last] and last > 1:
                mult *= p.p["multiplier"]
                bonus.append(p.p["name"])
        result = dict(course=self.c["name"], bonus_route=a.bonus, end=end_reason,
                      markers={str(m): round(v, 1) for m, v in reached.items()},
                      last_marker=last,
                      passages={p.p["name"]: (None if p.done_at is None else round(p.done_at, 1))
                                for p in passages},
                      multiplier=round(mult, 4),
                      score=None if last < 2 else round(reached[last] * mult, 1))
        print("\n===== Trekking result:", self.c["name"], "=====")
        print(f"  end:        {end_reason}")
        for m in (2, 3, 4):
            print(f"  marker {m}:   " + (f"{reached[m]:6.1f} s" if m in reached else "  --"))
        for p in passages:
            got = "--" if p.done_at is None else f"{p.done_at:.1f} s"
            print(f"  passage {p.p['name']} (x{p.p['multiplier']}): {got}")
        if last >= 2:
            print(f"  score:      {reached[last]:.1f} s x {mult:.3f} = {reached[last] * mult:.1f} s "
                  f"(up to marker {last}; ranking: marker 4 first, then 3, then 2, rule 4.18)")
        else:
            print("  score:      none (marker 2 not reached, rule 4.19)")
        if a.log:
            with open(a.log, "w") as f:
                json.dump(dict(result=result, track=self.track), f)
            print(f"  log:        {a.log}")
        return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--course", default="trek1", help="trek1..trek5, or a course .yaml file")
    ap.add_argument("--bonus", action="store_true", help="route through the optional passages")
    ap.add_argument("--judge-only", action="store_true", help="do not drive, only judge")
    ap.add_argument("--robot-size", type=float, default=0.50,
                    help="square for markers and passages (m)")
    ap.add_argument("--square-collisions", action="store_true",
                    help="judge collisions on the --robot-size square, not the real outline")
    ap.add_argument("--time-limit", type=float, default=600.0)
    ap.add_argument("--leg-timeout", type=float, default=180.0, help="s per leg before 'stuck'")
    ap.add_argument("--stuck-time", type=float, default=45.0, help="s without moving 0.3 m")
    ap.add_argument("--retries", type=int, default=3, help="Nav2 retries per leg")
    ap.add_argument("--log", default="", help="write result and track to this JSON file")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    path = args.course
    if not path.endswith(".yaml"):
        path = os.path.join(get_package_share_directory("swerve_description"), "models", "trek",
                            args.course + ".yaml")
    with open(path) as f:
        course = yaml.safe_load(f)
    rclpy.init()
    node = Referee(course, args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
