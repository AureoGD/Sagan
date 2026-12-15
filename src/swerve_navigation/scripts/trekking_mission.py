#!/usr/bin/env python3
"""Drives a planned Trekking route (plan_route.py) with Nav2: the robot's own
program for an attempt, on the real robot or in the simulator. Needs
navigation.launch.py running, normally in mode:=localization on the saved map.

  ros2 run swerve_navigation trekking_mission.py --route ~/maps/arena_route.yaml

Each leg is driven in stages. For each passage: Nav2 takes the robot to a
point 0.5 m before its entry, facing along the passage ("align"); then the
mission itself drives it straight along the line through entry and exit
("drive", /cmd_vel, fixed heading, correcting the side offset: with the
wheels straight the robot is 0.42 m wide, 9 cm a side in a 0.60 m gap).
MPPI could not do the last metre into a 0.60 m gap from a slight angle
(trek2, trek5: "Optimizer fail to compute path", "Failed to make
progress"). The drive stops for anything in the corridor ahead (/scan) and
hands over to Nav2 (a goal through entry and exit) if it is blocked, leaves
the line or makes no progress. Each passage is checked to really cross the
line (if not, it is tried again, then dropped). Then the marker. The robot knows it is on a marker when its footprint, at the
estimated pose (TF map -> base_link), overlaps the plate by --touch-margin;
then it turns the light on (std_msgs/Bool on /trekking/light, for
--light-time s, rules 4.3-4.5) and goes on at once (rule 4.4: no stop).
The margin guards against localization error: a light before really being
on the marker ends the attempt (rule 4.6). On a marker with a cone the
plate centre is taken from the cone seen in /scan (find_cone), not only
from the map, which can be warped in open areas (trek5 marker 4: 0.5-0.9 m).
If Nav2 fails with the robot standing in a passage (askew, the footprint
touches both sides: "Starting point in lethal space"), the robot first
slides straight out of it (escape_passage), then Nav2 tries again.

--wait-start: wait for std_msgs/Empty on /trekking/start (e.g. a button)
instead of starting at once (rule 4.13: move within 30 s of the horn).
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformListener


def square_corners(x, y, yaw, half):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * dx - s * dy, y + s * dx + c * dy)
                     for dx, dy in ((half, half), (half, -half), (-half, -half), (-half, half))])


def overlaps(corners, cx, cy, half):
    """Robot polygon vs axis-aligned square plate (separating axes)."""
    lo, hi = np.array([cx - half, cy - half]), np.array([cx + half, cy + half])
    if np.any(corners.max(0) < lo) or np.any(corners.min(0) > hi):
        return False
    plate = np.array([lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]])
    for i in range(4):
        e = corners[(i + 1) % 4] - corners[i]
        ax = np.array([-e[1], e[0]])
        if (corners @ ax).max() < (plate @ ax).min() or (corners @ ax).min() > (plate @ ax).max():
            return False
    return True


class Mission(Node):
    def __init__(self, route, args):
        super().__init__("trekking_mission")
        self.route, self.args = route, args
        self.buf = Buffer()
        self.tf = TransformListener(self.buf, self)
        self.nav = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.light_pub = self.create_publisher(Bool, "/trekking/light", 10)
        self.started = not args.wait_start
        self.create_subscription(Empty, "/trekking/start", lambda _: setattr(self, "started", True), 1)
        self.goal_handle = self.result_future = self.goal_status = None
        self.goal_seq = 0
        self.light_off_at = None
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.scan = None
        # Best effort, like the publisher (pointcloud_to_laserscan): a reliable
        # subscription gets no messages at all.
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m),
                                 qos_profile_sensor_data)

    def pose(self):
        try:
            t = self.buf.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- Nav2 ---
    def send(self, pts):
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw in pts:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            goal.poses.append(ps)
        self.goal_status = None
        self.goal_seq += 1
        seq = self.goal_seq
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_accept(f, seq))

    def on_accept(self, fut, seq):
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
        # Wait for the old goal to end: a new goal sent while it runs is a
        # preemption, which Nav2 Humble may finish at once (end of old path).
        if self.goal_handle is None:
            return
        self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        if wait and self.result_future is not None:
            end = time.time() + 3.0
            while rclpy.ok() and not self.result_future.done() and time.time() < end:
                rclpy.spin_once(self, timeout_sec=0.02)

    def light(self, on):
        self.light_pub.publish(Bool(data=on))

    # --- attempt ---
    @staticmethod
    def past_exit(p, entry, exit_):
        """At most 0.1 m short of the exit along the passage direction. The
        exit is placed where the robot has room to turn; stopping the stage
        0.36 m short of it left the robot in the trek1 channel mouth, where
        the next plan failed ("Starting point in lethal space")."""
        dx, dy = exit_[0] - entry[0], exit_[1] - entry[1]
        n = math.hypot(dx, dy)
        if n < 1e-6:
            return True
        return ((p[0] - exit_[0]) * dx + (p[1] - exit_[1]) * dy) / n >= -0.1

    def stages(self, leg, passages):
        """A leg as stages: per passage "align" (Nav2 to a point 0.5 m before
        the entry, facing along the passage) and "drive" (straight along the
        line to the exit, see drive_line); then the marker."""
        wps = leg["waypoints"]
        leads = leg.get("leads", [])
        out = []
        for i, name in enumerate(leg["passages"]):
            en, ex = wps[2 * i], wps[2 * i + 1]
            if i < len(leads):
                pre = leads[i]      # plan_route.py: checked on the map
            else:
                d = np.array(en[:2], float) - np.array(ex[:2], float)
                pre = np.array(en[:2], float) + 0.5 * d / np.linalg.norm(d)
                pre = [float(pre[0]), float(pre[1]), en[2]]
            out.append(("align", name, [pre]))
            out.append(("drive", name, [pre, en, ex]))
        out.append(("marker", None, [wps[-1]]))
        return out

    def find_cone(self, p, cx, cy, search=1.0, max_range=3.0):
        """The marker's cone in the scan: a small isolated cluster (<= 0.25 m
        across) within `search` m of the plate centre (cx, cy) as placed with
        the estimated pose p. Returns its map position, or None. The cone
        stands on the plate centre, so where the scan sees it is where the
        plate really is, whatever the localization error (trek5: the map is
        warped near marker 4 and the pose was 0.5-0.9 m off there)."""
        m = self.scan
        if m is None or p is None:
            return None
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r < max_range)
        if not np.any(ok):
            return None
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        pts = np.stack([x, y], 1)
        # Clusters of consecutive points closer than 0.15 m to each other.
        gaps = np.linalg.norm(np.diff(pts, axis=0), axis=1) > 0.15
        bounds = np.concatenate([[0], np.nonzero(gaps)[0] + 1, [len(pts)]])
        c, s = math.cos(p[2]), math.sin(p[2])
        best, best_d = None, search
        for i0, i1 in zip(bounds[:-1], bounds[1:]):
            cl = pts[i0:i1]
            if len(cl) < 2 or np.linalg.norm(cl[-1] - cl[0]) > 0.25:
                continue
            ctr = cl.mean(0)
            ctr = ctr + 0.06 * ctr / max(1e-6, np.linalg.norm(ctr))   # surface -> axis
            wx, wy = p[0] + c * ctr[0] - s * ctr[1], p[1] + s * ctr[0] + c * ctr[1]
            d = math.hypot(wx - cx, wy - cy)
            if d < best_d:
                best, best_d = (wx, wy), d
        return best

    def walls_ahead(self, half_gap):
        """Side offset and heading error from the passage walls in /scan:
        a line y = a + b*x (base_link) fitted to the points on each side
        within 0.25-1.2 m ahead. Returns (e, yaw_err) in drive_line's
        convention (e > 0: left of the centre line), or None unless both
        walls are seen at about the passage width. trek1 P3: the channel
        is 0.60 m for a 0.50 m robot, 5 cm a side, and the map pose was
        8 cm off at its mouth (the robot hit the wall end)."""
        m = self.scan
        if m is None:
            return None
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        near = (x > 0.25) & (x < 1.2) & (np.abs(y) > 0.15) & (np.abs(y) < half_gap + 0.25)
        fits = []
        for side in (1, -1):
            sel = near & (np.sign(y) == side)
            if np.count_nonzero(sel) < 5 or np.ptp(x[sel]) < 0.3:
                return None
            b, a0 = np.polyfit(x[sel], y[sel], 1)
            fits.append((a0, b))
        (al, bl), (ar, br) = fits
        if abs((al - ar) - 2 * half_gap) > 0.12 or abs(bl - br) > 0.1 or abs(bl + br) / 2 > 0.3:
            return None
        return -(al + ar) / 2, math.atan((bl + br) / 2)

    def blocked_ahead(self, length=0.35, half_width=0.20):
        """Scan points (base_link) in the corridor just ahead of the robot."""
        m = self.scan
        if m is None:
            return False
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        front = 0.25    # robot half length
        return bool(np.any((x > front) & (x < front + length) & (np.abs(y) < half_width)))

    def drive_line(self, entry, exit_, t0, half_gap=0.45):
        """Drive straight from where the robot is along the line entry -> exit,
        heading fixed along it, until at most 5 cm short of the exit.
        Returns "ok", or "blocked"/"off line"/"no progress" (then Nav2 takes
        over). Speed --pass-speed; side offset and heading corrected from
        the map pose. The corridor checked for obstacles keeps 0.15 m from
        the sides of the passage (half_gap: half its width): at 0.20 m the
        walls of the 0.60 m trek1 channel, 0.30 m away, were in it with 3 cm
        of offset and 3 deg of heading ("blocked" at the channel mouth)."""
        a = self.args
        corridor = max(0.08, min(0.20, half_gap - 0.15))
        e0, e1 = np.array(entry[:2], float), np.array(exit_[:2], float)
        u = (e1 - e0) / np.linalg.norm(e1 - e0)
        nperp = np.array([-u[1], u[0]])
        yaw_ref = math.atan2(u[1], u[0])
        best_s, best_t, blocked_since = -1e9, self.now(), None
        result = None
        log = self.get_logger()
        first = True
        used_walls = False
        bias = None                  # (offset, heading) map minus walls
        p, s, e, yaw_err = None, 0.0, 0.0, 0.0
        start = self.now()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)
            now = self.now()
            if self.light_off_at is not None and now >= self.light_off_at:
                self.light(False)
                self.light_off_at = None
            p = self.pose()
            if p is None:
                continue
            q = np.array(p[:2])
            s = float((q - e1) @ u)          # < 0 before the exit
            e = float((q - e0) @ nperp)      # side offset from the line
            yaw_err = (yaw_ref - p[2] + math.pi) % (2 * math.pi) - math.pi
            walls = self.walls_ahead(half_gap) if half_gap < 0.40 else None
            if walls is not None:
                # Narrow passage: trust the walls, not the map. Keep the
                # difference: near the exit the walls ahead get too short to
                # fit (and closer than the 0.4 m scan minimum), and going
                # back to the raw map pose (8 cm off) put the robot into the
                # trek1 channel wall.
                bias = (e - walls[0], yaw_err - walls[1])
                e, yaw_err = walls
            elif bias is not None:
                e, yaw_err = e - bias[0], yaw_err - bias[1]
            if walls is not None:
                if not used_walls:
                    log.info(f"[{now - t0:6.1f}s]   walls seen: offset {e:+.3f} m, "
                             f"heading error {math.degrees(yaw_err):+.1f} deg")
                    used_walls = True
            if first:
                log.info(f"[{now - t0:6.1f}s]   straight drive: {-s:.2f} m to the exit, "
                         f"offset {e:+.3f} m, heading error {math.degrees(yaw_err):+.1f} deg")
                first = False
            if s >= -0.05:
                result = "ok"
                break
            if abs(e) > 0.2:
                result = "off line"
                break
            lined_up = abs(e) < 0.10 and abs(yaw_err) < 0.175
            if s > best_s + 0.05 or not lined_up:
                best_s, best_t = s, now          # no progress timer only once lined up
            if now - best_t > 4.0 or now - start > 20.0:
                result = "no progress"
                break
            if self.blocked_ahead(half_width=corridor):
                blocked_since = blocked_since or now
                if now - blocked_since > 3.0:
                    result = "blocked"
                    break
                self.cmd_pub.publish(Twist())
                continue
            blocked_since = None
            v = min(a.pass_speed, 0.15 + 0.5 * (-s))           # slow down at the exit
            # Line up first: full speed only within 3 cm of the line and 3 deg
            # of the heading, none beyond 10 cm / 10 deg (trek1: entering the
            # 0.60 m channel 0.2 m off the line touched its wall).
            v *= max(0.0, min(1.0, (0.10 - abs(e)) / 0.07)) * \
                max(0.0, min(1.0, (0.175 - abs(yaw_err)) / 0.12))
            v_lat = max(-0.15, min(0.15, -1.5 * e))
            wx, wy = v * u + v_lat * nperp
            yaw_used = yaw_ref - yaw_err     # = p[2] unless the walls corrected it
            c, sn = math.cos(yaw_used), math.sin(yaw_used)
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = c * wx + sn * wy, -sn * wx + c * wy
            cmd.angular.z = max(-0.5, min(0.5, 2.0 * yaw_err))
            self.cmd_pub.publish(cmd)
        self.cmd_pub.publish(Twist())
        if p is not None:
            log.info(f"[{self.now() - t0:6.1f}s]   straight drive {result}: offset {e:+.3f} m, "
                     f"heading error {math.degrees(yaw_err):+.1f} deg, {-s:.2f} m to the exit")
        return result

    def escape_passage(self, passages, goal, t0):
        """If the robot stands in a passage, slide it straight out along the
        passage normal, to the side of `goal`, heading kept. trek5 P2: MPPI
        drove into the 0.64 m gate 26 deg askew on the way to the lead-in
        point beyond it; askew the footprint touches both posts, so every
        plan then failed ("Starting point in lethal space"). Turning in the
        gate could hit a post (half diagonal 0.34 m), sliding cannot.
        Returns True if it moved."""
        p = self.pose()
        if p is None:
            return False
        q = np.array(p[:2])
        for name, pa in passages.items():
            p1, p2 = np.array(pa["p1"], float), np.array(pa["p2"], float)
            mid, t = (p1 + p2) / 2, (p2 - p1) / np.linalg.norm(p2 - p1)
            nrm, half_w = np.array([-t[1], t[0]]), np.linalg.norm(p2 - p1) / 2
            d = q - mid
            if abs(d @ t) > half_w or abs(d @ nrm) > 0.45:
                continue
            side = 1.0 if (np.array(goal[:2], float) - mid) @ nrm > 0 else -1.0
            target = mid + (d @ t) * t + side * 0.55 * nrm
            self.get_logger().warn(f"[{self.now() - t0:6.1f}s] stuck in passage {name}: "
                                   f"sliding out of it")
            end = self.now() + 8.0
            while rclpy.ok() and self.now() < end:
                rclpy.spin_once(self, timeout_sec=0.02)
                p = self.pose()
                if p is None:
                    continue
                err = target - np.array(p[:2])
                if np.linalg.norm(err) < 0.05:
                    break
                w = err * min(0.15, np.linalg.norm(err)) / np.linalg.norm(err)
                c, sn = math.cos(p[2]), math.sin(p[2])
                cmd = Twist()
                cmd.linear.x, cmd.linear.y = c * w[0] + sn * w[1], -sn * w[0] + c * w[1]
                self.cmd_pub.publish(cmd)
            self.cmd_pub.publish(Twist())
            return True
        return False

    def run(self):
        a, log = self.args, self.get_logger()
        markers = {m["id"]: m for m in self.route["markers"]}
        passages = {p["name"]: p for p in self.route.get("passages", [])}
        while rclpy.ok() and (self.pose() is None or not self.nav.server_is_ready()):
            rclpy.spin_once(self, timeout_sec=0.2)
        self.light(False)
        if not self.started:
            log.info("Ready: waiting for /trekking/start")
            while rclpy.ok() and not self.started:
                rclpy.spin_once(self, timeout_sec=0.1)
        t0 = self.now()
        est = self.route.get("estimate", {})
        log.info(f"Go! route estimate {est.get('time_s', '?')} s x {est.get('multiplier', '?')}")
        half_plate = 0.5 - a.touch_margin
        for leg in self.route["legs"]:
            k = leg["to"]
            mk = markers[k]
            log.info(f"leg to marker {k}" + (f" through {', '.join(leg['passages'])}" if leg["passages"] else ""))
            plan = self.stages(leg, passages)
            leg_start = self.now()
            si = 0
            pass_tries = {}
            while si < len(plan):
                kind, name, pts = plan[si]
                if kind == "drive":
                    pa = passages[name]
                    p1, p2 = np.array(pa["p1"], float), np.array(pa["p2"], float)
                    mid, t = (p1 + p2) / 2, (p2 - p1) / np.linalg.norm(p2 - p1)
                    nrm, half_w = np.array([-t[1], t[0]]), np.linalg.norm(p2 - p1) / 2
                    q0 = self.pose()
                    side0 = q0 is not None and (np.array(q0[:2]) - mid) @ nrm > 0
                    res = self.drive_line(pts[1], pts[2], t0, half_w)
                    q1 = self.pose()
                    crossed = q1 is not None and ((np.array(q1[:2]) - mid) @ nrm > 0) != side0 \
                        and abs((np.array(q1[:2]) - mid) @ t) <= half_w + 0.5
                    now = self.now()
                    if res == "ok" and crossed:
                        log.info(f"[{now - t0:6.1f}s] passage {name} crossed")
                        si += 1
                    else:
                        log.warn(f"[{now - t0:6.1f}s] passage {name}: straight drive {res}: Nav2 takes over")
                        plan[si] = ("pass", name, [pts[1], pts[2]])
                    continue
                if kind == "pass":
                    pa = passages[name]
                    p1, p2 = np.array(pa["p1"], float), np.array(pa["p2"], float)
                    mid, t = (p1 + p2) / 2, (p2 - p1) / np.linalg.norm(p2 - p1)
                    nrm, half_w = np.array([-t[1], t[0]]), np.linalg.norm(p2 - p1) / 2
                    side0, crossed = None, False
                if kind == "marker":
                    # Plate centre in the map frame, corrected by the cone.
                    mcx, mcy = mk["x"], mk["y"]
                    cone_obs, last_scan = [], None
                    goal_pts = pts
                self.send(pts)
                retries = escapes = 0
                result = None
                while rclpy.ok() and result is None:
                    rclpy.spin_once(self, timeout_sec=0.02)
                    now = self.now()
                    if kind == "marker" and mk.get("cone") and self.scan is not last_scan:
                        last_scan = self.scan
                        q = self.pose()
                        seen = self.find_cone(q, mk["x"], mk["y"])
                        if seen is not None:
                            cone_obs = (cone_obs + [seen])[-5:]
                        if len(cone_obs) >= 3:
                            ox, oy = np.median(np.array(cone_obs), 0)
                            if math.hypot(ox - mcx, oy - mcy) > 0.10:
                                dx, dy = ox - mk["x"], oy - mk["y"]
                                log.info(f"[{now - t0:6.1f}s] marker {k}: cone seen "
                                         f"{math.hypot(dx, dy):.2f} m from where the map puts it: "
                                         f"aiming at the cone")
                                mcx, mcy = ox, oy
                                pts = [(x + dx, y + dy, yaw) for x, y, yaw in goal_pts]
                                self.cancel(wait=True)      # not a preemption, see cancel()
                                self.send(pts)
                                continue
                    if self.light_off_at is not None and now >= self.light_off_at:
                        self.light(False)
                        self.light_off_at = None
                    p = self.pose()
                    if kind == "pass" and p is not None:
                        d = np.array(p[:2]) - mid
                        side = d @ nrm > 0
                        if side0 is None:
                            side0 = side
                        elif side != side0 and abs(d @ t) <= half_w:
                            crossed = True
                    if kind == "marker" and p is not None and overlaps(
                            square_corners(*p, a.robot_size / 2), mcx, mcy, half_plate):
                        self.light(True)
                        self.light_off_at = now + a.light_time
                        log.info(f"[{now - t0:6.1f}s] marker {k}: light on")
                        result = "touched"
                        break
                    if kind == "pass" and crossed and p is not None and \
                            math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) < 0.4 and \
                            self.past_exit(p, pts[-2], pts[-1]):
                        result = "ok"       # through: go on without stopping
                        break
                    if now - leg_start > a.leg_timeout:
                        log.error(f"marker {k} not reached in {a.leg_timeout:.0f} s: giving up")
                        self.cancel()
                        return False
                    if self.goal_status is None:
                        continue
                    if self.goal_status == GoalStatus.STATUS_SUCCEEDED:
                        if kind == "align":
                            result = "ok"
                            break
                        if kind == "pass":
                            result = "ok" if crossed else "missed"
                        else:
                            log.warn(f"[{now - t0:6.1f}s] goal reached, marker {k} not sensed: to the plate centre")
                            if mk.get("cone") and p is not None:
                                # Not onto the cone: 0.40 m short of it.
                                d = math.hypot(mcx - p[0], mcy - p[1])
                                f = max(0.0, d - 0.40) / max(d, 1e-6)
                                pts = [(p[0] + f * (mcx - p[0]), p[1] + f * (mcy - p[1]), p[2])]
                            else:
                                pts = [(mcx, mcy, p[2] if p else 0.0)]
                            retries += 1
                            if retries > a.retries:
                                result = "failed"
                                break
                            self.send(pts)
                        continue
                    log.warn(f"[{now - t0:6.1f}s] Nav2 failed (status {self.goal_status}) in {kind}"
                             + (f" {name}" if name else ""))
                    retries += 1
                    self.cancel(wait=True)
                    if escapes < 3 and self.escape_passage(passages, pts[0], t0):
                        escapes += 1
                        retries -= 1        # once out of the gate the plan can work
                        self.send(pts)
                        continue
                    if retries > a.retries or kind == "align":
                        result = "failed"
                        break
                    if kind == "pass" and len(pts) == 3:
                        pts = pts[1:]       # the pre-entry point may be unreachable
                    self.send(pts)
                now = self.now()
                if kind == "align" and result != "ok":
                    self.cancel(wait=True)
                    entry = plan[si + 1][2][1]
                    if pts[0] != entry:
                        # The lead-in point may be unreachable (trek5 P2: 0.3 m
                        # from the border): line up on the entry instead.
                        log.warn(f"[{now - t0:6.1f}s] passage {name}: lead-in point unreachable: "
                                 f"lining up on the entry")
                        plan[si] = ("align", name, [entry])
                        continue
                    log.warn(f"[{now - t0:6.1f}s] passage {name}: could not line up: Nav2 drives it")
                    plan[si + 1] = ("pass", name, plan[si + 1][2][1:])
                    si += 1
                    continue
                if result in ("ok", "touched"):
                    # Let the goal end before the next one (see cancel()).
                    self.cancel(wait=True)
                    if kind == "align":
                        si += 1
                        continue
                    if kind == "pass":
                        log.info(f"[{now - t0:6.1f}s] passage {name} crossed")
                    si += 1
                    continue
                # A passage not crossed (e.g. the planner went around it) or
                # Nav2 giving up: try the approach again, then drop the passage.
                if kind == "pass":
                    n_try = pass_tries[name] = pass_tries.get(name, 0) + 1
                    if n_try <= a.passage_retries:
                        log.warn(f"[{now - t0:6.1f}s] passage {name} {result}: approach again ({n_try})")
                    else:
                        log.warn(f"[{now - t0:6.1f}s] passage {name} {result}: skipped")
                        si += 1
                    self.cancel(wait=True)
                    continue
                log.error(f"giving up on marker {k}")
                self.cancel()
                return False
            self.cancel(wait=True)
        end = self.now() + a.light_time
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.light(False)
        log.info(f"Route done in {self.now() - t0:.1f} s")
        return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--route", required=True, help="route .yaml from plan_route.py")
    ap.add_argument("--robot-size", type=float, default=0.50)
    ap.add_argument("--touch-margin", type=float, default=0.10,
                    help="overlap with the plate needed before the light (m)")
    ap.add_argument("--light-time", type=float, default=1.0, help="light on time (rule 4.5: <= 2 s after)")
    ap.add_argument("--leg-timeout", type=float, default=180.0)
    ap.add_argument("--retries", type=int, default=4, help="Nav2 failures allowed per stage")
    ap.add_argument("--passage-retries", type=int, default=2,
                    help="new approaches to a passage not crossed before skipping it")
    ap.add_argument("--pass-speed", type=float, default=0.35,
                    help="speed of the straight drive through a passage (m/s)")
    ap.add_argument("--wait-start", action="store_true")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with open(os.path.expanduser(args.route)) as f:
        route = yaml.safe_load(f)
    rclpy.init()
    node = Mission(route, args)
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.cancel()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
