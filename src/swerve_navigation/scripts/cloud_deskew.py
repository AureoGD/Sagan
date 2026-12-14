#!/usr/bin/env python3
"""Removes the motion distortion of the L1 cloud.

The L1 builds each cloud over 0.1 s while the robot moves; every point is
measured from where the lidar was at that moment (the per-point `time`
field, seconds after the cloud stamp). Read as if all were taken at the
stamp, a turning robot smears walls by several degrees, which spoils scan
matching (SLAM) and the costmaps. This node moves every point to the lidar
pose at the cloud stamp, using odom -> base_link (the EKF) at the start and
the end of the cloud, interpolated per point. Planar motion (x, y, yaw).
The poses come from the EKF odometry topic (a short history, interpolated);
TF is only used once, for the lidar mounting (base_link -> lidar).

Levelling (parameter level, off by default; navigation.launch.py level:=true):
on rough ground the chassis pitches and rolls (up to 8 deg on the trek2
grass), and the EKF is planar, so a tilted cloud puts the floor 0.5 m "up"
at 4 m: phantom walls in the scan, the costmaps and the SLAM map. The tilt
of base_link is estimated from the lidar IMU (complementary filter: gyro,
corrected towards the accelerometer's gravity direction, less the robot's
own acceleration from the EKF, with time constant level_tau) and every
cloud is rotated to level at its middle time. Tilts under
level_deadband_deg are ignored: on a flat floor the estimate errs by up to
~2 deg while turning, which would only add error (navigation on trek1 was
slower with levelling on, so it is off by default).

in:  cloud_in  (sensor_msgs/PointCloud2 with x, y, z, time fields)
     odom      (nav_msgs/Odometry, the EKF: /odometry/filtered)
     imu       (sensor_msgs/Imu, the lidar IMU: angular velocity and
                linear acceleration, for the levelling)
out: cloud_out (same layout, frame and stamp, points corrected)
"""
import bisect
import collections
import math

import numpy as np
import rclpy
import rclpy.executors
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import Imu, PointCloud2
import tf2_ros

_TYPES = {7: np.float32, 8: np.float64}  # PointField FLOAT32, FLOAT64


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CloudDeskew(Node):
    def __init__(self):
        super().__init__("cloud_deskew")
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.max_extrapolation = self.declare_parameter("max_extrapolation", 0.2).value  # s
        self.buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self.listener = tf2_ros.TransformListener(self.buffer, self, spin_thread=True)
        self.extrinsic = {}  # lidar frame -> (R, t) in base_link
        # Pose history: time, x, y, yaw (unwrapped), body vx, vy, wz.
        self.history = collections.deque(maxlen=200)
        self.pub = self.create_publisher(PointCloud2, "cloud_out", 5)
        self.create_subscription(Odometry, "odom", self.on_odom, 50)
        self.create_subscription(PointCloud2, "cloud_in", self.on_cloud, 5)
        self.warned = False
        # Levelling: unit "up" vector (gravity reaction) in base_link.
        self.level = self.declare_parameter("level", False).value
        self.level_tau = self.declare_parameter("level_tau", 1.0).value   # s
        self.level_deadband = math.radians(
            self.declare_parameter("level_deadband_deg", 1.5).value)
        self.up = None
        self.up_time = None
        self.up_history = collections.deque(maxlen=400)   # (t, up)
        # Estimated roll (x) and pitch (y) of base_link, rad, for checking.
        self.tilt_pub = self.create_publisher(Vector3Stamped, "~/tilt", 10)
        if self.level:
            self.create_subscription(Imu, "imu", self.on_imu, 200)

    def on_imu(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        try:
            self.lidar_extrinsic(msg.header.frame_id)
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException):
            return
        Rbi, ti = self.lidar_extrinsic(msg.header.frame_id)
        w = Rbi @ np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = Rbi @ np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                            msg.linear_acceleration.z])
        # The accelerometer also feels the robot's own acceleration (4-5 deg of
        # false tilt at 0.8 m/s^2): subtract it, from the EKF velocities, with
        # the centripetal and tangential terms at the IMU's offset.
        a = a - self.body_accel(t, ti)
        na = np.linalg.norm(a)
        if na < 1e-3:
            return
        if self.up is None:
            self.up = a / na
            self.acc_lp = a
        else:
            dt = min(max(t - self.up_time, 0.0), 0.1)
            # A direction fixed in the world, seen from the turning body.
            self.up = self.up - dt * np.cross(w, self.up)
            # Towards the measured gravity. The accelerometer shakes by
            # several m/s^2 when the wheels scrub (turning on the spot):
            # samples far from 1 g are skipped, the rest low-passed (0.1 s).
            if abs(na - 9.81) < 2.0:
                self.acc_lp = self.acc_lp + min(dt / 0.1, 1.0) * (a - self.acc_lp)
                alpha = dt / self.level_tau
                self.up = self.up + alpha * (self.acc_lp / np.linalg.norm(self.acc_lp) - self.up)
            self.up /= np.linalg.norm(self.up)
        self.up_time = t
        self.up_history.append((t, self.up.copy()))
        if self.tilt_pub.get_subscription_count():
            u = self.up
            v = Vector3Stamped()
            v.header.stamp = msg.header.stamp
            v.header.frame_id = self.base_frame
            v.vector.x = math.atan2(u[1], u[2])                       # roll
            v.vector.y = math.atan2(-u[0], math.hypot(u[1], u[2]))    # pitch
            self.tilt_pub.publish(v)

    def body_accel(self, t, r):
        """Acceleration (base frame) of the point r of base_link, from the
        odometry velocities over the last ~0.1 s; zeros without odometry."""
        h = self.history
        if len(h) < 2 or t - h[-1][0] > 0.2:
            return np.zeros(3)
        new = h[-1]
        old = next((e for e in reversed(h) if new[0] - e[0] >= 0.1), h[0])
        dt = new[0] - old[0]
        if dt < 1e-3:
            return np.zeros(3)
        vx, vy, wz = new[4], new[5], new[6]
        ax = (vx - old[4]) / dt - wz * vy
        ay = (vy - old[5]) / dt + wz * vx
        dw = (wz - old[6]) / dt
        return np.array([ax - wz * wz * r[0] - dw * r[1],
                         ay - wz * wz * r[1] + dw * r[0], 0.0])

    def level_rotation(self, t):
        """Rotation taking base_link vectors at time t to a level frame
        (same heading), or None without IMU data near t."""
        h = self.up_history
        if not h or abs(t - h[-1][0]) > 0.5:
            return None
        i = bisect.bisect_left([e[0] for e in h], t)
        u = h[min(i, len(h) - 1)][1]
        z = np.array([0.0, 0.0, 1.0])
        axis = np.cross(u, z)
        sn = np.linalg.norm(axis)
        # Deadband: on a flat floor the estimate wanders by about a degree;
        # rotating by that would only add error. Larger tilts are corrected
        # less the deadband.
        ang = math.atan2(sn, float(u @ z)) - self.level_deadband
        if ang <= 0.0 or sn < 1e-9:
            return np.eye(3)
        sn, cs = math.sin(ang), math.cos(ang)
        k = axis / sn
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        return np.eye(3) + sn * K + (1 - cs) * (K @ K)

    def on_odom(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        yaw = _yaw(msg.pose.pose.orientation)
        if self.history:
            if t <= self.history[-1][0]:
                return
            prev = self.history[-1][3]
            yaw = prev + math.atan2(math.sin(yaw - prev), math.cos(yaw - prev))
        v = msg.twist.twist
        self.history.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                             v.linear.x, v.linear.y, v.angular.z))

    def base_pose(self, t):
        """Pose (x, y, yaw) of base_link in odom at time t (s)."""
        h = self.history
        if not h or t < h[0][0]:
            raise LookupError("no odometry that old")
        if t >= h[-1][0]:
            dt = t - h[-1][0]
            if dt > self.max_extrapolation:
                raise LookupError("odometry %.2f s old" % dt)
            _, x, y, a, vx, vy, wz = h[-1]
            c, s = math.cos(a), math.sin(a)
            return x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, a + wz * dt
        i = bisect.bisect_right([e[0] for e in h], t)
        (t0, x0, y0, a0, *_), (t1, x1, y1, a1, *_) = h[i - 1], h[i]
        f = (t - t0) / (t1 - t0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * (a1 - a0)

    def lidar_extrinsic(self, frame):
        if frame not in self.extrinsic:
            tf = self.buffer.lookup_transform(self.base_frame, frame, Time(),
                                              timeout=Duration(seconds=1.0))
            t = tf.transform
            self.extrinsic[frame] = (
                _quat_matrix(t.rotation),
                np.array([t.translation.x, t.translation.y, t.translation.z]))
        return self.extrinsic[frame]

    def on_cloud(self, msg):
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields for k in ("x", "y", "z", "time")) or msg.width * msg.height == 0:
            if not self.warned:
                self.get_logger().warn("cloud without x, y, z, time: passed through unchanged")
                self.warned = True
            self.pub.publish(msg)
            return
        n = msg.width * msg.height
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)

        def column(name):
            f = fields[name]
            dt = np.dtype(_TYPES[f.datatype]).newbyteorder('>' if msg.is_bigendian else '<')
            return raw[:, f.offset:f.offset + dt.itemsize].copy().view(dt).reshape(n)

        times = column("time").astype(np.float64)
        span = float(times.max()) if n else 0.0
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        try:
            R, t = self.lidar_extrinsic(msg.header.frame_id)
            x0, y0, a0 = self.base_pose(stamp)
            x1, y1, a1 = self.base_pose(stamp + span)
        except (LookupError, tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException) as e:
            self.get_logger().warn(f"no odometry for the cloud ({e}); passed through",
                                   throttle_duration_sec=5.0)
            self.pub.publish(msg)
            return

        # Motion over the cloud, in the base frame at the stamp.
        c, s = math.cos(a0), math.sin(a0)
        dx = c * (x1 - x0) + s * (y1 - y0)
        dy = -s * (x1 - x0) + c * (y1 - y0)
        da = a1 - a0  # unwrapped
        f = times / span if span > 1e-6 else np.zeros(n)

        p = np.stack([column("x"), column("y"), column("z")], axis=1).astype(np.float64)
        pb = p @ R.T + t                       # in base_link at the point's time
        ca, sa = np.cos(f * da), np.sin(f * da)
        pb0 = np.empty_like(pb)                # in base_link at the stamp
        pb0[:, 0] = ca * pb[:, 0] - sa * pb[:, 1] + f * dx
        pb0[:, 1] = sa * pb[:, 0] + ca * pb[:, 1] + f * dy
        pb0[:, 2] = pb[:, 2]
        if self.level:
            L = self.level_rotation(stamp + span / 2)
            if L is not None:
                pb0 = pb0 @ L.T                # level (about the base_link origin)
        pl = (pb0 - t) @ R                     # back to the lidar frame

        out = bytearray(msg.data)
        view = np.frombuffer(out, dtype=np.uint8).reshape(n, msg.point_step)
        for i, name in enumerate(("x", "y", "z")):
            fd = fields[name]
            dt = np.dtype(_TYPES[fd.datatype]).newbyteorder('>' if msg.is_bigendian else '<')
            view[:, fd.offset:fd.offset + dt.itemsize] = (
                pl[:, i].astype(dt).view(np.uint8).reshape(n, dt.itemsize))
        msg.data = bytes(out)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CloudDeskew()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:
        if rclpy.ok():
            raise  # a real error; after Ctrl+C a publish can fail on the dead context
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
