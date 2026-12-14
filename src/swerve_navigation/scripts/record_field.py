#!/usr/bin/env python3
"""Records the Trekking field (markers and optional passages) in the map
frame while mapping, for plan_route.py.

  ros2 run swerve_navigation record_field.py ~/maps/arena_field.yaml

Commands (type and press Enter):
  m <k>              marker k (1-4) = where the robot is now (drive it onto
                     the plate centre first; marker 1 is the start)
  c <k>              marker k has a cone on its centre (rule 3.5)
  p <name> <mult>    passage: then click both ends of its line in RViz with
                     "Publish Point" (e.g. p P1 0.85)
  d <name>           delete a passage
  z                  clear zone: click two opposite corners of the area a
                     moving obstacle uses; its traces are removed from the
                     map Nav2 plans on (plan_route.py)
  dz                 delete all clear zones
  l                  list
  w                  write the file and quit
  q                  quit without writing

In simulation the true field of a Trekking world can be copied instead:
  ros2 run swerve_navigation record_field.py out.yaml --from-course trek1
(valid when the mapping run started on marker 1, as the rules say).
"""
import math
import os
import sys
import threading

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


def write_field(path, markers, passages, source, zones=()):
    data = {
        "source": source,
        "markers": [{"id": k, "x": round(m["x"], 3), "y": round(m["y"], 3),
                     "cone": bool(m.get("cone", False))} for k, m in sorted(markers.items())],
        "passages": [{"name": n, "p1": [round(v, 3) for v in p["p1"]],
                      "p2": [round(v, 3) for v in p["p2"]], "multiplier": p["multiplier"]}
                     for n, p in passages.items()],
        "clear_zones": [[round(float(v), 3) for v in z] for z in zones],
    }
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as f:
        f.write("# Trekking field in the map frame (record_field.py): input of plan_route.py\n")
        yaml.safe_dump(data, f, sort_keys=False)
    print(f"wrote {path}: {len(markers)} markers, {len(passages)} passages")


def from_course(path, course):
    if not course.endswith(".yaml"):
        course = os.path.join(get_package_share_directory("swerve_description"), "models",
                              "trek", course + ".yaml")
    with open(course) as f:
        c = yaml.safe_load(f)
    markers = {m["id"]: m for m in c["markers"]}
    passages = {p["name"]: p for p in c["passages"]}
    # Regions of the moving obstacles, grown by their radius.
    zones = [[mv["region"][0] - mv["radius"], mv["region"][1] - mv["radius"],
              mv["region"][2] + mv["radius"], mv["region"][3] + mv["radius"]]
             for mv in c.get("movers", [])]
    write_field(path, markers, passages, f"simulation ground truth: {os.path.basename(course)}", zones)


class Recorder(Node):
    def __init__(self):
        super().__init__("record_field")
        self.buf = Buffer()
        self.tf = TransformListener(self.buf, self)
        self.clicks = []
        self.create_subscription(PointStamped, "/clicked_point",
                                 lambda m: self.clicks.append((m.point.x, m.point.y)), 10)

    def robot_pose(self):
        t = self.buf.lookup_transform("map", "base_link", rclpy.time.Time())
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw


def interactive(path):
    rclpy.init()
    node = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    markers, passages, zones = {}, {}, []
    if os.path.exists(path):
        with open(path) as f:
            old = yaml.safe_load(f) or {}
        markers = {m["id"]: m for m in old.get("markers", [])}
        passages = {p["name"]: p for p in old.get("passages", [])}
        zones = list(old.get("clear_zones", []))
        print(f"loaded {path}")
    print(__doc__.split("Commands")[1].split("In simulation")[0])
    try:
        while True:
            try:
                cmd = input("> ").split()
            except EOFError:
                break
            if not cmd:
                continue
            try:
                if cmd[0] == "m":
                    k = int(cmd[1])
                    x, y, _ = node.robot_pose()
                    markers[k] = {"x": x, "y": y, "cone": markers.get(k, {}).get("cone", False)}
                    print(f"marker {k}: ({x:.2f}, {y:.2f})")
                elif cmd[0] == "c":
                    k = int(cmd[1])
                    markers[k]["cone"] = not markers[k].get("cone", False)
                    print(f"marker {k} cone: {markers[k]['cone']}")
                elif cmd[0] == "p":
                    name, mult = cmd[1], float(cmd[2])
                    node.clicks.clear()
                    print("click both ends of the line in RViz (Publish Point)...")
                    while len(node.clicks) < 2:
                        threading.Event().wait(0.1)
                    p1, p2 = node.clicks[:2]
                    w = math.dist(p1, p2)
                    passages[name] = {"p1": list(p1), "p2": list(p2), "multiplier": mult}
                    print(f"passage {name} x{mult}: line {w:.2f} m"
                          + ("  (WARNING: rule 3.12 says >= 0.60 m)" if w < 0.6 else ""))
                elif cmd[0] == "d":
                    passages.pop(cmd[1], None)
                elif cmd[0] == "z":
                    node.clicks.clear()
                    print("click two opposite corners in RViz (Publish Point)...")
                    while len(node.clicks) < 2:
                        threading.Event().wait(0.1)
                    (x0, y0), (x1, y1) = node.clicks[:2]
                    zones.append([min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)])
                    print(f"clear zone {zones[-1]}")
                elif cmd[0] == "dz":
                    zones.clear()
                elif cmd[0] == "l":
                    for k, m in sorted(markers.items()):
                        print(f"  marker {k}: ({m['x']:.2f}, {m['y']:.2f}) cone={m.get('cone', False)}")
                    for n, p in passages.items():
                        print(f"  passage {n}: {p['p1']} - {p['p2']} x{p['multiplier']}")
                    for z in zones:
                        print(f"  clear zone {z}")
                elif cmd[0] == "w":
                    missing = [k for k in (1, 2, 3, 4) if k not in markers]
                    if missing:
                        print(f"missing markers {missing}: record them first")
                        continue
                    write_field(path, markers, passages, "recorded", zones)
                    break
                elif cmd[0] == "q":
                    break
                else:
                    print("unknown command")
            except Exception as e:  # keep the session alive on a typo or missing TF
                print(f"error: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if not args:
        print(__doc__)
        return 1
    if "--from-course" in args:
        i = args.index("--from-course")
        from_course(args[0], args[i + 1])
        return 0
    interactive(os.path.expanduser(args[0]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
