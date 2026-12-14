#!/usr/bin/env python3
"""Saves the map being built (navigation.launch.py, mode:=mapping) in two forms:

  <prefix>.yaml + .pgm         occupancy grid: route planning (plan_route.py),
                               RViz, the Nav2 static layer
  <prefix>.posegraph + .data   slam_toolbox pose graph: localization
                               (navigation.launch.py mode:=localization map:=<prefix>)

  ros2 run swerve_navigation save_map.py ~/maps/arena
"""
import os
import subprocess
import sys

import rclpy
from rclpy.node import Node
from slam_toolbox.srv import SerializePoseGraph


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 1:
        print(__doc__)
        return 1
    prefix = os.path.abspath(os.path.expanduser(args[0]))
    for ext in (".yaml", ".pgm", ".posegraph", ".data"):
        if prefix.endswith(ext):
            prefix = prefix[: -len(ext)]
    os.makedirs(os.path.dirname(prefix), exist_ok=True)

    rclpy.init()
    node = Node("save_map")
    ok = True
    try:
        client = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        if not client.wait_for_service(timeout_sec=10.0):
            node.get_logger().error("slam_toolbox is not running (/slam_toolbox/serialize_map)")
            return 1
        req = SerializePoseGraph.Request()
        req.filename = prefix
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=60.0)
        if not fut.done() or fut.result().result != SerializePoseGraph.Response.RESULT_SUCCESS:
            node.get_logger().error("pose graph not saved")
            ok = False
        else:
            print(f"pose graph: {prefix}.posegraph, {prefix}.data")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    # Occupancy grid from /map (trinary: free, occupied, unknown).
    cmd = ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", prefix,
           "--ros-args", "-p", "save_map_timeout:=10.0"]
    if subprocess.run(cmd).returncode != 0 or not os.path.exists(prefix + ".yaml"):
        print("occupancy grid not saved", file=sys.stderr)
        ok = False
    else:
        print(f"occupancy grid: {prefix}.yaml, {prefix}.pgm")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
