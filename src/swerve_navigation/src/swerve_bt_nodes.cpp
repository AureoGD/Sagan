// Sagan's behaviour-tree nodes, loaded by bt_navigator (plugin_lib_names).
//
// The trees replan every second but keep driving on the last good path when
// a replan fails. In a 0.60 m channel the planner sees the robot centre as
// free only within a few cm of the middle, so a replan from slightly
// off-centre fails ("Starting point in lethal space"); stopping there left
// the robot stuck inside. Humble's planner nodes empty their output path on
// failure, so the planner writes {new_path} and CopyPath moves it to {path}
// only after a success; PathUsable decides whether the old {path} may still
// be followed.

#include <cmath>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace swerve_navigation
{

// CopyPath: output_path = input_path. FAILURE if the input is empty.
class CopyPath : public BT::SyncActionNode
{
public:
  CopyPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path", "Path to copy"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path", "Copy")};
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("input_path", path) || path.poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    setOutput("output_path", path);
    return BT::NodeStatus::SUCCESS;
  }
};

// PathUsable: SUCCESS if the path is not empty and ends within `tolerance`
// of the current goal (the last of `goals`, else `goal`): a path of an
// earlier goal is not reused.
class PathUsable : public BT::ConditionNode
{
public:
  PathUsable(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path to check"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals", "Goals (through poses)"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Goal (to pose)"),
      BT::InputPort<double>("tolerance", 0.5, "Max distance path end - goal (m)")};
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PoseStamped goal;
    std::vector<geometry_msgs::msg::PoseStamped> goals;
    if (getInput("goals", goals) && !goals.empty()) {
      goal = goals.back();
    } else if (!getInput("goal", goal)) {
      return BT::NodeStatus::FAILURE;
    }
    double tolerance = 0.5;
    getInput("tolerance", tolerance);
    const auto & end = path.poses.back().pose.position;
    const double d = std::hypot(end.x - goal.pose.position.x, end.y - goal.pose.position.y);
    return d <= tolerance ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

}  // namespace swerve_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<swerve_navigation::CopyPath>("CopyPath");
  factory.registerNodeType<swerve_navigation::PathUsable>("PathUsable");
}
