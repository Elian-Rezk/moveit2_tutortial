#include <memory>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <fstream>

using json = nlohmann::json;
geometry_msgs::msg::Pose pose_json(const json& j) {
  geometry_msgs::msg::Pose p;
  p.position.x = j.at("x").get<double>();
  p.position.y = j.at("y").get<double>();
  p.position.z = j.at("z").get<double>();
  tf2::Quaternion q; 
  q.setRPY(j.at("roll").get<double>(), j.at("pitch").get<double>(), j.at("yaw").get<double>());
  q.normalize();
  p.orientation = tf2::toMsg(q);
  return p;
}


int main(int argc, char * argv[])
{
  // Initialize ROS and create the Node
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "hello_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("hello_moveit");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&](){ exec.spin(); });

  //Create MoveGroup Interface
  using moveit::planning_interface::MoveGroupInterface;
  auto arm_group = MoveGroupInterface(node, "panda_arm");
  auto gripper_group = MoveGroupInterface(node, "hand");

  //Create object to pick up
  moveit_msgs::msg::CollisionObject object;
  object.id = "object";
  object.header.frame_id = "world";
  object.primitives.resize(1);
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  object.primitives[0].dimensions = { 0.1, 0.02 };

  geometry_msgs::msg::Pose object_pose;
  object_pose.position.x = 0.5;
  object_pose.position.y = -0.25;
  object_pose.orientation.w = 1.0;
  object.pose = object_pose;

  moveit::planning_interface::PlanningSceneInterface psi;
  psi.applyCollisionObject(object);


  // Read json file for poses
  const std::string pkg_share = ament_index_cpp::get_package_share_directory("pick_and_place");
  const std::string poses_path = pkg_share + "/config/poses.json";

  std::ifstream f(poses_path);

  json poses;
  f >> poses;


  // Set EE link
  arm_group.setEndEffectorLink("panda_link8");

  // Set values for open gripper
  std::map<std::string, double> open_vals{
  {"panda_finger_joint1", 0.06}
  };

  // Open gripper
  gripper_group.setStartStateToCurrentState();
  gripper_group.setJointValueTarget(open_vals);
  moveit::planning_interface::MoveGroupInterface::Plan pregrasp_gripper;
  if (gripper_group.plan(pregrasp_gripper)) {
  auto code = gripper_group.execute(pregrasp_gripper);
  gripper_group.stop();
  gripper_group.clearPoseTargets();
  } else {
  RCLCPP_ERROR(logger, "pregrasp_gripper failed");
  }

  // Pregrasp stage
  auto const pregrasp_pose = pose_json(poses.at("pregrasp"));
  arm_group.setPoseTarget(pregrasp_pose);

  moveit::planning_interface::MoveGroupInterface::Plan pregrasp_plan;
  if (arm_group.plan(pregrasp_plan)) {
  auto code = arm_group.execute(pregrasp_plan);
  arm_group.stop();
  arm_group.clearPoseTargets();
  } else {
  RCLCPP_ERROR(logger, "pregrasp_plan failed");
  }

  // Pick stage (going down)
  auto const grasp_pose   = pose_json(poses.at("grasp"));
  arm_group.setStartStateToCurrentState();
  
  std::vector<geometry_msgs::msg::Pose> wps_down_to_grasp;
  wps_down_to_grasp.push_back(arm_group.getCurrentPose(arm_group.getEndEffectorLink()).pose);
  wps_down_to_grasp.push_back(grasp_pose);

  moveit_msgs::msg::RobotTrajectory traj_down_to_grasp;
  double fraction_down_to_grasp = arm_group.computeCartesianPath(wps_down_to_grasp, 0.01, 0, traj_down_to_grasp);

  if (fraction_down_to_grasp > 0.999) {
  auto code = arm_group.execute(traj_down_to_grasp);
  arm_group.stop();
  arm_group.clearPoseTargets();
  if (code != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "traj_down_to_grasp execute failed (code %d)", (int)code.val);
  }
  } else {
  RCLCPP_ERROR(logger, "traj_down_to_grasp path incomplete (fraction=%.3f). Tweak poses/orientation.", fraction_down_to_grasp);
  }

  // Pick stage (closing gripper)
  std::map<std::string, double> close_vals{
  {"panda_finger_joint1", 0.021},
  {"panda_finger_joint2", 0.021}
  };
  gripper_group.setStartStateToCurrentState();
  gripper_group.setJointValueTarget(close_vals);
  moveit::planning_interface::MoveGroupInterface::Plan grasp_gripper;
  if (gripper_group.plan(grasp_gripper)) {
  auto code = gripper_group.execute(grasp_gripper);
  gripper_group.stop();
  gripper_group.clearPoseTargets();
  } else {
  RCLCPP_ERROR(logger, "grasp_gripper failed");
  }

  // Attaching object
  arm_group.attachObject ("object", "panda_link8");
  rclcpp::sleep_for(std::chrono::milliseconds(200));

  // Pick Stage (lifting up)
  auto const lift_pose    = pose_json(poses.at("lift"));
  arm_group.setStartStateToCurrentState();

  std::vector<geometry_msgs::msg::Pose> wps_lift;
  wps_lift.push_back(arm_group.getCurrentPose(arm_group.getEndEffectorLink()).pose);
  wps_lift.push_back(lift_pose);

  moveit_msgs::msg::RobotTrajectory traj_lift;
  double fraction_lift = arm_group.computeCartesianPath(wps_lift, 0.01, 0, traj_lift);

  if (fraction_lift > 0.999) {
  auto code = arm_group.execute(traj_lift);
  arm_group.stop();
  arm_group.clearPoseTargets();
  if (code != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "traj_lift execute failed (code %d)", (int)code.val);
  }
  } else {
  RCLCPP_ERROR(logger, "traj_lift path incomplete (fraction=%.3f). Tweak poses/orientation.", fraction_lift);
  }

  arm_group.setStartStateToCurrentState();

  // Preplace stage
  auto const preplace_pose= pose_json(poses.at("preplace"));
  arm_group.setPoseTarget(preplace_pose);

  moveit::planning_interface::MoveGroupInterface::Plan preplace_plan;
  if (arm_group.plan(preplace_plan)) {
  auto code = arm_group.execute(preplace_plan);
  arm_group.stop();
  arm_group.clearPoseTargets();
  } else {
  RCLCPP_ERROR(logger, "preplace_plan failed");
  }

  arm_group.setStartStateToCurrentState();

  // Placing stage (going down)
  auto const place_pose = pose_json(poses.at("place"));
  arm_group.setStartStateToCurrentState();

  
  std::vector<geometry_msgs::msg::Pose> wps_down_to_place;
  wps_down_to_place.push_back(arm_group.getCurrentPose(arm_group.getEndEffectorLink()).pose);
  wps_down_to_place.push_back(place_pose);

  moveit_msgs::msg::RobotTrajectory traj_down_to_place;
  double fraction_down_to_place = arm_group.computeCartesianPath(wps_down_to_place, 0.01, 0, traj_down_to_place);

  if (fraction_down_to_place > 0.999) {
  auto code = arm_group.execute(traj_down_to_place);
  arm_group.stop();
  arm_group.clearPoseTargets();
  if (code != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "traj_down_to_place execute failed (code %d)", (int)code.val);
  }
  } else {
  RCLCPP_ERROR(logger, "traj_down_to_place path incomplete (fraction=%.3f). Tweak poses/orientation.", fraction_down_to_place);
  }

  // Detaching object
  arm_group.setStartStateToCurrentState();
  group.detachObject ("object");
  rclcpp::sleep_for(std::chrono::milliseconds(200));

  // Opening gripper
  gripper_group.setStartStateToCurrentState();
  gripper_group.setJointValueTarget(open_vals);


  // Retreat stage (going up)
  auto const retreat_up_pose = pose_json(poses.at("retreat_up"));
  arm_group.setStartStateToCurrentState();

  
  std::vector<geometry_msgs::msg::Pose> wps_retreat;
  wps_retreat.push_back(arm_group.getCurrentPose(arm_group.getEndEffectorLink()).pose);
  wps_retreat.push_back(retreat_up_pose);

  moveit_msgs::msg::RobotTrajectory traj_retreat;
  double fraction_retreat = arm_group.computeCartesianPath(wps_retreat, 0.01, 0, traj_retreat);

  if (fraction_retreat > 0.999) {
  auto code = arm_group.execute(traj_retreat);
  arm_group.stop();
  arm_group.clearPoseTargets();
  if (code != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "traj_retreat execute failed (code %d)", (int)code.val);
  }
  } else {
  RCLCPP_ERROR(logger, "traj_retreat path incomplete (fraction=%.3f). Tweak poses/orientation.", fraction_retreat);
  }

  // Retreat stage
  auto const retreat_pose = pose_json(poses.at("retreat"));
  arm_group.setPoseTarget(retreat_pose);

  moveit::planning_interface::MoveGroupInterface::Plan retreat_plan;
  if (arm_group.plan(retreat_plan)) {
  auto code = arm_group.execute(retreat_plan);
  arm_group.stop();
  arm_group.clearPoseTargets();
  } else {
  RCLCPP_ERROR(logger, "retreat_plan failed");
  }

  // Shutdown ROS
  rclcpp::shutdown();
  spinner.join();
  return 0;
}