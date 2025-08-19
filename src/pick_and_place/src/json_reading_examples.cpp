#include <memory>
#include <chrono>
#include <fstream>
#include <sstream>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/msg/pose.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

// Your current approach (which is actually good!)
geometry_msgs::msg::Pose pose_from_json_current(const json& j) {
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

// Alternative 1: Using string stream (more explicit)
geometry_msgs::msg::Pose pose_from_json_stringstream(const std::string& filepath) {
  std::ifstream file(filepath);
  if (!file.is_open()) {
    throw std::runtime_error("Could not open file: " + filepath);
  }
  
  std::stringstream buffer;
  buffer << file.rdbuf();
  std::string content = buffer.str();
  
  if (content.empty()) {
    throw std::runtime_error("File is empty: " + filepath);
  }
  
  json j = json::parse(content);
  return pose_from_json_current(j);
}

// Alternative 2: Using json::parse directly with file
geometry_msgs::msg::Pose pose_from_json_parse(const std::string& filepath) {
  std::ifstream file(filepath, std::ios::in); // Remove binary flag
  if (!file.is_open()) {
    throw std::runtime_error("Could not open file: " + filepath);
  }
  
  json j;
  file >> j; // This is what you're doing, but without binary flag
  
  return pose_from_json_current(j);
}

// Alternative 3: More robust error handling
json load_json_file(const std::string& filepath) {
  // Method 1: Try with string stream first
  try {
    std::ifstream file(filepath, std::ios::in);
    if (!file.is_open()) {
      throw std::runtime_error("Could not open file: " + filepath);
    }
    
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();
    
    if (content.empty()) {
      throw std::runtime_error("File is empty: " + filepath);
    }
    
    return json::parse(content);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("json_reader"), "Failed to load JSON: %s", e.what());
    throw;
  }
}

// Alternative 4: Using ROS parameters instead of JSON file
geometry_msgs::msg::Pose pose_from_ros_params(rclcpp::Node* node, const std::string& pose_name) {
  geometry_msgs::msg::Pose pose;
  
  // Read position
  pose.position.x = node->declare_parameter<double>(pose_name + ".x", 0.0);
  pose.position.y = node->declare_parameter<double>(pose_name + ".y", 0.0);
  pose.position.z = node->declare_parameter<double>(pose_name + ".z", 0.0);
  
  // Read orientation (RPY)
  double roll = node->declare_parameter<double>(pose_name + ".roll", 0.0);
  double pitch = node->declare_parameter<double>(pose_name + ".pitch", 0.0);
  double yaw = node->declare_parameter<double>(pose_name + ".yaw", 0.0);
  
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  q.normalize();
  pose.orientation = tf2::toMsg(q);
  
  return pose;
}

// Alternative 5: Using YAML instead of JSON (ROS standard)
// This would require yaml-cpp library
/*
#include <yaml-cpp/yaml.h>

geometry_msgs::msg::Pose pose_from_yaml(const std::string& filepath, const std::string& pose_name) {
  YAML::Node config = YAML::LoadFile(filepath);
  YAML::Node pose_node = config[pose_name];
  
  geometry_msgs::msg::Pose pose;
  pose.position.x = pose_node["x"].as<double>();
  pose.position.y = pose_node["y"].as<double>();
  pose.position.z = pose_node["z"].as<double>();
  
  double roll = pose_node["roll"].as<double>();
  double pitch = pose_node["pitch"].as<double>();
  double yaw = pose_node["yaw"].as<double>();
  
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  q.normalize();
  pose.orientation = tf2::toMsg(q);
  
  return pose;
}
*/

// Debug function to check file contents
void debug_file_contents(const std::string& filepath) {
  std::ifstream file(filepath, std::ios::in);
  if (!file.is_open()) {
    RCLCPP_ERROR(rclcpp::get_logger("debug"), "Could not open file: %s", filepath.c_str());
    return;
  }
  
  std::stringstream buffer;
  buffer << file.rdbuf();
  std::string content = buffer.str();
  
  RCLCPP_INFO(rclcpp::get_logger("debug"), "File size: %zu bytes", content.size());
  RCLCPP_INFO(rclcpp::get_logger("debug"), "File content:\n%s", content.c_str());
  
  if (content.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("debug"), "File is empty!");
  }
}

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("json_reading_examples");
  
  const std::string pkg_share = ament_index_cpp::get_package_share_directory("pick_and_place");
  const std::string json_path = pkg_share + "/config/poses.json";
  
  // Debug the file first
  debug_file_contents(json_path);
  
  try {
    // Your current approach (fixed)
    std::ifstream f(json_path, std::ios::in); // Remove binary flag
    if (!f.is_open()) {
      RCLCPP_FATAL(node->get_logger(), "Could not open file: %s", json_path.c_str());
      return 1;
    }
    
    json poses;
    f >> poses;
    
    // Test reading a pose
    auto pregrasp_pose = pose_from_json_current(poses.at("pregrasp"));
    RCLCPP_INFO(node->get_logger(), "Pregrasp pose: x=%.3f, y=%.3f, z=%.3f", 
                pregrasp_pose.position.x, pregrasp_pose.position.y, pregrasp_pose.position.z);
    
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(), "Error: %s", e.what());
    return 1;
  }
  
  rclcpp::shutdown();
  return 0;
}
