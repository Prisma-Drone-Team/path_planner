#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


#include "planner.h"
#include <memory>
#include <vector>

class PathPlannerNode : public rclcpp::Node {
public:
    PathPlannerNode();

private:
    // ROS 2 subscribers
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
    rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr teleop_active_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr path_mode_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr cover_area_sub_;

    // ROS 2 publishers
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr raw_path_pub_;        // NEW: Raw RRT path without optimization
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr optimized_path_pub_;  // NEW: Optimized path before resampling
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr safe_cover_path_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr collision_marker_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _debug_publisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr local_planner_enable_pub_;

    // Timer for status publishing
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::TimerBase::SharedPtr collision_check_timer_;
    rclcpp::TimerBase::SharedPtr background_replan_timer_;
    rclcpp::TimerBase::SharedPtr replan_timer_;

    // Path planner instance
    std::unique_ptr<PATH_PLANNER> planner_;

    // Current state
    geometry_msgs::msg::Pose current_pose_;
    geometry_msgs::msg::Pose current_goal_;
    geometry_msgs::msg::Pose collision_position_;  // Position where collision was detected for replan start
    std::vector<POSE> current_path_;
    bool odometry_received_;
    bool octomap_received_;
    bool path_being_executed_;
    bool teleop_active_;           // Track if teleop mode is active
    std::string planner_status_;
    int current_replan_attempts_;  // Counter for current goal replan attempts

    // Parameters
    std::string path_topic_;
    std::string raw_path_topic_;        // NEW: Topic for raw RRT path
    std::string optimized_path_topic_;  // NEW: Topic for optimized path
    std::string status_topic_;
    std::string collision_marker_topic_;
    std::string goal_topic_;
    std::string odometry_topic_;
    std::string octomap_topic_;
    std::string initialpose_topic_;
    std::string current_path_mode_;    

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    geometry_msgs::msg::PoseStamped pending_goal_;
    bool goal_pending_ = false;
    bool path_mode_pending_ = false;
    
    double planning_timeout_;
    double robot_radius_;
    double safety_margin_;
    double rrt_range_;
    double optimization_delta_;
    int max_replan_attempts_;
    double workspace_x_min_, workspace_x_max_;
    double workspace_y_min_, workspace_y_max_;
    double workspace_z_min_, workspace_z_max_;
    double collision_check_rate_;
    double collision_check_step_;
    double collision_lookahead_distance_;
    bool verbose_planning_;
    bool enable_visualization_;
    bool enable_collision_checking_;
    bool enable_online_collision_checking_;
    bool use_local_planner_;
    std::string reference_frame_, visualization_frame_;
    double zone_length_; 
    double zone_width_;  
    double zone_columns_; 
    bool verse_;  
    double radius_loiter_;
    int segment_loiter_;  
    int coverage_replan_attempts_ = 0;
    int max_coverage_replan_attempts_ = 0;
    int max_coverage_replan_attempts_base_ = 3;

    // Octomap storage
    std::shared_ptr<octomap::OcTree> octomap_;

    std::vector<POSE> bustrofedon_vertices_;
    size_t current_subgoal_idx_ = 0;
    bool coverage_active_ = false;
    
    // Background replanning for collision avoidance
    std::vector<POSE> backup_current_path_;
    geometry_msgs::msg::Pose backup_current_goal_;
    std::string backup_current_mode_;

    // Callback functions
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void octomap_callback(const octomap_msgs::msg::Octomap::SharedPtr msg);
    void initialpose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void teleop_active_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void path_mode_callback(const std_msgs::msg::String::SharedPtr msg);
    void cover_area_callback(const geometry_msgs::msg::Point::SharedPtr msg);
    void status_timer_callback();
    void collision_check_timer_callback();
    void try_plan_path();

    nav_msgs::msg::Path generate_circle_path(const POSE& center, double radius, int n_points);
    nav_msgs::msg::Path generate_boustrophedon_path(const POSE& start_pose, double length, double width,int n_passes);
    std::vector<POSE> nudge_and_filter_path(const std::vector<geometry_msgs::msg::PoseStamped>& input_path, PATH_PLANNER* planner, double max_nudge = 0.5, double step = 0.05);
    POSE adjust_pose_to_valid(const POSE& input_pose, PATH_PLANNER* planner, double x_min, double x_max, double y_min, double y_max, double z_min, double z_max, double max_nudge = 0.5, double step = 0.05);
    bool is_segment_valid(const POSE& a, const POSE& b, PATH_PLANNER* planner, double step);
    void insert_safe_segment(const POSE& a, const POSE& b, PATH_PLANNER* planner, std::vector<POSE>& path, double step, int depth, int max_depth = 10);
    bool is_position_in_unknown_area(double x, double y, double z);
    void plan_segment_to_next_vertex();
    int calculate_adaptive_coverage_columns(double zone_width, double zone_length);

    
    // Helper functions
    void plan_path_to_goal(const geometry_msgs::msg::Pose& goal_pose);
    nav_msgs::msg::Path poses_to_path(const std::vector<POSE>& poses);
    POSE geometry_pose_to_planner_pose(const geometry_msgs::msg::Pose& pose);
    void declare_parameters();
    void publish_collision_marker(const geometry_msgs::msg::Point& point, bool is_collision);
    bool check_path_validity(const std::vector<POSE>& path, int start_idx = 0);
    bool check_path_validity_from_current_position(const std::vector<POSE>& path, int closest_waypoint_idx);
    bool check_path_validity_from_current_position_optimized(const std::vector<POSE>& path, int start_idx);
    bool check_path_validity_from_current_position_optimized_with_details(const std::vector<POSE>& path, int start_idx, int& collision_waypoint_idx);
    void handle_collision_with_continued_tracking(int current_waypoint_idx, int collision_waypoint_idx);
    void execute_background_replan(const geometry_msgs::msg::Pose& replan_start_pose);
    void clear_navigation_state();
    int find_closest_waypoint_index();
    void request_replan();
    
    // Landing-specific collision checking functions
    bool is_vertical_landing_movement(const POSE& current_wp, const POSE& next_wp);
    bool check_landing_zone_safety(double x, double y, double z);
};
