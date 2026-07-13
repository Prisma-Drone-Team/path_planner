#include "path_planner_node.h"
#include <iostream>
#include <cmath>

PathPlannerNode::PathPlannerNode() 
    : Node("path_planner_node"), 
      odometry_received_(false), 
      octomap_received_(false),
      path_being_executed_(false),
      teleop_active_(false),
      planner_status_("IDLE"),
      current_replan_attempts_(0) {
    
    // Declare parameters
    declare_parameters();

    // Get parameters
    path_topic_ = this->get_parameter("path_topic").as_string();
    raw_path_topic_ = this->get_parameter("raw_path_topic").as_string();
    optimized_path_topic_ = this->get_parameter("optimized_path_topic").as_string();
    status_topic_ = this->get_parameter("status_topic").as_string();
    collision_marker_topic_ = this->get_parameter("collision_marker_topic").as_string();
    goal_topic_ = this->get_parameter("goal_topic").as_string();
    odometry_topic_ = this->get_parameter("odometry_topic").as_string();
    octomap_topic_ = this->get_parameter("octomap_topic").as_string();
    initialpose_topic_ = this->get_parameter("initialpose_topic").as_string();
    
    planning_timeout_ = this->get_parameter("planning_timeout").as_double();
    robot_radius_ = this->get_parameter("robot_radius").as_double();
    safety_margin_ = this->get_parameter("safety_margin").as_double();
    rrt_range_ = this->get_parameter("rrt_range").as_double();
    optimization_delta_ = this->get_parameter("optimization_delta").as_double();
    max_replan_attempts_ = this->get_parameter("max_replan_attempts").as_int();
    current_replan_attempts_ = 0;
    workspace_x_min_ = this->get_parameter("workspace_x_min").as_double();
    workspace_x_max_ = this->get_parameter("workspace_x_max").as_double();
    workspace_y_min_ = this->get_parameter("workspace_y_min").as_double();
    workspace_y_max_ = this->get_parameter("workspace_y_max").as_double();
    workspace_z_min_ = this->get_parameter("workspace_z_min").as_double();
    workspace_z_max_ = this->get_parameter("workspace_z_max").as_double();
    collision_check_rate_ = this->get_parameter("collision_check_rate").as_double();
    collision_check_step_ = this->get_parameter("collision_check_step").as_double();
    collision_lookahead_distance_ = this->get_parameter("collision_lookahead_distance").as_double();
    verbose_planning_ = this->get_parameter("verbose_planning").as_bool();
    enable_visualization_ = this->get_parameter("enable_visualization").as_bool();
    enable_collision_checking_ = this->get_parameter("enable_collision_checking").as_bool();
    enable_online_collision_checking_ = this->get_parameter("enable_online_collision_checking").as_bool();
    use_local_planner_ = this->get_parameter("use_local_planner").as_bool();
    reference_frame_ = this->get_parameter("reference_frame").as_string();
    visualization_frame_ = this->get_parameter("visualization_frame").as_string();
    zone_length_ = this->get_parameter("length").as_double();
    zone_width_ = this->get_parameter("width").as_double();
    zone_columns_ = this->get_parameter("columns").as_double();
    verse_ = this->get_parameter("verse").as_bool();
    radius_loiter_ = this->get_parameter("radius_loiter").as_double();
    segment_loiter_ = this->get_parameter("segment_loiter").as_int();
    max_coverage_replan_attempts_base_ = this->get_parameter("max_coverage_replan_attempts").as_int();

    RCLCPP_INFO(get_logger(), "Path planner initialized with:");
    RCLCPP_INFO(get_logger(), "  path_topic: %s", path_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  raw_path_topic: %s", raw_path_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  optimized_path_topic: %s", optimized_path_topic_.c_str());
    RCLCPP_INFO(get_logger(), "  planning_timeout: %.2f s", planning_timeout_);
    RCLCPP_INFO(get_logger(), "  robot_radius: %.3f m", robot_radius_);
    RCLCPP_INFO(get_logger(), "  safety_margin: %.3f m", safety_margin_);
    RCLCPP_INFO(get_logger(), "  effective_radius: %.3f m", robot_radius_ + safety_margin_);
    RCLCPP_INFO(get_logger(), "  workspace: [%.1f,%.1f] x [%.1f,%.1f] x [%.1f,%.1f]", 
                workspace_x_min_, workspace_x_max_, 
                workspace_y_min_, workspace_y_max_, 
                workspace_z_min_, workspace_z_max_);

    // Initialize path planner
    planner_ = std::make_unique<PATH_PLANNER>();
    
    // Set robot geometry (sphere) with safety margin included
    double effective_radius = robot_radius_ + safety_margin_;
    planner_->set_robot_geometry(static_cast<float>(effective_radius));
    
    // Set RRT range for path resolution
    planner_->set_rrt_range(rrt_range_);
    
    // Set optimization delta for less aggressive optimization
    planner_->set_optimization_delta(optimization_delta_);
    
    // Set verbose if enabled
    planner_->set_verbose(verbose_planning_ ? 1 : 0);    // Initialize workspace bounds
    double x_bounds[2] = {workspace_x_min_, workspace_x_max_};
    double y_bounds[2] = {workspace_y_min_, workspace_y_max_};
    double z_bounds[2] = {workspace_z_min_, workspace_z_max_};
    planner_->init(x_bounds, y_bounds, z_bounds);

    // Initialize publishers
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(path_topic_, 10);
    raw_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(raw_path_topic_, 10);
    optimized_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(optimized_path_topic_, 10);
    status_pub_ = this->create_publisher<std_msgs::msg::String>(status_topic_, 10);
    _debug_publisher = this->create_publisher<std_msgs::msg::String>("/traj_interp/completed", 10);
    safe_cover_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
    "/path_planner/safe_cover_path", 10);

    if (enable_visualization_) {
        collision_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(collision_marker_topic_, 10);
        RCLCPP_INFO(get_logger(), "Visualization enabled on topic: %s", collision_marker_topic_.c_str());
    }
    
    // Publisher per abilitare/disabilitare local planner
    local_planner_enable_pub_ = this->create_publisher<std_msgs::msg::Bool>("/local_planner_enable", 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Initialize subscribers
    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic_, 10, std::bind(&PathPlannerNode::goal_callback, this, std::placeholders::_1));

    odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odometry_topic_, qos, std::bind(&PathPlannerNode::odometry_callback, this, std::placeholders::_1));

    octomap_sub_ = this->create_subscription<octomap_msgs::msg::Octomap>(
        octomap_topic_, rclcpp::QoS(10).transient_local(),
        std::bind(&PathPlannerNode::octomap_callback, this, std::placeholders::_1));

    // initialpose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    //     initialpose_topic_, 10, std::bind(&PathPlannerNode::initialpose_callback, this, std::placeholders::_1));

    teleop_active_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/move_manager/teleop_active", 10, std::bind(&PathPlannerNode::teleop_active_callback, this, std::placeholders::_1));

    path_mode_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/move_manager/path_mode", 10, std::bind(&PathPlannerNode::path_mode_callback, this, std::placeholders::_1));
    
    cover_area_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
        "/move_manager/cover_area", 10, std::bind(&PathPlannerNode::cover_area_callback, this, std::placeholders::_1));
    // Initialize status timer
    status_timer_ = this->create_wall_timer(
        std::chrono::seconds(1), std::bind(&PathPlannerNode::status_timer_callback, this));
    
    // Initialize collision check timer
    if (enable_collision_checking_) {
        auto collision_check_period = std::chrono::milliseconds(static_cast<int>(1000.0 / collision_check_rate_));
        collision_check_timer_ = this->create_wall_timer(
            collision_check_period, std::bind(&PathPlannerNode::collision_check_timer_callback, this));
        RCLCPP_INFO(get_logger(), "Collision checking enabled at %.1f Hz", collision_check_rate_);
    }

    RCLCPP_INFO(get_logger(), "Path planner node started");
}

void PathPlannerNode::declare_parameters() {
    // Topic parameters
    this->declare_parameter("path_topic", "/trajectory_path");  // Match trajectory_interpolator and move_manager
    this->declare_parameter("raw_path_topic", "/path_planner/raw_path");     // NEW: Raw RRT path
    this->declare_parameter("optimized_path_topic", "/path_planner/optimized_path");  // NEW: Optimized path
    this->declare_parameter("status_topic", "/path_planner/status");
    this->declare_parameter("collision_marker_topic", "/leo/drone/check_path");  // Match trajectory_planner
    this->declare_parameter("goal_topic", "/move_base_simple/goal");
    this->declare_parameter("odometry_topic", "/px4/odometry/out");
    this->declare_parameter("octomap_topic", "/octomap_binary");
    this->declare_parameter("initialpose_topic", "/initialpose");

    // Planning parameters
    this->declare_parameter("planning_timeout", 5.0);
    this->declare_parameter("robot_radius", 0.7);
    this->declare_parameter("safety_margin", 0.3); // Additional safety margin around robot
    this->declare_parameter("workspace_x_min", -1.0);
    this->declare_parameter("workspace_x_max", 19.5);
    this->declare_parameter("workspace_y_min", -1.0);
    this->declare_parameter("workspace_y_max", 15.0);
    this->declare_parameter("workspace_z_min", 1.0);
    this->declare_parameter("workspace_z_max", 5.0);
    this->declare_parameter("verbose_planning", true);
    this->declare_parameter("rrt_range", 2.0);  // Maximum distance for RRT connections
    this->declare_parameter("optimization_delta", 0.1);  // Path optimization step size
    this->declare_parameter("max_replan_attempts", 5);  // Maximum replan attempts
    
    // Collision checking parameters
    this->declare_parameter("collision_check_rate", 5.0);  // Hz
    this->declare_parameter("collision_check_step", 0.1);  // meters between check points
    this->declare_parameter("collision_lookahead_distance", 3.0);  // meters - distance to check ahead
    this->declare_parameter("enable_collision_checking", true);
    this->declare_parameter("enable_online_collision_checking", true);  // Enable online collision avoidance with local planner
    this->declare_parameter("use_local_planner", false);  // Enable local trajectory interpolator with obstacle avoidance
    
    // Visualization parameters
    this->declare_parameter("enable_visualization", true);
    this->declare_parameter("visualization_frame", "map");
    this->declare_parameter("reference_frame", "drone/map");

    // Path mode parameters
    this->declare_parameter("length", 1.0);
    this->declare_parameter("width", 1.0);  
    this->declare_parameter("columns", 3.0); 
    this->declare_parameter("verse", true); 
    this->declare_parameter("radius_loiter", 1.0);
    this->declare_parameter("segment_loiter", 8);
    
    // Coverage mode parameters
    this->declare_parameter("max_coverage_replan_attempts", 3);
}

void PathPlannerNode::goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    RCLCPP_INFO(get_logger(), "Received goal: [%.3f, %.3f, %.3f] in frame '%s'", 
                msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, msg->header.frame_id.c_str());

    if (!odometry_received_) {
        RCLCPP_WARN(get_logger(), "No odometry received yet, cannot plan path");
        planner_status_ = "WAITING_ODOMETRY";
        return;
    }

    if (teleop_active_) {
        RCLCPP_WARN(get_logger(), "🎮 Teleop mode active - ignoring goal command");
        return;
    }

    if (!octomap_received_) {
        RCLCPP_WARN(get_logger(), "No octomap received yet, cannot plan path");
        planner_status_ = "WAITING_OCTOMAP";
        return;
    }

    path_being_executed_ = false;
    current_path_.clear();

    // (opzionale) pubblica un path vuoto per fermare il trajectory interpolator
    nav_msgs::msg::Path empty_path;
    empty_path.header.stamp = this->get_clock()->now();
    empty_path.header.frame_id = reference_frame_;
    path_pub_->publish(empty_path);
    // ------------------------------------

    // Transform goal to reference_frame_
    try {
        pending_goal_ = tf_buffer_->transform(*msg, reference_frame_, tf2::durationFromSec(0.1));
        RCLCPP_INFO(get_logger(), "Goal transformed to '%s': [%.3f, %.3f, %.3f]", 
                    reference_frame_.c_str(), pending_goal_.pose.position.x, pending_goal_.pose.position.y, pending_goal_.pose.position.z);
    } catch (tf2::TransformException &ex) {
        RCLCPP_WARN(get_logger(), "Could not transform goal from %s to %s: %s", 
                    msg->header.frame_id.c_str(), reference_frame_.c_str(), ex.what());
        pending_goal_ = *msg; // fallback
    }
    
    goal_pending_ = true;
    try_plan_path();
}

void PathPlannerNode::odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    geometry_msgs::msg::PoseStamped odom_pose;
    odom_pose.header = msg->header;
    odom_pose.pose = msg->pose.pose;

    geometry_msgs::msg::PoseStamped map_pose;
    try {
        map_pose = tf_buffer_->transform(odom_pose, reference_frame_, tf2::durationFromSec(0.05));
        current_pose_ = map_pose.pose;
    } catch (tf2::TransformException &ex) {
        RCLCPP_WARN(get_logger(), "Could not transform odom->map: %s", ex.what());
        // fallback: usa comunque la pose in odom
        current_pose_ = msg->pose.pose;
    }

    if (!odometry_received_) {
        odometry_received_ = true;
        RCLCPP_INFO(get_logger(), "First odometry received: [%.3f, %.3f, %.3f] (in map frame)", 
                    current_pose_.position.x, current_pose_.position.y, current_pose_.position.z);
    }
}

void PathPlannerNode::octomap_callback(const octomap_msgs::msg::Octomap::SharedPtr msg) {
    // RCLCPP_INFO(get_logger(), "Received octomap with resolution: %.3f", msg->resolution);
    
    // Convert octomap message to octomap::OcTree (using binaryMsgToMap like original)
    octomap::AbstractOcTree* abstract_tree = octomap_msgs::binaryMsgToMap(*msg);
    octomap::OcTree* octree = (octomap::OcTree*)abstract_tree;
    
    if (octree) {
        planner_->set_octo_tree(octree);
        
        if (!octomap_received_) {
            octomap_received_ = true;
            RCLCPP_INFO(get_logger(), "Octomap successfully loaded into planner");
        }
    } else {
        RCLCPP_ERROR(get_logger(), "Failed to convert octomap message");
    }
}

// void PathPlannerNode::initialpose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
//     current_pose_ = msg->pose.pose;
//     odometry_received_ = true;
//     RCLCPP_INFO(get_logger(), "Initial pose set: [%.3f, %.3f, %.3f]", 
//                 current_pose_.position.x, current_pose_.position.y, current_pose_.position.z);
// }

void PathPlannerNode::path_mode_callback(const std_msgs::msg::String::SharedPtr msg) {
    current_path_mode_ = msg->data;
    path_mode_pending_ = true;
    try_plan_path();
}

void PathPlannerNode::cover_area_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    zone_length_ = msg->x;
    zone_width_ = msg->y;
}

void PathPlannerNode::teleop_active_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    teleop_active_ = msg->data;
    if (teleop_active_) {
        RCLCPP_INFO(get_logger(), "🎮 Teleop mode activated - path planning paused");
        planner_status_ = "TELEOP_ACTIVE";
    } else {
        RCLCPP_INFO(get_logger(), "🤖 Autonomous mode activated - path planning resumed");
        if (planner_status_ == "TELEOP_ACTIVE") {
            planner_status_ = "IDLE";
        }
    }
}

void PathPlannerNode::status_timer_callback() {
    std_msgs::msg::String status_msg;
    status_msg.data = planner_status_;
    status_pub_->publish(status_msg);

    if (coverage_active_ && current_path_mode_ == "cover" && !bustrofedon_vertices_.empty()) {
        if (current_subgoal_idx_ < bustrofedon_vertices_.size()) {
            if (current_path_.empty()) {
                RCLCPP_WARN(get_logger(), "current_path_ vuoto: nessun path valido per il segmento corrente. Attendo nuovo path...");
                std_msgs::msg::String done_msg;
                done_msg.data = "cover_failed";
                _debug_publisher->publish(done_msg);
                return;
            }
            const auto& last_waypoint = current_path_.back();
            double dx = current_pose_.position.x - last_waypoint.position.x;
            double dy = current_pose_.position.y - last_waypoint.position.y;
            double dz = current_pose_.position.z - last_waypoint.position.z;
            double dist = sqrt(dx*dx + dy*dy + dz*dz);
            if (dist < 0.5) {
                current_subgoal_idx_++;
                if (current_subgoal_idx_ < bustrofedon_vertices_.size()) {
                    RCLCPP_INFO(get_logger(), "Arrivato al vertice %zu, passo al prossimo", current_subgoal_idx_ - 1);
                    plan_segment_to_next_vertex();
                } 
                else {
                    coverage_active_ = false;
                    RCLCPP_INFO(get_logger(), "Coverage completato!");
                    std_msgs::msg::String done_msg;
                    done_msg.data = "cover_done";
                    _debug_publisher->publish(done_msg);
                }
            }
            else {
                RCLCPP_INFO(get_logger(), "In rotta verso vertice %zu, distanza rimanente: %.2f m", current_subgoal_idx_, dist);
            }
        }
        else
            RCLCPP_INFO(get_logger(), "vertici completati");
    }
}

void PathPlannerNode::plan_segment_to_next_vertex() {
    if (!coverage_active_ || current_subgoal_idx_ >= bustrofedon_vertices_.size()) return;

    POSE from = geometry_pose_to_planner_pose(current_pose_);
    POSE to = bustrofedon_vertices_[current_subgoal_idx_];

    double x_bounds[2] = {workspace_x_min_, workspace_x_max_};
    double y_bounds[2] = {workspace_y_min_, workspace_y_max_};
    double z_bounds[2] = {workspace_z_min_, workspace_z_max_};

    planner_->set_start_state(from);
    planner_->set_goal_state(to);

    std::vector<POSE> segment_raw, segment_optimized;
    
    // Se local planner è attivo, usa path diretto senza ottimizzazioni pesanti
    if (use_local_planner_ && enable_online_collision_checking_) {
        RCLCPP_INFO(get_logger(), "Local planner active - using direct path planning for coverage segment %zu", current_subgoal_idx_);
        
        // Crea un path diretto dal punto corrente al vertice target
        std::vector<POSE> direct_path;
        direct_path.push_back(from);
        direct_path.push_back(to);
        
        // Usa il path diretto come risultato
        segment_raw = direct_path;
        segment_optimized = direct_path;
        
        // Considera sempre successo per il path diretto (il local planner gestirà gli ostacoli)
        int result = 1;
        
        if (result == 1) {
            nav_msgs::msg::Path segment_path_msg = poses_to_path(segment_optimized);
            path_pub_->publish(segment_path_msg);
            raw_path_pub_->publish(segment_path_msg);
            optimized_path_pub_->publish(segment_path_msg);
            current_path_ = segment_optimized;
            path_being_executed_ = true;
            planner_status_ = "PATH_PUBLISHED_DIRECT";
            coverage_replan_attempts_ = 0;

            RCLCPP_INFO(get_logger(), "Direct path to coverage vertex %zu published (local planner will handle obstacles)", current_subgoal_idx_);
            
            // (Opzionale) Messaggio quando manca solo un vertice
            if (current_subgoal_idx_ == bustrofedon_vertices_.size() - 2) {
                std_msgs::msg::String almost_done_msg;
                almost_done_msg.data = "cover_almost_done";
                _debug_publisher->publish(almost_done_msg);
            }
            return;
        }
    }
    
    // Modalità standard con RRT planning completo
    int result = planner_->plan(planning_timeout_, x_bounds, y_bounds, z_bounds, segment_raw, segment_optimized);

    if (result == 1 && !segment_optimized.empty()) {
        nav_msgs::msg::Path segment_path_msg = poses_to_path(segment_optimized);
        path_pub_->publish(segment_path_msg);
        raw_path_pub_->publish(segment_path_msg);
        optimized_path_pub_->publish(segment_path_msg);
        current_path_ = segment_optimized;
        path_being_executed_ = true;
        planner_status_ = "PATH_PUBLISHED";
        coverage_replan_attempts_ = 0;

        // (Opzionale) Messaggio quando manca solo un vertice
        if (current_subgoal_idx_ == bustrofedon_vertices_.size() - 2) {
            std_msgs::msg::String almost_done_msg;
            almost_done_msg.data = "cover_almost_done";
            _debug_publisher->publish(almost_done_msg);
        }
    } else {
        coverage_replan_attempts_++;
        RCLCPP_WARN(get_logger(), "Impossibile pianificare segmento bustrofedon %zu (tentativo %d/%d)", 
                    current_subgoal_idx_, coverage_replan_attempts_, max_coverage_replan_attempts_);
        if (coverage_replan_attempts_ > max_coverage_replan_attempts_) {
            RCLCPP_WARN(get_logger(), "Max coverage replan attempts exceeded! Stopping coverage.");
            clear_navigation_state();
            return;
        }
        planner_status_ = "PLANNING_FAILED_NO_SOLUTION";
    }
}

void PathPlannerNode::try_plan_path() {
    if (goal_pending_ && path_mode_pending_) {
        RCLCPP_INFO(get_logger(), "Coupling goal e path_mode: '%s'", current_path_mode_.c_str());
        plan_path_to_goal(pending_goal_.pose);
        goal_pending_ = false;
        path_mode_pending_ = false;
    }
}

void PathPlannerNode::plan_path_to_goal(const geometry_msgs::msg::Pose& goal_pose) {
    // Check if this is a new goal (reset replan counter)
    bool is_new_goal = (current_goal_.position.x != goal_pose.position.x || 
                       current_goal_.position.y != goal_pose.position.y || 
                       current_goal_.position.z != goal_pose.position.z);
    
    if (is_new_goal) {
        current_replan_attempts_ = 0;
        RCLCPP_INFO(get_logger(), "New goal received, resetting replan counter");
    } else {
        // This is a replan attempt, increment counter and check limit
        current_replan_attempts_++;
        if (current_replan_attempts_ > max_replan_attempts_ && current_path_mode_ != "cover") {
            RCLCPP_WARN(get_logger(), "Maximum replan attempts (%d) exceeded for mode '%s'. Clearing goal.", 
                       max_replan_attempts_, current_path_mode_.c_str());
            clear_navigation_state();
            // TODO: publish failure state to gcs 
            return;
        }
        else if (current_path_mode_ == "cover") {
            if (coverage_replan_attempts_ > max_coverage_replan_attempts_) {
                RCLCPP_WARN(get_logger(), "Maximum coverage replan attempts (%d) exceeded. Stopping coverage.", max_coverage_replan_attempts_);
                clear_navigation_state();
                return;
            }
        }
        else if (current_path_mode_ == "circle") {
            if (current_replan_attempts_ > max_replan_attempts_) {
                RCLCPP_WARN(get_logger(), "Maximum circle replan attempts (%d) exceeded. Stopping circle navigation.", max_replan_attempts_);
                clear_navigation_state();
                return;
            }
        }
        RCLCPP_INFO(get_logger(), "Replan attempt %d/%d", current_replan_attempts_, max_replan_attempts_);
    }
    
    planner_status_ = "PLANNING";
    current_goal_ = goal_pose;  // Save current goal for replanning
    
    // Convert current pose and goal to planner format
    // Always use current_pose_ as start (not collision_position_)
    POSE start_pose = geometry_pose_to_planner_pose(current_pose_);
    POSE goal_pose_planner = geometry_pose_to_planner_pose(goal_pose);

    start_pose = adjust_pose_to_valid(
        start_pose, planner_.get(),
        workspace_x_min_, workspace_x_max_,
        workspace_y_min_, workspace_y_max_,
        workspace_z_min_, workspace_z_max_);

    goal_pose_planner = adjust_pose_to_valid(
        goal_pose_planner, planner_.get(),
        workspace_x_min_, workspace_x_max_,
        workspace_y_min_, workspace_y_max_,
        workspace_z_min_, workspace_z_max_);

    // Set start and goal states
    planner_->set_start_state(start_pose);
    planner_->set_goal_state(goal_pose_planner);

    // Plan path
    std::vector<POSE> raw_poses, optimized_poses;
    double x_bounds[2] = {workspace_x_min_, workspace_x_max_};
    double y_bounds[2] = {workspace_y_min_, workspace_y_max_};
    double z_bounds[2] = {workspace_z_min_, workspace_z_max_};

    RCLCPP_INFO(get_logger(), "Planning path from [%.3f, %.3f, %.3f] to [%.3f, %.3f, %.3f]", 
                start_pose.position.x, start_pose.position.y, start_pose.position.z,
                goal_pose_planner.position.x, goal_pose_planner.position.y, goal_pose_planner.position.z);
    
    RCLCPP_INFO(get_logger(), "Workspace bounds: x[%.3f, %.3f], y[%.3f, %.3f], z[%.3f, %.3f]",
                x_bounds[0], x_bounds[1], y_bounds[0], y_bounds[1], z_bounds[0], z_bounds[1]);

    int result = planner_->plan(planning_timeout_, x_bounds, y_bounds, z_bounds, raw_poses, optimized_poses);

    if (result == 1) {

        if (!current_path_mode_.empty()) {
            RCLCPP_INFO(get_logger(), "Current path mode: '%s'", current_path_mode_.c_str());
        }

        if (current_path_mode_ == "circle") {
            if (!optimized_poses.empty()) {
                POSE goal_pose = optimized_poses.back();
                nav_msgs::msg::Path circle_path = generate_circle_path(goal_pose, radius_loiter_, segment_loiter_);
                RCLCPP_INFO(get_logger(), "Generated circle path with %zu points around [%.2f, %.2f, %.2f] with radius %.2f", 
                           circle_path.poses.size(), goal_pose.position.x, goal_pose.position.y, goal_pose.position.z, radius_loiter_);
                
                // Se local planner è attivo, usa il percorso circolare diretto senza filtraggio pesante
                if (use_local_planner_ && enable_online_collision_checking_) {
                    RCLCPP_INFO(get_logger(), "Local planner active - using direct circle path without filtering (local planner will handle obstacles)");
                    // Aggiungi tutti i punti del cerchio senza filtraggio
                    for (const auto& pose_stamped : circle_path.poses) {
                        optimized_poses.push_back(geometry_pose_to_planner_pose(pose_stamped.pose));
                    }
                } else {
                    // Modalità standard con filtraggio completo per obstacle avoidance
                    auto safe_circle = nudge_and_filter_path(circle_path.poses, planner_.get());
                    RCLCPP_INFO(get_logger(), "After filtering: %zu safe circle points remaining", safe_circle.size());
                    
                    if (safe_circle.empty()) {
                        RCLCPP_WARN(get_logger(), "Circle path completely filtered out! Using original circle path without collision checking for now.");
                        // Fallback: use original circle path points
                        for (const auto& pose_stamped : circle_path.poses) {
                            optimized_poses.push_back(geometry_pose_to_planner_pose(pose_stamped.pose));
                        }
                    } else {
                        optimized_poses.insert(optimized_poses.end(), safe_circle.begin(), safe_circle.end());
                    }
                }
            }
        } 
        // else if (current_path_mode_ == "cover") {
        //     if (!optimized_poses.empty()) {
        //         POSE start_pose = optimized_poses.back();
                
        //         double coverage_width = robot_radius_ * 2.0;
        //         int columns = std::max(1, static_cast<int>(std::round(zone_width_ / coverage_width)));
        //         zone_columns_ = columns;
        //         // auto cover_path = generate_boustrophedon_path(start_pose, zone_length_, zone_width_, zone_columns_, verse_);
        //         // auto safe_cover = nudge_and_filter_path(cover_path.poses, planner_.get());
        //         auto cover_path = generate_boustrophedon_path(start_pose, zone_length_, zone_width_, zone_columns_, verse_);

        //         // Converti i vertici in POSE
        //         std::vector<POSE> bustrofedon_vertices;
        //         for (const auto& pose_stamped : cover_path.poses) {
        //             bustrofedon_vertices.push_back(geometry_pose_to_planner_pose(pose_stamped.pose));
        //         }

        //         std::vector<POSE> full_coverage_path;
        //         POSE from = start_pose;

        //         // Se sei in replan, trova il vertice più vicino avanti a te
        //         size_t start_idx = 0;
        //         if (current_replan_attempts_ > 0 && !bustrofedon_vertices.empty()) {
        //             double min_dist = std::numeric_limits<double>::max();
        //             for (size_t i = 0; i < bustrofedon_vertices.size(); ++i) {
        //                 double dx = bustrofedon_vertices[i].position.x - current_pose_.position.x;
        //                 double dy = bustrofedon_vertices[i].position.y - current_pose_.position.y;
        //                 double dz = bustrofedon_vertices[i].position.z - current_pose_.position.z;
        //                 double dist = sqrt(dx*dx + dy*dy + dz*dz);
        //                 if (dist < min_dist) {
        //                     min_dist = dist;
        //                     start_idx = i;
        //                 }
        //             }
        //             from = geometry_pose_to_planner_pose(current_pose_);
        //         }

        //         // Pianifica ogni segmento tra vertici consecutivi
        //         for (size_t i = start_idx; i < bustrofedon_vertices.size(); ++i) {
        //             POSE to = bustrofedon_vertices[i];

        //             planner_->set_start_state(from);
        //             planner_->set_goal_state(to);

        //             std::vector<POSE> segment_raw, segment_optimized;
        //             int result = planner_->plan(planning_timeout_, x_bounds, y_bounds, z_bounds, segment_raw, segment_optimized);

        //             if (result == 1 && !segment_optimized.empty()) {
        //                 // Evita duplicati tra segmenti
        //                 if (!full_coverage_path.empty()) segment_optimized.erase(segment_optimized.begin());
        //                 full_coverage_path.insert(full_coverage_path.end(), segment_optimized.begin(), segment_optimized.end());
        //                 from = to;
        //             } else {
        //                 RCLCPP_WARN(get_logger(), "Impossibile pianificare segmento bustrofedon %zu->%zu", i-1, i);
        //                 break;
        //             }
        //         }

        //         // Inserisci il path finale
        //         optimized_poses.insert(optimized_poses.end(), full_coverage_path.begin(), full_coverage_path.end());
        //     }
        // }
        // Nel plan_path_to_goal, sostituisci la sezione "cover" con:
        else if (current_path_mode_ == "cover") {
            if (!optimized_poses.empty()) {
                POSE start_pose = optimized_poses.empty() ? geometry_pose_to_planner_pose(current_pose_) : optimized_poses.back();
                
                // ✅ LOGICA SEMPLIFICATA per local planner attivo
                if (use_local_planner_ && enable_online_collision_checking_) {
                    RCLCPP_INFO(get_logger(), "🤖 Local planner active - sending complete boustrophedon path (local planner will handle obstacle avoidance)");
                    
                    // 1. Genera il path bustrofedico completo
                    // double coverage_width = robot_radius_ * 2.0;
                    // int columns = std::max(1, static_cast<int>(std::round(zone_width_ / coverage_width)));
                    // zone_columns_ = columns;
                    int columns = calculate_adaptive_coverage_columns(zone_width_, zone_length_);
                    zone_columns_ = columns;
                    
                    auto cover_path = generate_boustrophedon_path(start_pose, zone_length_, zone_width_, zone_columns_);
                    
                    // 2. Converti direttamente in POSE (senza filtraggio pesante)
                    std::vector<POSE> complete_coverage_path;
                    for (const auto& pose_stamped : cover_path.poses) {
                        complete_coverage_path.push_back(geometry_pose_to_planner_pose(pose_stamped.pose));
                    }
                    
                    // 3. Aggiungi tutto al path ottimizzato
                    optimized_poses.insert(optimized_poses.end(), complete_coverage_path.begin(), complete_coverage_path.end());
                    
                    // 4. Pubblica il path completo
                    nav_msgs::msg::Path complete_cover_path_msg = poses_to_path(complete_coverage_path);
                    complete_cover_path_msg.header.stamp = this->get_clock()->now();
                    complete_cover_path_msg.header.frame_id = reference_frame_;
                    safe_cover_path_pub_->publish(complete_cover_path_msg);
                    
                    // 5. Reset coverage state (non serve gestione segmenti)
                    coverage_active_ = false;
                    bustrofedon_vertices_.clear();
                    current_subgoal_idx_ = 0;
                    
                    RCLCPP_INFO(get_logger(), "✅ Complete boustrophedon path sent with %zu waypoints (local planner will handle online obstacle avoidance)", 
                            complete_coverage_path.size());
                }
                else {
                    // ✅ LOGICA ORIGINALE per collision checking offline (gestione segmenti)
                    RCLCPP_INFO(get_logger(), "🛡️ Offline collision checking - using segment-by-segment coverage planning");
                    
                    // Genera e filtra i vertici SOLO una volta (nuovo goal)
                    if (is_new_goal || bustrofedon_vertices_.empty()) {
                        // double coverage_width = robot_radius_ * 2.0;
                        // int columns = std::max(1, static_cast<int>(std::round(zone_width_ / coverage_width)));
                        // zone_columns_ = columns;
                        int columns = calculate_adaptive_coverage_columns(zone_width_, zone_length_);
                        zone_columns_ = columns;
                        
                        auto cover_path = generate_boustrophedon_path(start_pose, zone_length_, zone_width_, zone_columns_);
                        auto safe_cover = nudge_and_filter_path(cover_path.poses, planner_.get());

                        // Filtro di sicurezza
                        std::vector<POSE> verified_cover;
                        for (const auto& pose : safe_cover) {
                            double state[3] = {pose.position.x, pose.position.y, pose.position.z};
                            if (planner_->check_state(state)) {
                                verified_cover.push_back(pose);
                            } else {
                                RCLCPP_WARN(get_logger(), "Removing unsafe coverage point: [%.2f, %.2f, %.2f]", 
                                            pose.position.x, pose.position.y, pose.position.z);
                            }
                        }

                        if (verified_cover.empty()) {
                            RCLCPP_ERROR(get_logger(), "Coverage path is completely unsafe! Cannot proceed.");
                            planner_status_ = "COVERAGE_PATH_UNSAFE";
                            return;
                        }

                        nav_msgs::msg::Path safe_cover_path_msg = poses_to_path(verified_cover);
                        safe_cover_path_msg.header.stamp = this->get_clock()->now();
                        safe_cover_path_msg.header.frame_id = reference_frame_;
                        safe_cover_path_pub_->publish(safe_cover_path_msg);

                        bustrofedon_vertices_ = verified_cover;
                        current_subgoal_idx_ = 0;
                        coverage_active_ = true;
                        max_coverage_replan_attempts_ = std::max(max_coverage_replan_attempts_base_, 
                                                                static_cast<int>(bustrofedon_vertices_.size()) * max_coverage_replan_attempts_base_);
                        coverage_replan_attempts_ = 0;

                        RCLCPP_INFO(get_logger(), "Generated safe coverage path with %zu vertices", bustrofedon_vertices_.size());
                        plan_segment_to_next_vertex();
                        return;
                    }

                    // Pianifica SOLO il segmento verso il prossimo vertice
                    if (coverage_active_ && current_subgoal_idx_ < bustrofedon_vertices_.size()) {
                        POSE from = geometry_pose_to_planner_pose(current_pose_);
                        POSE to = bustrofedon_vertices_[current_subgoal_idx_];

                        planner_->set_start_state(from);
                        planner_->set_goal_state(to);

                        std::vector<POSE> segment_raw, segment_optimized;
                        int result = planner_->plan(planning_timeout_, x_bounds, y_bounds, z_bounds, segment_raw, segment_optimized);

                        if (result == 1 && !segment_optimized.empty()) {
                            nav_msgs::msg::Path segment_path_msg = poses_to_path(segment_optimized);
                            raw_path_pub_->publish(segment_path_msg);
                            optimized_path_pub_->publish(segment_path_msg);
                            path_pub_->publish(segment_path_msg);
                            current_path_ = segment_optimized;
                            path_being_executed_ = true;
                            planner_status_ = "PATH_PUBLISHED";
                            coverage_replan_attempts_ = 0;

                            if (current_subgoal_idx_ == bustrofedon_vertices_.size() - 2) {
                                std_msgs::msg::String almost_done_msg;
                                almost_done_msg.data = "cover_almost_done";
                                _debug_publisher->publish(almost_done_msg);
                            }
                        } else {
                            coverage_replan_attempts_++;
                            RCLCPP_WARN(get_logger(), "Impossibile pianificare segmento bustrofedon %zu (tentativo %d/%d)", 
                                        current_subgoal_idx_, coverage_replan_attempts_, max_coverage_replan_attempts_);
                            if (coverage_replan_attempts_ > max_coverage_replan_attempts_) {
                                RCLCPP_WARN(get_logger(), "Max coverage replan attempts exceeded! Stopping coverage.");
                                clear_navigation_state();
                                return;
                            }
                            planner_status_ = "PLANNING_FAILED_NO_SOLUTION";
                        }
                        return;
                    }
                }
            }
        }
        else{
            nav_msgs::msg::Path empty_path;
            empty_path.header.stamp = this->get_clock()->now();
            empty_path.header.frame_id = reference_frame_;
            safe_cover_path_pub_->publish(empty_path);
        }

        // Planning successful
        RCLCPP_INFO(get_logger(), "Path planning successful! Found raw path with %zu waypoints, optimized: %zu", 
                    raw_poses.size(), optimized_poses.size());

        if (!optimized_poses.empty()) {
            if (current_path_mode_ == "flyto") {
            optimized_poses.back().orientation.w = goal_pose.orientation.w;
            optimized_poses.back().orientation.x = goal_pose.orientation.x;
            optimized_poses.back().orientation.y = goal_pose.orientation.y;
            optimized_poses.back().orientation.z = goal_pose.orientation.z;
            }
        }
        
        // 1. Publish raw RRT path (red)
        nav_msgs::msg::Path raw_path_msg = poses_to_path(raw_poses);
        raw_path_pub_->publish(raw_path_msg);
        
        // 2. Publish optimized path (yellow) 
        nav_msgs::msg::Path optimized_path_msg = poses_to_path(optimized_poses);
        optimized_path_pub_->publish(optimized_path_msg);
        
        // 3. Publish optimized path to trajectory interpolator (green) - traj_interp will do the resampling
        nav_msgs::msg::Path final_path_msg = poses_to_path(optimized_poses);
        path_pub_->publish(final_path_msg);
        
        // Save current path for collision checking
        current_path_ = optimized_poses;
        path_being_executed_ = true;

        planner_status_ = "PATH_PUBLISHED";
    } else {
        // Planning failed
        RCLCPP_WARN(get_logger(), "Path planning failed with result: %d", result);
        
        // Clear the current goal since planning failed
        current_goal_.position.x = 0.0;
        current_goal_.position.y = 0.0;
        current_goal_.position.z = 0.0;
        current_replan_attempts_ = 0;  // Reset replan counter
        
        // Publish empty path to stop any trajectory execution
        nav_msgs::msg::Path empty_path;
        empty_path.header.stamp = this->get_clock()->now();
        empty_path.header.frame_id = reference_frame_;
        path_pub_->publish(empty_path);
        
        RCLCPP_INFO(get_logger(), "Published empty path due to planning failure. Please provide a new goal.");
        
        if (result == -1) {
            planner_status_ = "PLANNING_FAILED_SETUP";
        } else if (result == -3) {
            planner_status_ = "PLANNING_FAILED_INVALID_GOAL";
        } else {
            planner_status_ = "PLANNING_FAILED_NO_SOLUTION";
        }
    }
}

POSE PathPlannerNode::adjust_pose_to_valid(
    const POSE& input_pose,
    PATH_PLANNER* planner,
    double x_min, double x_max,
    double y_min, double y_max,
    double z_min, double z_max,
    double max_nudge,
    double step
) {
    POSE pose = input_pose;

    // Clamp ai bounds
    pose.position.x = std::min(std::max(pose.position.x, x_min), x_max);
    pose.position.y = std::min(std::max(pose.position.y, y_min), y_max);
    pose.position.z = std::min(std::max(pose.position.z, z_min), z_max);

    double state[3] = {pose.position.x, pose.position.y, pose.position.z};
    if (planner->check_state(state)) {
        return pose; // Già valido
    }

    // Prova a spostare radialmente e in quota
    for (double r = step; r <= max_nudge; r += step) {
        for (double angle = 0; angle < 2*M_PI; angle += M_PI/8) {
            double nx = pose.position.x + r * cos(angle);
            double ny = pose.position.y + r * sin(angle);
            double nz = pose.position.z;

            // Bounds check
            if (nx < x_min || nx > x_max || ny < y_min || ny > y_max || nz < z_min || nz > z_max)
                continue;

            double nstate[3] = {nx, ny, nz};
            if (planner->check_state(nstate)) {
                pose.position.x = nx;
                pose.position.y = ny;
                pose.position.z = nz;
                return pose;
            }

            // Prova anche a salire di quota
            nz = pose.position.z + r;
            if (nx < x_min || nx > x_max || ny < y_min || ny > y_max || nz < z_min || nz > z_max)
                continue;
            nstate[2] = nz;
            if (planner->check_state(nstate)) {
                pose.position.x = nx;
                pose.position.y = ny;
                pose.position.z = nz;
                return pose;
            }
        }
    }

    // Se non trovi nulla, logga e restituisci il punto clampato
    RCLCPP_WARN(get_logger(), "Impossible to find a solution near to [%.2f, %.2f, %.2f]", 
                input_pose.position.x, input_pose.position.y, input_pose.position.z);
    return pose;
}

std::vector<POSE> PathPlannerNode::nudge_and_filter_path( 
    const std::vector<geometry_msgs::msg::PoseStamped>& input_path, 
    PATH_PLANNER* planner, double max_nudge, double step) 
{
    std::vector<POSE> safe_poses;

    for (const auto& pose_stamped : input_path) {
        POSE candidate = geometry_pose_to_planner_pose(pose_stamped.pose);

        // 1. Controllo bounds
        if (candidate.position.x < workspace_x_min_ || candidate.position.x > workspace_x_max_ ||
            candidate.position.y < workspace_y_min_ || candidate.position.y > workspace_y_max_ ||
            candidate.position.z < workspace_z_min_ || candidate.position.z > workspace_z_max_) {
            RCLCPP_WARN(get_logger(), "Deleted point [%.2f, %.2f, %.2f]: out of workspace bounds",
                        candidate.position.x, candidate.position.y, candidate.position.z);
            continue;
        }

        double state[3] = {candidate.position.x, candidate.position.y, candidate.position.z};
        
        // 2. Controllo DIRETTO delle collisioni (usa sempre il collision checker)
        if (planner->check_state(state)) {
            safe_poses.push_back(candidate);
            continue;
        }

        // 3. Se in collisione, cerca alternativa sicura - MA con logica migliorata
        RCLCPP_DEBUG(get_logger(), "Point in collision [%.2f, %.2f, %.2f], seeking safe alternative",
                    candidate.position.x, candidate.position.y, candidate.position.z);
        
        bool found = false;
        
        // Strategia: prima prova a salire verticalmente (spesso la soluzione migliore)
        for (double z_offset = step; z_offset <= max_nudge && !found; z_offset += step) {
            for (int sign = -1; sign <= 1 && !found; sign += 2) {
                POSE test = candidate;
                test.position.z += sign * z_offset;
                
                if (test.position.z < workspace_z_min_ || test.position.z > workspace_z_max_) continue;
                
                double test_state[3] = {test.position.x, test.position.y, test.position.z};
                if (planner->check_state(test_state)) {
                    safe_poses.push_back(test);
                    found = true;
                    RCLCPP_DEBUG(get_logger(), "Found safe alternative by changing Z: [%.2f, %.2f, %.2f] -> [%.2f, %.2f, %.2f]",
                                candidate.position.x, candidate.position.y, candidate.position.z,
                                test.position.x, test.position.y, test.position.z);
                    break;
                }
            }
        }
        
        // Se non trovato con Z, prova spostamenti XY
        if (!found) {
            for (double r = step; r <= max_nudge && !found; r += step) {
                for (double angle = 0; angle < 2*M_PI && !found; angle += M_PI/8) {
                    POSE test = candidate;
                    test.position.x += r * cos(angle);
                    test.position.y += r * sin(angle);
                    
                    if (test.position.x < workspace_x_min_ || test.position.x > workspace_x_max_ ||
                        test.position.y < workspace_y_min_ || test.position.y > workspace_y_max_) continue;
                    
                    double test_state[3] = {test.position.x, test.position.y, test.position.z};
                    if (planner->check_state(test_state)) {
                        safe_poses.push_back(test);
                        found = true;
                        RCLCPP_DEBUG(get_logger(), "Found safe alternative by XY nudge: [%.2f, %.2f, %.2f] -> [%.2f, %.2f, %.2f]",
                                    candidate.position.x, candidate.position.y, candidate.position.z,
                                    test.position.x, test.position.y, test.position.z);
                        break;
                    }
                }
            }
        }
        
        if (!found) {
            RCLCPP_WARN(get_logger(), "Deleted point [%.2f, %.2f, %.2f]: no safe alternative found",
                        candidate.position.x, candidate.position.y, candidate.position.z);
        }
    }
    
    return safe_poses;
}

// Funzione che controlla se il segmento è libero (sample ogni 'step')
bool PathPlannerNode::is_segment_valid(const POSE& a, const POSE& b, PATH_PLANNER* planner, double step) {
    double dx = b.position.x - a.position.x;
    double dy = b.position.y - a.position.y;
    double dz = b.position.z - a.position.z;
    double length = sqrt(dx*dx + dy*dy + dz*dz);
    int n_steps = std::max(2, static_cast<int>(length / step));
    for (int i = 1; i < n_steps; ++i) {
        double t = static_cast<double>(i) / n_steps;
        double x = a.position.x + t * dx;
        double y = a.position.y + t * dy;
        double z = a.position.z + t * dz;
        double state[3] = {x, y, z};
        if (!planner->check_state(state)) {
            return false;
        }
    }
    return true;
}

// Funzione ricorsiva che inserisce waypoint intermedi finché il segmento è valido
void PathPlannerNode::insert_safe_segment(
    const POSE& a, const POSE& b, PATH_PLANNER* planner,
    std::vector<POSE>& path, double step, int depth, int max_depth)
{
    if (depth > max_depth) {
        RCLCPP_WARN(rclcpp::get_logger("PathPlannerNode"), "insert_safe_segment: max recursion depth reached");
        return;
    }
    if (is_segment_valid(a, b, planner, step)) {
        path.push_back(b);
        return;
    }

    // Prova deviazioni laterali (in piano XY)
    double dx = b.position.x - a.position.x;
    double dy = b.position.y - a.position.y;
    double dz = b.position.z - a.position.z;
    double length = sqrt(dx*dx + dy*dy + dz*dz);
    if (length < 1e-3) {
        // Troppo vicini, fallback su punto medio
        POSE mid = a;
        mid.position.x = (a.position.x + b.position.x) / 2.0;
        mid.position.y = (a.position.y + b.position.y) / 2.0;
        mid.position.z = (a.position.z + b.position.z) / 2.0;
        mid.orientation.w = b.orientation.w;
        mid.orientation.x = b.orientation.x;
        mid.orientation.y = b.orientation.y;
        mid.orientation.z = b.orientation.z;
        insert_safe_segment(a, mid, planner, path, step, depth + 1, max_depth);
        insert_safe_segment(mid, b, planner, path, step, depth + 1, max_depth);
        return;
    }

    // Calcola vettore ortogonale in XY
    double ortho_x = -dy / length;
    double ortho_y = dx / length;
    double ortho_z = 0.0;

    // Prova deviazioni a destra e sinistra
    double lateral_dist = robot_radius_ + safety_margin_ + 0.2; // puoi regolare questo valore
    for (int side = -1; side <= 1; side += 2) {
        POSE mid = a;
        mid.position.x = (a.position.x + b.position.x) / 2.0 + side * lateral_dist * ortho_x;
        mid.position.y = (a.position.y + b.position.y) / 2.0 + side * lateral_dist * ortho_y;
        mid.position.z = (a.position.z + b.position.z) / 2.0;
        mid.orientation.w = b.orientation.w;
        mid.orientation.x = b.orientation.x;
        mid.orientation.y = b.orientation.y;
        mid.orientation.z = b.orientation.z;

        double state[3] = {mid.position.x, mid.position.y, mid.position.z};
        if (planner->check_state(state)) {
            // Se il punto deviato è valido, ricorsione sui due segmenti
            insert_safe_segment(a, mid, planner, path, step, depth + 1, max_depth);
            insert_safe_segment(mid, b, planner, path, step, depth + 1, max_depth);
            return;
        }
    }

    // Se nessuna deviazione funziona, fallback su punto medio classico
    POSE mid = a;
    mid.position.x = (a.position.x + b.position.x) / 2.0;
    mid.position.y = (a.position.y + b.position.y) / 2.0;
    mid.position.z = (a.position.z + b.position.z) / 2.0;
    mid.orientation.w = b.orientation.w;
    mid.orientation.x = b.orientation.x;
    mid.orientation.y = b.orientation.y;
    mid.orientation.z = b.orientation.z;
    insert_safe_segment(a, mid, planner, path, step, depth + 1, max_depth);
    insert_safe_segment(mid, b, planner, path, step, depth + 1, max_depth);
}

nav_msgs::msg::Path PathPlannerNode::generate_boustrophedon_path(
        const POSE& start_pose,
        double length,    // lunghezza lungo x
        double width,     // larghezza lungo y
        int n_passes      // numero di passaggi (righe)
) {
    nav_msgs::msg::Path path;
    path.header.stamp = this->get_clock()->now();
    path.header.frame_id = reference_frame_;

    if (n_passes < 1) return path;

    double pass_spacing = (n_passes > 1) ? (width / (n_passes - 1)) : 0.0;

    for (int pass = 0; pass < n_passes; ++pass) {
        geometry_msgs::msg::PoseStamped p_start, p_end;
        p_start.header = path.header;
        p_end.header   = path.header;

        double y_offset = start_pose.position.y + pass * pass_spacing;

        p_start.pose.position.x = (pass % 2 == 0)
                                    ? start_pose.position.x
                                    : start_pose.position.x + length;
        p_end.pose.position.x   = (pass % 2 == 0)
                                    ? start_pose.position.x + length
                                    : start_pose.position.x;

        p_start.pose.position.y = y_offset;
        p_end.pose.position.y   = y_offset;

        p_start.pose.position.z = start_pose.position.z;
        p_end.pose.position.z   = start_pose.position.z;
        p_start.pose.orientation.w = start_pose.orientation.w;
        p_start.pose.orientation.x = start_pose.orientation.x;
        p_start.pose.orientation.y = start_pose.orientation.y;
        p_start.pose.orientation.z = start_pose.orientation.z;
        p_end.pose.orientation.w = start_pose.orientation.w;
        p_end.pose.orientation.x = start_pose.orientation.x;
        p_end.pose.orientation.y = start_pose.orientation.y;
        p_end.pose.orientation.z = start_pose.orientation.z;

        if (pass == 0) path.poses.push_back(p_start);
        path.poses.push_back(p_end);
    }

    return path;
}

nav_msgs::msg::Path PathPlannerNode::generate_circle_path(const POSE& center, double radius, int n_points) {
    nav_msgs::msg::Path circle_path;
    circle_path.header.stamp = this->get_clock()->now();
    circle_path.header.frame_id = reference_frame_;

    for (int i = 0; i < n_points; ++i) {
        double theta = 2.0 * M_PI * i / n_points;
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = circle_path.header;
        pose_stamped.pose.position.x = center.position.x + radius * cos(theta);
        pose_stamped.pose.position.y = center.position.y + radius * sin(theta);
        pose_stamped.pose.position.z = center.position.z;

        pose_stamped.pose.orientation.w = center.orientation.w;
        pose_stamped.pose.orientation.x = center.orientation.x;
        pose_stamped.pose.orientation.y = center.orientation.y;
        pose_stamped.pose.orientation.z = center.orientation.z;
        circle_path.poses.push_back(pose_stamped);
    }

    if (n_points > 0) {
        circle_path.poses.push_back(circle_path.poses.front());
    }
    return circle_path;
}

nav_msgs::msg::Path PathPlannerNode::poses_to_path(const std::vector<POSE>& poses) {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = this->get_clock()->now();
    path_msg.header.frame_id = reference_frame_;  // Path planner works in map frame

    for (const auto& pose : poses) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.stamp = path_msg.header.stamp;
        pose_stamped.header.frame_id = reference_frame_;  // Each pose also needs frame_id
        
        pose_stamped.pose.position.x = pose.position.x;
        pose_stamped.pose.position.y = pose.position.y;
        pose_stamped.pose.position.z = pose.position.z;
        
        pose_stamped.pose.orientation.w = pose.orientation.w;
        pose_stamped.pose.orientation.x = pose.orientation.x;
        pose_stamped.pose.orientation.y = pose.orientation.y;
        pose_stamped.pose.orientation.z = pose.orientation.z;
        
        path_msg.poses.push_back(pose_stamped);
    }

    RCLCPP_INFO(get_logger(), "Publishing path with %zu waypoints in '%s' frame", 
                path_msg.poses.size(), path_msg.header.frame_id.c_str());

    return path_msg;
}

POSE PathPlannerNode::geometry_pose_to_planner_pose(const geometry_msgs::msg::Pose& pose) {
    POSE planner_pose;
    
    planner_pose.position.x = pose.position.x;
    planner_pose.position.y = pose.position.y;
    planner_pose.position.z = pose.position.z;
    
    // Ensure quaternion is normalized
    double norm = sqrt(pose.orientation.w * pose.orientation.w + 
                      pose.orientation.x * pose.orientation.x + 
                      pose.orientation.y * pose.orientation.y + 
                      pose.orientation.z * pose.orientation.z);
    
    if (norm > 0.0) {
        planner_pose.orientation.w = pose.orientation.w / norm;
        planner_pose.orientation.x = pose.orientation.x / norm;
        planner_pose.orientation.y = pose.orientation.y / norm;
        planner_pose.orientation.z = pose.orientation.z / norm;
    } else {
        // Default to identity quaternion if invalid
        planner_pose.orientation.w = 1.0;
        planner_pose.orientation.x = 0.0;
        planner_pose.orientation.y = 0.0;
        planner_pose.orientation.z = 0.0;
    }
    
    return planner_pose;
}

void PathPlannerNode::publish_collision_marker(const geometry_msgs::msg::Point& point, bool is_collision) {
    if (!enable_visualization_ || !collision_marker_pub_) {
        return;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = visualization_frame_;
    marker.header.stamp = this->now();
    marker.ns = "collision_check";
    marker.id = static_cast<int>(this->now().nanoseconds() % 10000); // Unique ID
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    
    marker.pose.position = point;
    marker.pose.orientation.w = 1.0;
    
    // Larger markers for better visibility
    marker.scale.x = 0.3;
    marker.scale.y = 0.3;
    marker.scale.z = 0.3;
    
    if (is_collision) {
        // Red for collision points
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 0.8;
    } else {
        // Blue for free space points
        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 0.6;
    }
    
    marker.lifetime = rclcpp::Duration::from_seconds(1.0);
    
    collision_marker_pub_->publish(marker);
}

int PathPlannerNode::calculate_adaptive_coverage_columns(double zone_width, double zone_length) {
    // Calcolo base usando il raggio del robot
    double base_coverage_width = robot_radius_ * 2.0;
    int base_columns = std::max(1, static_cast<int>(std::round(zone_width / base_coverage_width)));
    
    // Per zone fino a 10x20m, usa una scala più semplice e conservativa
    double zone_area = zone_width * zone_length;
    double reduction_factor;
    
    if (zone_area <= 25.0) {          // Zone piccole (≤5x5m)
        reduction_factor = 1.0;        // Mantieni dettaglio completo
    } else if (zone_area <= 100.0) {  // Zone medie (5x5 - 10x10m)  
        reduction_factor = 0.7;        // Riduci moderatamente
    } else {                          // Zone grandi (10x10 - 10x20m)
        reduction_factor = 0.5;        // Riduci della metà
    }
    
    // Applica la riduzione con limiti ragionevoli
    int optimized_columns = std::max(3, static_cast<int>(base_columns * reduction_factor));
    optimized_columns = std::min(optimized_columns, 8); // Max 8 passaggi per zone 10x20
    
    RCLCPP_INFO(get_logger(), "Coverage: %.1fx%.1fm → %d colonne (era %d, riduzione %.0f%%)", 
                zone_width, zone_length, optimized_columns, base_columns, 
                (1.0 - reduction_factor) * 100);
    
    return optimized_columns;
}

void PathPlannerNode::collision_check_timer_callback() {
    if (!enable_collision_checking_ || !path_being_executed_ || !octomap_received_ || !odometry_received_ || teleop_active_) {
        return;
    }
    
    // Don't check for collisions if we've exceeded max replan attempts
    if (planner_status_ == "MAX_REPLAN_EXCEEDED") {
        return;
    }
    
    // Pubblica stato del local planner in base alla modalità
    std_msgs::msg::Bool local_planner_enable_msg;
    local_planner_enable_msg.data = use_local_planner_ && enable_online_collision_checking_;
    local_planner_enable_pub_->publish(local_planner_enable_msg);
    
    // Se il local planner è attivo, non fare collision checking offline
    // Il local planner gestirà l'obstacle avoidance online
    if (use_local_planner_ && enable_online_collision_checking_) {
        RCLCPP_DEBUG(get_logger(), "Local planner active - skipping offline collision checking");
        return;
    }
    
    // Find the closest waypoint to current drone position
    int closest_waypoint_idx = find_closest_waypoint_index();
    if (closest_waypoint_idx < 0) {
        return; // No valid waypoint found
    }
    
    // Before collision detection, check if this is a landing movement
    POSE current_drone_pose;
    current_drone_pose.position.x = current_pose_.position.x;
    current_drone_pose.position.y = current_pose_.position.y;
    current_drone_pose.position.z = current_pose_.position.z;
    
    POSE target_wp = current_path_[closest_waypoint_idx];
    bool is_landing_movement = is_vertical_landing_movement(current_drone_pose, target_wp);
    
    if (is_landing_movement || current_path_mode_ == "land" || current_path_mode_ == "takeoff") {
        RCLCPP_DEBUG(get_logger(), "Takeoff/Landing detected - skipping collision detection, allowing descent");
        return; // Skip collision detection for landing movements
    }
    
    // Check path validity starting from the closest waypoint (from current drone position)
    // Only check a limited lookahead distance to avoid false positives from distant obstacles
    int collision_waypoint_idx = -1;
    if (!check_path_validity_from_current_position_optimized_with_details(current_path_, closest_waypoint_idx, collision_waypoint_idx)) {
        // Add a small delay between collision detection and replan to avoid thrashing
        static auto last_replan_time = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto time_since_last_replan = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_replan_time);
        
        if (time_since_last_replan.count() > 500) { // 500ms minimum between replans
            last_replan_time = now;
            handle_collision_with_continued_tracking(closest_waypoint_idx, collision_waypoint_idx);
        }
    }
}

bool PathPlannerNode::check_path_validity(const std::vector<POSE>& path, int start_idx) {
    if (path.empty() || !planner_) {
        return false;
    }
    
    double step = collision_check_step_;
    
    for (size_t i = start_idx; i < path.size() - 1; i++) {
        // Get current and next waypoint
        POSE current_wp = path[i];
        POSE next_wp = path[i + 1];
        
        // Calculate direction vector
        double dx = next_wp.position.x - current_wp.position.x;
        double dy = next_wp.position.y - current_wp.position.y;
        double dz = next_wp.position.z - current_wp.position.z;
        double segment_length = sqrt(dx*dx + dy*dy + dz*dz);
        
        if (segment_length == 0) continue;
        
        // Normalize direction
        dx /= segment_length;
        dy /= segment_length;
        dz /= segment_length;
        
        // Check points along the segment
        double distance = 0.0;
        while (distance < segment_length) {
            double check_x = current_wp.position.x + dx * distance;
            double check_y = current_wp.position.y + dy * distance;
            double check_z = current_wp.position.z + dz * distance;
            
            // Create state for collision checking
            double state[3] = {check_x, check_y, check_z};
            
            // Check collision
            bool is_valid = planner_->check_state(state);
            
            // Publish visualization marker if enabled
            if (enable_visualization_) {
                geometry_msgs::msg::Point marker_point;
                marker_point.x = check_x;
                marker_point.y = check_y;
                marker_point.z = check_z;
                publish_collision_marker(marker_point, !is_valid);
            }
            
            if (!is_valid) {
                // Special handling for landing: check if we're descending vertically
                bool is_landing_movement = is_vertical_landing_movement(current_wp, next_wp);
                
                if (is_landing_movement) {
                    // For landing movements, skip collision detection completely
                    RCLCPP_WARN(get_logger(), "Landing movement detected - skipping collision check and continuing descent");
                    distance += step;
                    continue;
                } else {
                    // Normal movement - any collision stops the path
                    RCLCPP_WARN(get_logger(), "Collision detected at point [%.3f, %.3f, %.3f] on segment %zu->%zu", 
                               check_x, check_y, check_z, i, i+1);
                    
                    // Save collision position for replan start
                    collision_position_.position.x = current_pose_.position.x;  // Use current drone position as replan start
                    collision_position_.position.y = current_pose_.position.y;
                    collision_position_.position.z = current_pose_.position.z;
                    collision_position_.orientation = current_pose_.orientation;
                    
                    return false;
                }
            }
            
            distance += step;
        }
    }
    
    return true;
}

void PathPlannerNode::request_replan() {
    // Stop current trajectory execution
    path_being_executed_ = false;
    current_path_.clear();
    
    // Publish empty path to clear trajectory interpolator temporarily
    nav_msgs::msg::Path empty_path;
    empty_path.header.stamp = this->get_clock()->now();
    empty_path.header.frame_id = reference_frame_;
    path_pub_->publish(empty_path);
    
    RCLCPP_INFO(get_logger(), "Collision detected! Requesting replan from collision position.");
    
    // Handle replan based on current mode
    if (current_goal_.position.x != 0.0 || current_goal_.position.y != 0.0 || current_goal_.position.z != 0.0) {
        RCLCPP_INFO(get_logger(), "Starting replan from collision position [%.3f, %.3f, %.3f] to goal [%.3f, %.3f, %.3f] (mode: %s)", 
                   collision_position_.position.x, collision_position_.position.y, collision_position_.position.z,
                   current_goal_.position.x, current_goal_.position.y, current_goal_.position.z, current_path_mode_.c_str());
        
        // Handle specific replan logic per mode
        if (current_path_mode_ == "cover" && coverage_active_) {
            // For coverage, restart current segment planning
            plan_segment_to_next_vertex();
        } else {
            // For flyto, circle, and other modes, standard replan
            plan_path_to_goal(current_goal_);
        }
    } else {
        RCLCPP_WARN(get_logger(), "No valid goal for replan");
    }
}

int PathPlannerNode::find_closest_waypoint_index() {
    if (current_path_.empty() || !odometry_received_) {
        return -1;
    }
    
    int closest_idx = -1;
    double min_distance = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < current_path_.size(); i++) {
        double dx = current_path_[i].position.x - current_pose_.position.x;
        double dy = current_path_[i].position.y - current_pose_.position.y;
        double dz = current_path_[i].position.z - current_pose_.position.z;
        double distance = sqrt(dx*dx + dy*dy + dz*dz);
        
        if (distance < min_distance) {
            min_distance = distance;
            closest_idx = static_cast<int>(i);
        }
    }
    
    RCLCPP_DEBUG(get_logger(), "Closest waypoint: %d at distance %.3f m", closest_idx, min_distance);
    return closest_idx;
}

bool PathPlannerNode::check_path_validity_from_current_position(const std::vector<POSE>& path, int closest_waypoint_idx) {
    if (path.empty() || !planner_ || closest_waypoint_idx < 0 || closest_waypoint_idx >= static_cast<int>(path.size())) {
        return false;
    }
    
    double step = collision_check_step_;
    
    // Start checking from current drone position to the closest waypoint
    POSE current_drone_pose;
    current_drone_pose.position.x = current_pose_.position.x;
    current_drone_pose.position.y = current_pose_.position.y;
    current_drone_pose.position.z = current_pose_.position.z;
    
    // Check from current position to closest waypoint
    POSE target_wp = path[closest_waypoint_idx];
    
    double dx = target_wp.position.x - current_drone_pose.position.x;
    double dy = target_wp.position.y - current_drone_pose.position.y;
    double dz = target_wp.position.z - current_drone_pose.position.z;
    double segment_length = sqrt(dx*dx + dy*dy + dz*dz);
    
    if (segment_length > 0) {
        // Normalize direction
        dx /= segment_length;
        dy /= segment_length;
        dz /= segment_length;
        
        // Check points along the segment from current position to closest waypoint
        double distance = 0.0;
        while (distance < segment_length) {
            double check_x = current_drone_pose.position.x + dx * distance;
            double check_y = current_drone_pose.position.y + dy * distance;
            double check_z = current_drone_pose.position.z + dz * distance;
            
            // Create state for collision checking
            double state[3] = {check_x, check_y, check_z};
            
            // Check collision
            bool is_valid = planner_->check_state(state);
            
            // Publish visualization marker if enabled
            if (enable_visualization_) {
                geometry_msgs::msg::Point marker_point;
                marker_point.x = check_x;
                marker_point.y = check_y;
                marker_point.z = check_z;
                publish_collision_marker(marker_point, !is_valid);
            }
            
            if (!is_valid) {
                // Special handling for landing: check if we're descending vertically
                bool is_landing_movement = is_vertical_landing_movement(current_drone_pose, target_wp);
                
                if (is_landing_movement) {
                    // For landing movements, skip collision detection completely
                    RCLCPP_WARN(get_logger(), "Landing movement detected from current position - skipping collision check and continuing descent");
                    distance += step;
                    continue;
                } else {
                    // Normal movement - any collision stops the path
                    RCLCPP_WARN(get_logger(), "Collision detected at point [%.3f, %.3f, %.3f] from current position to waypoint %d", 
                               check_x, check_y, check_z, closest_waypoint_idx);
                    
                    // Save collision position for replan start
                    collision_position_.position.x = current_pose_.position.x;  // Use current drone position as replan start
                    collision_position_.position.y = current_pose_.position.y;
                    collision_position_.position.z = current_pose_.position.z;
                    collision_position_.orientation = current_pose_.orientation;
                    
                    return false;
                }
            }
            
            distance += step;
        }
    }
    
    // Then check the remaining path from closest waypoint onwards
    return check_path_validity(path, closest_waypoint_idx);
}

bool PathPlannerNode::is_vertical_landing_movement(
    const POSE& current_wp,
    const POSE& next_wp)
{
    // Calculate movement vector
    double dx = next_wp.position.x - current_wp.position.x;
    double dy = next_wp.position.y - current_wp.position.y;
    double dz = next_wp.position.z - current_wp.position.z;
    
    // Calculate horizontal and vertical distances
    double horizontal_distance = sqrt(dx * dx + dy * dy);
    double vertical_distance = abs(dz);
    
    // Consider it a vertical landing movement if:
    // 1. Moving downward (negative dz)
    // 2. Vertical component is dominant (more than 2x horizontal)
    // 3. Target altitude is low (below 1 meter, typical landing zone)
    const double vertical_threshold_ratio = 2.0;
    const double landing_altitude_threshold = 1.0;
    
    return (dz < 0) && 
           (vertical_distance > vertical_threshold_ratio * horizontal_distance) &&
           (next_wp.position.z < landing_altitude_threshold);
}

bool PathPlannerNode::check_landing_zone_safety(double x, double y, double z)
{
    // Define landing zone dimensions (drone size + safety margin)
    const double landing_zone_radius = 1.0;  // meters, conservative for safety
    const double vertical_check_steps = 20;   // Number of vertical checks
    
    // Calculate the height range to check (from target to current)
    double check_height_min = z;
    double check_height_max = current_pose_.position.z;
    double height_step = (check_height_max - check_height_min) / vertical_check_steps;
    
    // Check multiple points within the landing zone cylinder
    const int radial_points = 8;  // Points around circumference
    const int radial_rings = 3;   // Concentric rings to check
    
    // Check center column first
    for (int h = 0; h <= vertical_check_steps; h++) {
        double check_z = check_height_min + h * height_step;
        
        // Check center point
        double state[3] = {x, y, check_z};
        
        if (!planner_->check_state(state)) {
            RCLCPP_WARN(get_logger(), "Landing zone unsafe: obstacle at center [%.2f, %.2f, %.2f]", 
                       x, y, check_z);
            return false;
        }
    }
    
    // Check radial points in landing zone
    for (int ring = 1; ring <= radial_rings; ring++) {
        double ring_radius = (landing_zone_radius * ring) / radial_rings;
        
        for (int point = 0; point < radial_points; point++) {
            double angle = (2.0 * M_PI * point) / radial_points;
            double check_x = x + ring_radius * cos(angle);
            double check_y = y + ring_radius * sin(angle);
            
            // Check this radial point at multiple heights
            for (int h = 0; h <= vertical_check_steps; h++) {
                double check_z = check_height_min + h * height_step;
                
                double state[3] = {check_x, check_y, check_z};
                
                if (!planner_->check_state(state)) {
                    RCLCPP_DEBUG(get_logger(), "Landing zone obstacle at [%.2f, %.2f, %.2f] (ring %d)", 
                               check_x, check_y, check_z, ring);
                    return false;
                }
            }
        }
    }
    
    RCLCPP_INFO(get_logger(), "Landing zone safe: cleared cylinder radius %.1fm from [%.2f, %.2f] down to %.2f", 
               landing_zone_radius, x, y, z);
    return true;
}

bool PathPlannerNode::check_path_validity_from_current_position_optimized(const std::vector<POSE>& path, int start_idx) {
    if (path.empty() || !planner_) {
        return false;
    }
    
    // Only check a limited lookahead distance to reduce false positives
    double max_lookahead_distance = collision_lookahead_distance_;
    double current_distance = 0.0;
    
    double step = collision_check_step_;
    
    for (size_t i = start_idx; i < path.size() - 1 && current_distance < max_lookahead_distance; i++) {
        // Get current and next waypoint
        POSE current_wp = path[i];
        POSE next_wp = path[i + 1];
        
        // Calculate direction vector and segment length
        double dx = next_wp.position.x - current_wp.position.x;
        double dy = next_wp.position.y - current_wp.position.y;
        double dz = next_wp.position.z - current_wp.position.z;
        double segment_length = sqrt(dx*dx + dy*dy + dz*dz);
        
        if (segment_length == 0) continue;
        
        // Update total distance
        current_distance += segment_length;
        if (current_distance > max_lookahead_distance) {
            // Only check partial segment up to max lookahead
            segment_length = segment_length - (current_distance - max_lookahead_distance);
        }
        
        // Normalize direction
        dx /= (segment_length > 0 ? segment_length : 1.0);
        dy /= (segment_length > 0 ? segment_length : 1.0);
        dz /= (segment_length > 0 ? segment_length : 1.0);
        
        // Check points along the segment with increased step size for efficiency
        double check_distance = 0.0;
        while (check_distance < segment_length) {
            double check_x = current_wp.position.x + dx * check_distance;
            double check_y = current_wp.position.y + dy * check_distance;
            double check_z = current_wp.position.z + dz * check_distance;
            
            // Create state for collision checking
            double state[3] = {check_x, check_y, check_z};
            
            // Check collision
            bool is_valid = planner_->check_state(state);
            
            // Publish visualization marker if enabled
            if (enable_visualization_) {
                geometry_msgs::msg::Point marker_point;
                marker_point.x = check_x;
                marker_point.y = check_y;
                marker_point.z = check_z;
                publish_collision_marker(marker_point, !is_valid);
            }
            
            if (!is_valid) {
                // Special handling for landing: check if we're descending vertically
                bool is_landing_movement = is_vertical_landing_movement(current_wp, next_wp);
                
                if (is_landing_movement) {
                    // For landing movements, skip collision detection completely
                    RCLCPP_DEBUG(get_logger(), "Landing movement detected - skipping collision check and continuing descent");
                    check_distance += step;
                    continue;
                } else {
                    // Normal movement - collision detected within lookahead range
                    RCLCPP_WARN(get_logger(), "Collision detected at point [%.3f, %.3f, %.3f] within %.1fm lookahead on segment %zu->%zu", 
                               check_x, check_y, check_z, max_lookahead_distance, i, i+1);
                    
                    // Save collision position for replan start
                    collision_position_.position.x = current_pose_.position.x;
                    collision_position_.position.y = current_pose_.position.y;
                    collision_position_.position.z = current_pose_.position.z;
                    collision_position_.orientation = current_pose_.orientation;
                    
                    return false;
                }
            }
            
            check_distance += step;
        }
    }
    
    return true; // No collision detected within lookahead range
}

bool PathPlannerNode::check_path_validity_from_current_position_optimized_with_details(const std::vector<POSE>& path, int start_idx, int& collision_waypoint_idx) {
    collision_waypoint_idx = -1; // Initialize to no collision
    
    if (path.empty() || !planner_) {
        return false;
    }
    
    // Only check a limited lookahead distance to reduce false positives
    double max_lookahead_distance = collision_lookahead_distance_;
    double current_distance = 0.0;
    
    double step = collision_check_step_;
    
    for (size_t i = start_idx; i < path.size() - 1 && current_distance < max_lookahead_distance; i++) {
        // Get current and next waypoint
        POSE current_wp = path[i];
        POSE next_wp = path[i + 1];
        
        // Calculate direction vector and segment length
        double dx = next_wp.position.x - current_wp.position.x;
        double dy = next_wp.position.y - current_wp.position.y;
        double dz = next_wp.position.z - current_wp.position.z;
        double segment_length = sqrt(dx*dx + dy*dy + dz*dz);
        
        if (segment_length == 0) continue;
        
        // Update total distance
        current_distance += segment_length;
        if (current_distance > max_lookahead_distance) {
            // Only check partial segment up to max lookahead
            segment_length = segment_length - (current_distance - max_lookahead_distance);
        }
        
        // Normalize direction
        dx /= (segment_length > 0 ? segment_length : 1.0);
        dy /= (segment_length > 0 ? segment_length : 1.0);
        dz /= (segment_length > 0 ? segment_length : 1.0);
        
        // Check points along the segment with increased step size for efficiency
        double check_distance = 0.0;
        while (check_distance < segment_length) {
            double check_x = current_wp.position.x + dx * check_distance;
            double check_y = current_wp.position.y + dy * check_distance;
            double check_z = current_wp.position.z + dz * check_distance;
            
            // Create state for collision checking
            double state[3] = {check_x, check_y, check_z};
            
            // Check collision
            bool is_valid = planner_->check_state(state);
            
            // Publish visualization marker if enabled
            if (enable_visualization_) {
                geometry_msgs::msg::Point marker_point;
                marker_point.x = check_x;
                marker_point.y = check_y;
                marker_point.z = check_z;
                publish_collision_marker(marker_point, !is_valid);
            }
            
            if (!is_valid) {
                // Special handling for landing: check if we're descending vertically
                bool is_landing_movement = is_vertical_landing_movement(current_wp, next_wp);
                
                if (is_landing_movement) {
                    // For landing movements, skip collision detection completely
                    RCLCPP_DEBUG(get_logger(), "Landing movement detected - skipping collision check and continuing descent");
                    check_distance += step;
                    continue;
                } else {
                    // Normal movement - collision detected within lookahead range
                    collision_waypoint_idx = static_cast<int>(i); // Store collision waypoint index
                    RCLCPP_WARN(get_logger(), "Collision detected at point [%.3f, %.3f, %.3f] within %.1fm lookahead on segment %zu->%zu", 
                               check_x, check_y, check_z, max_lookahead_distance, i, i+1);
                    
                    // Save collision position for replan start
                    collision_position_.position.x = current_pose_.position.x;
                    collision_position_.position.y = current_pose_.position.y;
                    collision_position_.position.z = current_pose_.position.z;
                    collision_position_.orientation = current_pose_.orientation;
                    
                    return false;
                }
            }
            
            check_distance += step;
        }
    }
    
    return true; // No collision detected within lookahead range
}

void PathPlannerNode::handle_collision_with_continued_tracking(int current_waypoint_idx, int collision_waypoint_idx) {
    if (collision_waypoint_idx <= current_waypoint_idx || collision_waypoint_idx >= static_cast<int>(current_path_.size())) {
        // Collision is too close or invalid, use immediate stop
        RCLCPP_WARN(get_logger(), "Collision too close! Stopping trajectory immediately and requesting replan.");
        request_replan();
        return;
    }
    
    // Calculate safe stopping waypoint (a few waypoints before collision)
    int safety_buffer_waypoints = std::max(1, static_cast<int>(0.5 / collision_check_step_)); // ~0.5m buffer
    int safe_stop_waypoint_idx = std::max(current_waypoint_idx + 1, collision_waypoint_idx - safety_buffer_waypoints);
    
    if (safe_stop_waypoint_idx >= collision_waypoint_idx) {
        // Not enough buffer space, immediate stop
        RCLCPP_WARN(get_logger(), "Insufficient buffer space for safe stop! Stopping trajectory immediately.");
        request_replan();
        return;
    }
    
    // Create truncated path up to safe stopping point
    std::vector<POSE> safe_path(current_path_.begin(), current_path_.begin() + safe_stop_waypoint_idx + 1);
    
    // Publish truncated path to allow continued tracking to safe point
    nav_msgs::msg::Path safe_path_msg = poses_to_path(safe_path);
    path_pub_->publish(safe_path_msg);
    
    RCLCPP_INFO(get_logger(), "Collision ahead! Continuing tracking to safe waypoint %d (%.2fm before obstacle), starting background replan...", 
               safe_stop_waypoint_idx, 
               (collision_waypoint_idx - safe_stop_waypoint_idx) * collision_check_step_);
    
    // Start background replanning from safe stop point to goal
    // NOTE: We DO NOT publish the replanned path immediately - just calculate it for later use
    if (current_goal_.position.x != 0.0 || current_goal_.position.y != 0.0 || current_goal_.position.z != 0.0) {
        RCLCPP_INFO(get_logger(), "Planning new path from safe position to goal [%.3f, %.3f, %.3f] (mode: %s)", 
                   current_goal_.position.x, current_goal_.position.y, current_goal_.position.z, current_path_mode_.c_str());
        
        // Set replan starting position to safe waypoint
        geometry_msgs::msg::Pose safe_replan_start;
        safe_replan_start.position.x = safe_path.back().position.x;
        safe_replan_start.position.y = safe_path.back().position.y;
        safe_replan_start.position.z = safe_path.back().position.z;
        safe_replan_start.orientation.w = safe_path.back().orientation.w;
        safe_replan_start.orientation.x = safe_path.back().orientation.x;
        safe_replan_start.orientation.y = safe_path.back().orientation.y;
        safe_replan_start.orientation.z = safe_path.back().orientation.z;
        
        // Store backup path information for background replanning
        backup_current_path_ = current_path_;
        backup_current_goal_ = current_goal_;
        backup_current_mode_ = current_path_mode_;
        
        // Create a timer to execute background replanning without immediately publishing
        if (!background_replan_timer_) {
            background_replan_timer_ = create_wall_timer(
                std::chrono::milliseconds(100), // Short delay to allow trajectory to advance
                [this, safe_replan_start]() {
                    execute_background_replan(safe_replan_start);
                });
        }
    } else {
        RCLCPP_WARN(get_logger(), "No valid goal for background replan");
    }
}

void PathPlannerNode::execute_background_replan(const geometry_msgs::msg::Pose& replan_start_pose) {
    // Stop the timer to prevent repeated calls
    if (background_replan_timer_) {
        background_replan_timer_->cancel();
        background_replan_timer_.reset();
    }
    
    RCLCPP_INFO(get_logger(), "Executing background replan from safe position");
    
    // Temporarily override current pose for replanning
    geometry_msgs::msg::Pose original_pose = current_pose_;
    current_pose_ = replan_start_pose;
    
    // Store original path state
    std::vector<POSE> original_path = current_path_;
    geometry_msgs::msg::Pose original_goal = current_goal_;
    std::string original_mode = current_path_mode_;
    
    // Restore backed up goal and mode for replanning
    current_goal_ = backup_current_goal_;
    current_path_mode_ = backup_current_mode_;
    
    bool replan_success = false;
    
    // Handle specific replan logic per mode
    if (backup_current_mode_ == "cover" && coverage_active_) {
        // For coverage, restart current segment planning
        plan_segment_to_next_vertex();
        replan_success = !current_path_.empty();
    } else {
        // For flyto, circle, and other modes, standard replan
        plan_path_to_goal(backup_current_goal_);
        replan_success = !current_path_.empty();
    }
    
    if (replan_success) {
        RCLCPP_INFO(get_logger(), "Background replan successful! New path has %zu waypoints", current_path_.size());
        // The new path is already stored in current_path_ and will be published by plan_path_to_goal
        // Now we can safely publish it as the drone should have reached the safe point
        nav_msgs::msg::Path replanned_path_msg = poses_to_path(current_path_);
        path_pub_->publish(replanned_path_msg);
    } else {
        RCLCPP_WARN(get_logger(), "Background replan failed! Restoring original path state");
        // Restore original state if replanning failed
        current_path_ = original_path;
        current_goal_ = original_goal;
        current_path_mode_ = original_mode;
    }
    
    // Restore original pose
    current_pose_ = original_pose;
}

void PathPlannerNode::clear_navigation_state() {
    // Clear the current goal and reset counters
    current_goal_.position.x = 0.0;
    current_goal_.position.y = 0.0;
    current_goal_.position.z = 0.0;
    current_replan_attempts_ = 0;
    coverage_replan_attempts_ = 0;
    coverage_active_ = false;
    
    // Clear path execution state
    path_being_executed_ = false;
    current_path_.clear();
    
    // Publish empty path to stop trajectory execution
    nav_msgs::msg::Path empty_path;
    empty_path.header.stamp = this->get_clock()->now();
    empty_path.header.frame_id = reference_frame_;
    path_pub_->publish(empty_path);
    raw_path_pub_->publish(empty_path);
    optimized_path_pub_->publish(empty_path);
    
    planner_status_ = "MAX_REPLAN_EXCEEDED";
    RCLCPP_WARN(get_logger(), "Navigation cleared. Send a new goal via: ros2 topic pub /move_base_simple/goal geometry_msgs/msg/PoseStamped ...");
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PathPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
