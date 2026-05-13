#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

class VehicleState {
public:
    double x;
    double y;
    double yaw;
    double v;
    double steering;

    VehicleState() : x(0.0), y(0.0), yaw(0.0), v(0.0), steering(0.0) {}
    
    VehicleState(double x_, double y_, double yaw_, double v_, double steering_)
        : x(x_), y(y_), yaw(yaw_), v(v_), steering(steering_) {}
};

class Trajectory {
public:
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> yaw;
    std::vector<double> v;
    std::vector<double> steering;
    double cost;

    Trajectory() : cost(std::numeric_limits<double>::max()) {}
};

class DWACoreNode : public rclcpp::Node {
public:
    DWACoreNode() : Node("dwa_core_node") {
        // Declare parameters
        declare_parameters();
        
        // Load parameters
        load_parameters();
        
        // Create publishers
        trajectory_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "trajectory", 1);
            
        dwa_trajectory_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "dwa_trajectory", 1);
        
        // Create subscribers
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, std::bind(&DWACoreNode::odom_callback, this, _1));
            
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "goal_point", 10, std::bind(&DWACoreNode::goal_callback, this, _1));
            
        trajectory_request_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "trajectory_request", 10, std::bind(&DWACoreNode::trajectory_request_callback, this, _1));
        
        // Create timer for control loop
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate_)),
            std::bind(&DWACoreNode::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "DWA Core Node initialized");
    }

private:
    // Publishers
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr dwa_trajectory_pub_;
    
    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trajectory_request_sub_;
    
    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
    
    // Current state
    VehicleState current_state_;
    
    // Goal point
    std::vector<double> goal_point_{0.0, 0.0};
    
    // Obstacles
    std::vector<std::vector<double>> obstacles_;
    
    // Parameters
    double update_rate_;
    double max_speed_;
    double min_speed_;
    double max_accel_;
    double max_steering_;
    double max_steering_rate_;
    double dt_;
    double predict_time_;
    std::string global_frame_;
    
    // Cost weights
    double goal_weight_;
    double speed_weight_;
    double obstacle_weight_;
    double steering_weight_;
    
    // Kinematic bicycle model parameters
    double wheelbase_;
    
    void declare_parameters() {
        this->declare_parameter("update_rate", 20.0);
        this->declare_parameter("max_speed", 5.0);
        this->declare_parameter("min_speed", 0.0);
        this->declare_parameter("max_accel", 2.0);
        this->declare_parameter("max_steering", 0.5);
        this->declare_parameter("max_steering_rate", 1.0);
        this->declare_parameter("dt", 0.1);
        this->declare_parameter("predict_time", 2.0);
        this->declare_parameter("global_frame", "map");
        
        // Cost weights
        this->declare_parameter("goal_weight", 1.0);
        this->declare_parameter("speed_weight", 0.5);
        this->declare_parameter("obstacle_weight", 1.0);
        this->declare_parameter("steering_weight", 0.5);
        
        // Vehicle parameters
        this->declare_parameter("wheelbase", 0.3);
    }
    
    void load_parameters() {
        update_rate_ = this->get_parameter("update_rate").as_double();
        max_speed_ = this->get_parameter("max_speed").as_double();
        min_speed_ = this->get_parameter("min_speed").as_double();
        max_accel_ = this->get_parameter("max_accel").as_double();
        max_steering_ = this->get_parameter("max_steering").as_double();
        max_steering_rate_ = this->get_parameter("max_steering_rate").as_double();
        dt_ = this->get_parameter("dt").as_double();
        predict_time_ = this->get_parameter("predict_time").as_double();
        global_frame_ = this->get_parameter("global_frame").as_string();
        
        // Cost weights
        goal_weight_ = this->get_parameter("goal_weight").as_double();
        speed_weight_ = this->get_parameter("speed_weight").as_double();
        obstacle_weight_ = this->get_parameter("obstacle_weight").as_double();
        steering_weight_ = this->get_parameter("steering_weight").as_double();
        
        // Vehicle parameters
        wheelbase_ = this->get_parameter("wheelbase").as_double();
    }
    
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // Extract position
        current_state_.x = msg->pose.pose.position.x;
        current_state_.y = msg->pose.pose.position.y;
        
        // Extract yaw from quaternion
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_state_.yaw = yaw;
        
        // Extract velocity
        current_state_.v = std::sqrt(
            msg->twist.twist.linear.x * msg->twist.twist.linear.x +
            msg->twist.twist.linear.y * msg->twist.twist.linear.y);
        
        // Steering angle not available from odom, keep last value
    }
    
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        goal_point_[0] = msg->pose.position.x;
        goal_point_[1] = msg->pose.position.y;
        
        // Trigger trajectory calculation
        calculate_trajectory();
    }
    
    void trajectory_request_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        // Extract goal point from message
        goal_point_[0] = msg->pose.position.x;
        goal_point_[1] = msg->pose.position.y;
        
        // Extract yaw from quaternion (contains vehicle state info)
        tf2::Quaternion q(
            msg->pose.orientation.x,
            msg->pose.orientation.y,
            msg->pose.orientation.z,
            msg->pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        
        RCLCPP_INFO(this->get_logger(), "Received trajectory request for goal (%.2f, %.2f)", 
                   goal_point_[0], goal_point_[1]);
        
        // Trigger trajectory calculation immediately
        calculate_trajectory();
    }
    
    void timer_callback() {
        // Periodic trajectory calculation
        if (!goal_point_.empty()) {
            calculate_trajectory();
        }
    }
    
    void calculate_trajectory() {
        // Generate dynamic window
        double v_min = std::max(min_speed_, current_state_.v - max_accel_ * dt_);
        double v_max = std::min(max_speed_, current_state_.v + max_accel_ * dt_);
        double delta_min = std::max(-max_steering_, current_state_.steering - max_steering_rate_ * dt_);
        double delta_max = std::min(max_steering_, current_state_.steering + max_steering_rate_ * dt_);
        
        // Discretize dynamic window
        const int v_samples = 5;
        const int delta_samples = 7;
        std::vector<double> v_list(v_samples);
        std::vector<double> delta_list(delta_samples);
        
        for (int i = 0; i < v_samples; i++) {
            v_list[i] = v_min + i * (v_max - v_min) / std::max(1, v_samples - 1);
        }
        
        for (int i = 0; i < delta_samples; i++) {
            delta_list[i] = delta_min + i * (delta_max - delta_min) / std::max(1, delta_samples - 1);
        }
        
        // Calculate all trajectories
        std::vector<Trajectory> trajectories;
        for (const double& v : v_list) {
            for (const double& delta : delta_list) {
                Trajectory traj = generate_trajectory(current_state_, v, delta);
                calculate_trajectory_cost(traj);
                trajectories.push_back(traj);
            }
        }
        
        // Find best trajectory
        auto best_traj_it = std::min_element(
            trajectories.begin(), trajectories.end(),
            [](const Trajectory& a, const Trajectory& b) { return a.cost < b.cost; });
        
        if (best_traj_it != trajectories.end()) {
            // Publish best trajectory
            publish_trajectory(*best_traj_it);
        }
    }
    
    Trajectory generate_trajectory(const VehicleState& init_state, double v, double delta) {
        Trajectory trajectory;
        
        // Initialize trajectory with initial state
        trajectory.x.push_back(init_state.x);
        trajectory.y.push_back(init_state.y);
        trajectory.yaw.push_back(init_state.yaw);
        trajectory.v.push_back(v);
        trajectory.steering.push_back(delta);
        
        // Current state for simulation
        VehicleState state = init_state;
        state.v = v;
        state.steering = delta;
        
        // Simulate trajectory
        double t = 0.0;
        while (t < predict_time_) {
            // Update state using kinematic bicycle model
            state = update_state(state, v, delta);
            
            // Add state to trajectory
            trajectory.x.push_back(state.x);
            trajectory.y.push_back(state.y);
            trajectory.yaw.push_back(state.yaw);
            trajectory.v.push_back(v);
            trajectory.steering.push_back(delta);
            
            t += dt_;
        }
        
        return trajectory;
    }
    
    VehicleState update_state(const VehicleState& state, double v, double delta) {
        VehicleState next_state;
        
        // Kinematic bicycle model
        next_state.x = state.x + v * std::cos(state.yaw) * dt_;
        next_state.y = state.y + v * std::sin(state.yaw) * dt_;
        next_state.yaw = state.yaw + v / wheelbase_ * std::tan(delta) * dt_;
        next_state.v = v;
        next_state.steering = delta;
        
        return next_state;
    }
    
    void calculate_trajectory_cost(Trajectory& trajectory) {
        // Calculate to-goal cost
        double goal_cost = calculate_goal_cost(trajectory);
        
        // Calculate speed cost
        double speed_cost = calculate_speed_cost(trajectory);
        
        // Calculate obstacle cost
        double obstacle_cost = calculate_obstacle_cost(trajectory);
        
        // Calculate steering cost
        double steering_cost = calculate_steering_cost(trajectory);
        
        // Calculate total cost
        trajectory.cost = 
            goal_weight_ * goal_cost +
            speed_weight_ * speed_cost +
            obstacle_weight_ * obstacle_cost +
            steering_weight_ * steering_cost;
    }
    
    double calculate_goal_cost(const Trajectory& trajectory) {
        // Cost based on distance to goal at final point
        double dx = trajectory.x.back() - goal_point_[0];
        double dy = trajectory.y.back() - goal_point_[1];
        double goal_dist = std::sqrt(dx * dx + dy * dy);
        
        return goal_dist;
    }
    
    double calculate_speed_cost(const Trajectory& trajectory) {
        // Cost for slow speeds
        return max_speed_ - trajectory.v[0];
    }
    
    double calculate_obstacle_cost(const Trajectory& trajectory) {
        // Check collision with obstacles
        double min_dist = std::numeric_limits<double>::max();
        
        for (size_t i = 0; i < trajectory.x.size(); i++) {
            double traj_x = trajectory.x[i];
            double traj_y = trajectory.y[i];
            
            for (const auto& obstacle : obstacles_) {
                double ox = obstacle[0];
                double oy = obstacle[1];
                
                double dist = std::sqrt(
                    std::pow(traj_x - ox, 2) + 
                    std::pow(traj_y - oy, 2));
                
                if (dist < min_dist) {
                    min_dist = dist;
                }
                
                // Check for collision
                if (dist < 0.3) {  // Robot radius
                    return std::numeric_limits<double>::max();
                }
            }
        }
        
        // Return inverse of minimum distance to obstacles
        if (obstacles_.empty()) {
            return 0.0;
        } else {
            return 1.0 / std::max(0.1, min_dist);
        }
    }
    
    double calculate_steering_cost(const Trajectory& trajectory) {
        // Cost for large steering angles
        return std::abs(trajectory.steering[0]);
    }
    
    void publish_trajectory(const Trajectory& trajectory) {
        // Create Path message
        nav_msgs::msg::Path path_msg;
        path_msg.header.stamp = this->now();
        path_msg.header.frame_id = global_frame_;
        
        // Fill path data
        path_msg.poses.resize(trajectory.x.size());
        
        for (size_t i = 0; i < trajectory.x.size(); i++) {
            path_msg.poses[i].header = path_msg.header;
            path_msg.poses[i].pose.position.x = trajectory.x[i];
            path_msg.poses[i].pose.position.y = trajectory.y[i];
            path_msg.poses[i].pose.position.z = 0.0;
            
            // Convert yaw to quaternion
            tf2::Quaternion q;
            q.setRPY(0, 0, trajectory.yaw[i]);
            path_msg.poses[i].pose.orientation = tf2::toMsg(q);
        }
        
        // Publish Path message
        trajectory_pub_->publish(path_msg);
        
        // Create specialized trajectory message for dwa_trajectory
        auto dwa_traj_msg = std::make_unique<nav_msgs::msg::Path>();
        dwa_traj_msg->header = path_msg.header;
        
        // Fill trajectory data
        dwa_traj_msg->poses.resize(trajectory.x.size());
        
        for (size_t i = 0; i < trajectory.x.size(); i++) {
            dwa_traj_msg->poses[i].header = path_msg.header;
            dwa_traj_msg->poses[i].pose.position.x = trajectory.x[i];
            dwa_traj_msg->poses[i].pose.position.y = trajectory.y[i];
            
            // Store velocity in position.z for the first point (control command)
            if (i == 0) {
                dwa_traj_msg->poses[i].pose.position.z = trajectory.v[i];
            } else {
                dwa_traj_msg->poses[i].pose.position.z = 0.0;
            }
            
            // Convert yaw to quaternion
            tf2::Quaternion q;
            q.setRPY(0, 0, trajectory.yaw[i]);
            dwa_traj_msg->poses[i].pose.orientation = tf2::toMsg(q);
            
            // Store steering angle in orientation.w for the first point
            if (i == 0) {
                // We'll overwrite the quaternion's w component with the steering value
                // This isn't proper usage of a quaternion, but works for passing data
                dwa_traj_msg->poses[i].pose.orientation.w = trajectory.steering[i];
            }
        }
        
        // Publish DWATrajectory message
        dwa_trajectory_pub_->publish(std::move(dwa_traj_msg));
        
        RCLCPP_DEBUG(this->get_logger(), "Published trajectory with %zu points", trajectory.x.size());
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DWACoreNode>());
    rclcpp::shutdown();
    return 0;
} 