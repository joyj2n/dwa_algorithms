#include <memory>
#include <string>
#include <vector>
#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

#include "dwa_planner_cpp/dwa_planner.hpp"
#include "dwa_planner_cpp/utils/npy_loader.hpp"
#include "dwa_planner_cpp/utils/visualization.hpp"

using namespace std::chrono_literals;

namespace dwa_planner_cpp {

class DWAPlannerNode : public rclcpp::Node {
public:
    DWAPlannerNode() : Node("dwa_planner_node") {
        // 파라미터 선언 및 로드
        this->declare_parameter("max_speed", 3.0);
        this->declare_parameter("min_speed", 0.5);
        this->declare_parameter("max_accel", 3.0);
        this->declare_parameter("max_decel", 3.0);
        this->declare_parameter("max_steer_angle", 0.4);
        this->declare_parameter("max_steer_angle_rate", 0.5);
        this->declare_parameter("wheelbase", 0.325);
        this->declare_parameter("dt", 0.1);
        this->declare_parameter("predict_time", 1.0);
        this->declare_parameter("num_v_samples", 10);
        this->declare_parameter("num_w_samples", 20);
        this->declare_parameter("obstacle_weight", 1.0);
        this->declare_parameter("goal_weight", 1.0);
        this->declare_parameter("heading_weight", 1.0);
        this->declare_parameter("velocity_weight", 1.0);
        this->declare_parameter("path_weight", 1.0);
        this->declare_parameter("robot_radius", 0.2);
        this->declare_parameter("safety_dist", 0.5);
        this->declare_parameter("publish_trajectories", true);
        this->declare_parameter("max_trajectories_to_publish", 10);
        this->declare_parameter("path_file", "");

        // 파라미터 가져오기
        DWAParameters params;
        params.max_speed = this->get_parameter("max_speed").as_double();
        params.min_speed = this->get_parameter("min_speed").as_double();
        params.max_accel = this->get_parameter("max_accel").as_double();
        params.max_decel = this->get_parameter("max_decel").as_double();
        params.max_steer_angle = this->get_parameter("max_steer_angle").as_double();
        params.max_steer_angle_rate = this->get_parameter("max_steer_angle_rate").as_double();
        params.wheelbase = this->get_parameter("wheelbase").as_double();
        params.dt = this->get_parameter("dt").as_double();
        params.predict_time = this->get_parameter("predict_time").as_double();
        params.num_v_samples = this->get_parameter("num_v_samples").as_int();
        params.num_w_samples = this->get_parameter("num_w_samples").as_int();
        params.obstacle_weight = this->get_parameter("obstacle_weight").as_double();
        params.goal_weight = this->get_parameter("goal_weight").as_double();
        params.heading_weight = this->get_parameter("heading_weight").as_double();
        params.velocity_weight = this->get_parameter("velocity_weight").as_double();
        params.path_weight = this->get_parameter("path_weight").as_double();
        params.robot_radius = this->get_parameter("robot_radius").as_double();
        params.safety_dist = this->get_parameter("safety_dist").as_double();
        params.publish_trajectories = this->get_parameter("publish_trajectories").as_bool();
        params.max_trajectories_to_publish = this->get_parameter("max_trajectories_to_publish").as_int();
        
        // 경로 파일 파라미터
        std::string path_file = this->get_parameter("path_file").as_string();
        if (path_file.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Path file parameter is not set. Please provide a valid .npy file.");
            rclcpp::shutdown();
            return;
        }
        
        // 경로 파일 로드
        global_path_ = utils::NPYLoader::loadPath(path_file);
        if (global_path_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to load path from file: %s", path_file.c_str());
            rclcpp::shutdown();
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "Loaded global path with %zu points from %s", 
                    global_path_.size(), path_file.c_str());
        
        // DWA 플래너 초기화
        dwa_planner_ = std::make_unique<DWAPlanner>(params);
        
        // 토픽 구독
        odom_subscription_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/pf/pose/odom", 10, 
            std::bind(&DWAPlannerNode::odomCallback, this, std::placeholders::_1));
            
        // 라이다 데이터 구독
        scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, 
            std::bind(&DWAPlannerNode::scanCallback, this, std::placeholders::_1));
        
        // 퍼블리셔
        drive_publisher_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive", 10);
        global_path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("/global_path", 10);
        trajectories_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/dwa_trajectories", 10);
        obstacle_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/obstacles", 10);
        
        // 글로벌 경로 발행
        publishGlobalPath();
        
        // 타이머 설정 - 제어 루프
        timer_ = this->create_wall_timer(
            100ms, std::bind(&DWAPlannerNode::controlLoop, this));
        
        RCLCPP_INFO(this->get_logger(), "DWA Planner node initialized successfully");
    }

private:
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        
        // 쿼터니언에서 요 각도 추출
        double roll, pitch, yaw;
        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        current_yaw_ = yaw;
        
        // 속도 계산
        double vx = msg->twist.twist.linear.x;
        double vy = msg->twist.twist.linear.y;
        current_v_ = std::sqrt(vx*vx + vy*vy);
        
        have_odom_ = true;
    }
    
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // 라이다 데이터를 DWA 플래너에 전달
        dwa_planner_->setLaserScan(msg);
        latest_scan_ = msg;
        have_scan_ = true;
        
        // 장애물 시각화 (선택적)
        publishObstacles();
    }
    
    void controlLoop() {
        if (!have_odom_ || global_path_.empty()) {
            return;
        }
        
        // 현재 차량 상태
        State current_state(current_x_, current_y_, current_yaw_, current_v_, current_steer_);
        
        // DWA 알고리즘으로 최적 제어 입력 계산
        Control control = dwa_planner_->computeControl(current_state, global_path_);
        
        // 제어 명령 발행
        publishDriveCommand(control);
        
        // 궤적 시각화
        if (this->get_parameter("publish_trajectories").as_bool()) {
            publishTrajectories();
        }
        
        current_steer_ = control.steer; // 현재 조향각 업데이트
        
        // 로그 출력
        RCLCPP_INFO(this->get_logger(), "Control: v=%.2f, steer=%.2f", control.v, control.steer);
    }
    
    void publishDriveCommand(const Control& control) {
        auto drive_msg = std::make_unique<ackermann_msgs::msg::AckermannDriveStamped>();
        drive_msg->header.stamp = this->now();
        drive_msg->header.frame_id = "base_link";
        drive_msg->drive.speed = control.v;
        drive_msg->drive.steering_angle = control.steer;
        drive_msg->drive.steering_angle_velocity = 0.5;  // 상수로 설정
        
        drive_publisher_->publish(std::move(drive_msg));
    }
    
    void publishGlobalPath() {
        auto path_msg = utils::Visualization::createGlobalPathMsg(global_path_);
        path_msg.header.stamp = this->now();
        
        global_path_publisher_->publish(path_msg);
        RCLCPP_INFO(this->get_logger(), "Published global path");
    }
    
    void publishTrajectories() {
        auto markers_msg = utils::Visualization::createTrajectoryMarkersMsg(
            dwa_planner_->getCandidateTrajectories(),
            dwa_planner_->getBestTrajectory(),
            this->get_parameter("max_trajectories_to_publish").as_int());
        
        // 각 마커의 타임스탬프 설정
        auto now = this->now();
        for (auto& marker : markers_msg.markers) {
            marker.header.stamp = now;
        }
        
        trajectories_publisher_->publish(markers_msg);
    }
    
    void publishObstacles() {
        if (!have_scan_) {
            return;
        }
        
        visualization_msgs::msg::MarkerArray markers;
        
        // 기존 마커 삭제를 위한 마커 추가
        visualization_msgs::msg::Marker delete_marker;
        delete_marker.header.frame_id = latest_scan_->header.frame_id;
        delete_marker.header.stamp = this->now();
        delete_marker.ns = "obstacles";
        delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back(delete_marker);
        
        // 장애물 마커 생성
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = latest_scan_->header.frame_id;
        marker.header.stamp = this->now();
        marker.ns = "obstacles";
        marker.type = visualization_msgs::msg::Marker::POINTS;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;
        marker.id = 0;
        
        float angle_min = latest_scan_->angle_min;
        float angle_increment = latest_scan_->angle_increment;
        
        for (size_t i = 0; i < latest_scan_->ranges.size(); ++i) {
            float range = latest_scan_->ranges[i];
            
            // 유효한 범위 데이터만 사용
            if (std::isfinite(range) && range > latest_scan_->range_min && range < latest_scan_->range_max) {
                float angle = angle_min + i * angle_increment;
                
                // 극좌표계를 직교좌표계로 변환
                float x = range * std::cos(angle);
                float y = range * std::sin(angle);
                
                geometry_msgs::msg::Point p;
                p.x = x;
                p.y = y;
                p.z = 0.0;
                
                marker.points.push_back(p);
            }
        }
        
        markers.markers.push_back(marker);
        obstacle_publisher_->publish(markers);
    }

private:
    // DWA 플래너
    std::unique_ptr<DWAPlanner> dwa_planner_;
    
    // 구독
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
    
    // 발행
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr trajectories_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacle_publisher_;
    
    // 타이머
    rclcpp::TimerBase::SharedPtr timer_;
    
    // 글로벌 경로
    std::vector<Eigen::Vector2d> global_path_;
    
    // 현재 상태
    double current_x_ = 0.0;
    double current_y_ = 0.0;
    double current_yaw_ = 0.0;
    double current_v_ = 0.0;
    double current_steer_ = 0.0;
    bool have_odom_ = false;
    bool have_scan_ = false;
    
    // 최신 라이다 스캔
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
};

} // namespace dwa_planner_cpp

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<dwa_planner_cpp::DWAPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
