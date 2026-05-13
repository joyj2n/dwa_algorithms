#ifndef DWA_PLANNER_HPP
#define DWA_PLANNER_HPP

#include <vector>
#include <cmath>
#include <memory>
#include <Eigen/Dense>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace dwa_planner_cpp {

struct DWAParameters {
    // 로봇 파라미터
    double max_speed;
    double min_speed;
    double max_accel;
    double max_decel;
    double max_steer_angle;
    double max_steer_angle_rate;
    double wheelbase;
    
    // DWA 파라미터
    double dt;
    double predict_time;
    int num_v_samples;
    int num_w_samples;
    
    // 비용 가중치
    double obstacle_weight;
    double goal_weight;
    double heading_weight;
    double velocity_weight;
    double path_weight;
    
    // 장애물 파라미터
    double robot_radius;  // 로봇 반경 (충돌 검사용)
    double safety_dist;   // 장애물로부터의 안전 거리
    
    // 디버깅/시각화 설정
    bool publish_trajectories;
    int max_trajectories_to_publish;
};

struct State {
    double x;         // 위치 x
    double y;         // 위치 y
    double yaw;       // 방향(회전각)
    double v;         // 선속도
    double steer;     // 조향각

    State() : x(0.0), y(0.0), yaw(0.0), v(0.0), steer(0.0) {}
    
    State(double x_, double y_, double yaw_, double v_, double steer_)
        : x(x_), y(y_), yaw(yaw_), v(v_), steer(steer_) {}
};

struct Control {
    double v;         // 선속도
    double steer;     // 조향각

    Control() : v(0.0), steer(0.0) {}
    
    Control(double v_, double steer_)
        : v(v_), steer(steer_) {}
};

struct Trajectory {
    std::vector<State> states;
    double cost;
    Control control;

    Trajectory() : cost(std::numeric_limits<double>::max()) {}
};

// 극좌표계의 장애물 정보
struct Obstacle {
    double distance;  // 거리 [m]
    double angle;     // 각도 [rad]
    
    Obstacle(double d, double a) : distance(d), angle(a) {}
};

class DWAPlanner {
public:
    explicit DWAPlanner(const DWAParameters& params);
    ~DWAPlanner() = default;
    
    // DWA 알고리즘의 주요 함수
    Control computeControl(const State& current_state, const std::vector<Eigen::Vector2d>& global_path);
    
    // 시각화를 위한 최신 후보 궤적들 반환
    const std::vector<Trajectory>& getCandidateTrajectories() const { return candidate_trajectories_; }
    
    // 시각화를 위한 최적 궤적 반환
    const Trajectory& getBestTrajectory() const { return best_trajectory_; }
    
    // 라이다 데이터 설정
    void setLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr scan);

private:
    // 동적 윈도우(샘플링 범위) 계산
    std::pair<std::vector<double>, std::vector<double>> calculateDynamicWindow(const State& state);
    
    // 하나의 샘플(v, w)에 대한 궤적 생성
    Trajectory generateTrajectory(const State& initial_state, double v, double steer, double predict_time);
    
    // 궤적 비용 계산
    double calculateTrajectoryCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path);
    
    // 비용 함수들
    double calculateHeadingCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path);
    double calculateDistanceCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path);
    double calculateVelocityCost(const Trajectory& traj);
    double calculateObstacleCost(const Trajectory& traj);
    
    // 다음 상태 예측 (자전거 모델)
    State predictState(const State& state, double v, double steer, double dt);
    
    // 글로벌 경로에서 가장 가까운 점 찾기
    size_t findClosestPointIndex(const std::vector<Eigen::Vector2d>& global_path, double x, double y);
    
    // 특정 위치와 가장 가까운 장애물 찾기
    Obstacle findClosestObstacle(double x, double y);
    
    // 각도 정규화 (-π ~ π)
    double normalizeAngle(double angle);
    
    // 라이다 스캔을 장애물 리스트로 변환
    void scanToObstacles(const sensor_msgs::msg::LaserScan::SharedPtr scan);
    
    // 궤적의 특정 상태와 장애물 간의 충돌 확인
    bool checkCollision(const State& state);

private:
    DWAParameters params_;
    std::vector<Trajectory> candidate_trajectories_;
    Trajectory best_trajectory_;
    
    // 장애물 데이터
    std::vector<Obstacle> obstacles_;
    bool has_laser_data_;
    
    // 라이다 스캔 데이터
    sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
};

} // namespace dwa_planner_cpp

#endif // DWA_PLANNER_HPP 