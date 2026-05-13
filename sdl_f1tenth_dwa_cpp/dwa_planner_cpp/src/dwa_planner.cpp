#include "dwa_planner_cpp/dwa_planner.hpp"

namespace dwa_planner_cpp {

DWAPlanner::DWAPlanner(const DWAParameters& params)
    : params_(params), has_laser_data_(false) {
}

void DWAPlanner::setLaserScan(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    latest_scan_ = scan;
    scanToObstacles(scan);
    has_laser_data_ = true;
}

void DWAPlanner::scanToObstacles(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    if (!scan) {
        return;
    }
    
    obstacles_.clear();
    
    float angle_min = scan->angle_min;
    float angle_increment = scan->angle_increment;
    
    for (size_t i = 0; i < scan->ranges.size(); ++i) {
        float range = scan->ranges[i];
        
        // 유효한 범위 데이터만 사용
        if (std::isfinite(range) && range > scan->range_min && range < scan->range_max) {
            float angle = angle_min + i * angle_increment;
            obstacles_.emplace_back(range, angle);
        }
    }
}

Control DWAPlanner::computeControl(const State& current_state, const std::vector<Eigen::Vector2d>& global_path) {
    if (global_path.empty()) {
        return Control(0.0, 0.0); // 경로가 비어있으면 정지
    }

    // 동적 윈도우 계산 (속도, 조향각 샘플링 범위)
    auto [v_samples, steer_samples] = calculateDynamicWindow(current_state);
    
    // 속도와 조향각 샘플링하여 궤적 생성 및 평가
    candidate_trajectories_.clear();
    candidate_trajectories_.reserve(v_samples.size() * steer_samples.size());
    
    double min_cost = std::numeric_limits<double>::max();
    Control best_control;

    for (double v : v_samples) {
        for (double steer : steer_samples) {
            Trajectory traj = generateTrajectory(current_state, v, steer, params_.predict_time);
            traj.cost = calculateTrajectoryCost(traj, global_path);
            traj.control = Control(v, steer);
            
            candidate_trajectories_.push_back(traj);
            
            if (traj.cost < min_cost) {
                min_cost = traj.cost;
                best_control = traj.control;
                best_trajectory_ = traj;
            }
        }
    }
    
    // 최선의 제어 입력 반환
    return best_control;
}

std::pair<std::vector<double>, std::vector<double>> DWAPlanner::calculateDynamicWindow(const State& state) {
    // 속도 윈도우 계산
    double v_min = std::max(params_.min_speed, state.v - params_.max_decel * params_.dt);
    double v_max = std::min(params_.max_speed, state.v + params_.max_accel * params_.dt);
    
    // 조향각 윈도우 계산
    double steer_min = std::max(-params_.max_steer_angle, state.steer - params_.max_steer_angle_rate * params_.dt);
    double steer_max = std::min(params_.max_steer_angle, state.steer + params_.max_steer_angle_rate * params_.dt);
    
    // 샘플링
    std::vector<double> v_samples;
    std::vector<double> steer_samples;
    
    // 속도 샘플링
    v_samples.reserve(params_.num_v_samples);
    if (params_.num_v_samples > 1) {
        double v_step = (v_max - v_min) / (params_.num_v_samples - 1);
        for (int i = 0; i < params_.num_v_samples; ++i) {
            v_samples.push_back(v_min + i * v_step);
        }
    } else {
        v_samples.push_back((v_min + v_max) / 2.0);
    }
    
    // 조향각 샘플링
    steer_samples.reserve(params_.num_w_samples);
    if (params_.num_w_samples > 1) {
        double steer_step = (steer_max - steer_min) / (params_.num_w_samples - 1);
        for (int i = 0; i < params_.num_w_samples; ++i) {
            steer_samples.push_back(steer_min + i * steer_step);
        }
    } else {
        steer_samples.push_back((steer_min + steer_max) / 2.0);
    }
    
    return {v_samples, steer_samples};
}

Trajectory DWAPlanner::generateTrajectory(const State& initial_state, double v, double steer, double predict_time) {
    Trajectory traj;
    State state = initial_state;
    
    // 예측 시간 동안의 궤적 시뮬레이션
    int steps = static_cast<int>(predict_time / params_.dt);
    traj.states.reserve(steps + 1);
    traj.states.push_back(state);
    
    for (int i = 0; i < steps; ++i) {
        state = predictState(state, v, steer, params_.dt);
        traj.states.push_back(state);
    }
    
    return traj;
}

State DWAPlanner::predictState(const State& state, double v, double steer, double dt) {
    State next_state = state;
    
    // 자전거 모델로 다음 상태 예측
    double beta = std::atan(std::tan(steer) * 0.5); // 슬립 각도 계산 (간단화된 자전거 모델)
    
    next_state.x += v * std::cos(state.yaw + beta) * dt;
    next_state.y += v * std::sin(state.yaw + beta) * dt;
    next_state.yaw += (v / params_.wheelbase) * std::tan(steer) * dt;
    next_state.v = v;
    next_state.steer = steer;
    
    // 각도 정규화
    next_state.yaw = normalizeAngle(next_state.yaw);
    
    return next_state;
}

double DWAPlanner::calculateTrajectoryCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path) {
    // 각 비용 요소 계산
    double heading_cost = calculateHeadingCost(traj, global_path);
    double distance_cost = calculateDistanceCost(traj, global_path);
    double velocity_cost = calculateVelocityCost(traj);
    double obstacle_cost = calculateObstacleCost(traj);
    
    // 가중치 적용하여 최종 비용 계산
    return params_.heading_weight * heading_cost + 
           params_.path_weight * distance_cost + 
           params_.velocity_weight * velocity_cost +
           params_.obstacle_weight * obstacle_cost;
}

double DWAPlanner::calculateHeadingCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path) {
    if (traj.states.empty() || global_path.empty()) {
        return std::numeric_limits<double>::max();
    }
    
    // 최종 상태와 목표 방향 사이의 각도 차이 계산
    const State& final_state = traj.states.back();
    
    // 글로벌 경로에서 가장 가까운 점 찾기
    size_t closest_idx = findClosestPointIndex(global_path, final_state.x, final_state.y);
    
    // 목표 방향 계산 (가장 가까운 점 이후의 점을 향하는 방향)
    size_t target_idx = std::min(closest_idx + 5, global_path.size() - 1);
    
    double target_yaw = std::atan2(global_path[target_idx][1] - global_path[closest_idx][1],
                                   global_path[target_idx][0] - global_path[closest_idx][0]);
    
    double heading_error = std::abs(normalizeAngle(final_state.yaw - target_yaw));
    
    return heading_error;
}

double DWAPlanner::calculateDistanceCost(const Trajectory& traj, const std::vector<Eigen::Vector2d>& global_path) {
    if (traj.states.empty() || global_path.empty()) {
        return std::numeric_limits<double>::max();
    }
    
    // 궤적 각 점에서 경로까지의 최소 거리 합계
    double total_distance = 0.0;
    
    // 계산 비용 절감을 위해 일부 점만 사용
    size_t step = std::max(static_cast<size_t>(1), traj.states.size() / 5);
    
    for (size_t i = 0; i < traj.states.size(); i += step) {
        const State& state = traj.states[i];
        
        // 현재 상태에서 가장 가까운 경로 포인트 찾기
        size_t closest_idx = findClosestPointIndex(global_path, state.x, state.y);
        
        // 거리 계산
        double dist = std::sqrt(std::pow(state.x - global_path[closest_idx][0], 2) +
                               std::pow(state.y - global_path[closest_idx][1], 2));
        
        total_distance += dist;
    }
    
    // 평균 거리 반환
    return total_distance / (traj.states.size() / step);
}

double DWAPlanner::calculateVelocityCost(const Trajectory& traj) {
    if (traj.states.empty()) {
        return std::numeric_limits<double>::max();
    }
    
    // 최대 속도에 가까울수록 비용이 낮아지게 설정
    // 안전 속도 제한이 필요한 경우 조정 필요
    return std::abs(params_.max_speed - traj.states.back().v) / params_.max_speed;
}

double DWAPlanner::calculateObstacleCost(const Trajectory& traj) {
    if (!has_laser_data_ || obstacles_.empty()) {
        return 0.0; // 라이다 데이터가 없으면 장애물 비용 없음
    }
    
    double min_dist = std::numeric_limits<double>::max();
    
    // 궤적상의 각 상태에 대해 장애물과의 최소 거리 계산
    for (const auto& state : traj.states) {
        // 충돌 발생 시 매우 높은 비용 반환
        if (checkCollision(state)) {
            return std::numeric_limits<double>::max();
        }
        
        // 가장 가까운 장애물 찾기
        Obstacle nearest = findClosestObstacle(state.x, state.y);
        min_dist = std::min(min_dist, nearest.distance);
    }
    
    // 장애물과의 거리가 가까울수록 비용이 높아짐
    if (min_dist < params_.safety_dist) {
        // 안전 거리 내에 있으면 거리에 반비례하는 비용
        return (params_.safety_dist - min_dist) / params_.safety_dist;
    }
    
    return 0.0; // 장애물이 안전 거리 밖에 있으면 비용 없음
}

Obstacle DWAPlanner::findClosestObstacle(double x, double y) {
    double min_dist = std::numeric_limits<double>::max();
    Obstacle closest(min_dist, 0.0);
    
    for (const auto& obs : obstacles_) {
        // 극좌표계(거리, 각도)를 직교좌표계(x, y)로 변환
        double obs_x = obs.distance * std::cos(obs.angle);
        double obs_y = obs.distance * std::sin(obs.angle);
        
        // 장애물 좌표는 로봇 로컬 프레임이므로 현재 위치를 원점으로 간주
        double dist = std::sqrt(std::pow(x - obs_x, 2) + std::pow(y - obs_y, 2));
        
        if (dist < min_dist) {
            min_dist = dist;
            closest = obs;
        }
    }
    
    return closest;
}

bool DWAPlanner::checkCollision(const State& state) {
    if (!has_laser_data_ || obstacles_.empty()) {
        return false;
    }
    
    for (const auto& obs : obstacles_) {
        // 극좌표계(거리, 각도)를 직교좌표계(x, y)로 변환
        double obs_x = obs.distance * std::cos(obs.angle);
        double obs_y = obs.distance * std::sin(obs.angle);
        
        // 로봇과 장애물 사이의 거리 계산
        double dist = std::sqrt(std::pow(state.x - obs_x, 2) + std::pow(state.y - obs_y, 2));
        
        // 거리가 로봇 반경보다 작으면 충돌
        if (dist <= params_.robot_radius) {
            return true;
        }
    }
    
    return false;
}

size_t DWAPlanner::findClosestPointIndex(const std::vector<Eigen::Vector2d>& global_path, double x, double y) {
    size_t closest_idx = 0;
    double min_dist = std::numeric_limits<double>::max();
    
    for (size_t i = 0; i < global_path.size(); ++i) {
        double dist = std::sqrt(std::pow(global_path[i][0] - x, 2) + std::pow(global_path[i][1] - y, 2));
        
        if (dist < min_dist) {
            min_dist = dist;
            closest_idx = i;
        }
    }
    
    return closest_idx;
}

double DWAPlanner::normalizeAngle(double angle) {
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}

} // namespace dwa_planner_cpp 