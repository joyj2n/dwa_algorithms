#ifndef VISUALIZATION_HPP
#define VISUALIZATION_HPP

#include <vector>
#include <memory>
#include <string>
#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "dwa_planner_cpp/dwa_planner.hpp"

namespace dwa_planner_cpp {
namespace utils {

class Visualization {
public:
    /**
     * 글로벌 경로를 RViz2에서 시각화할 Path 메시지로 변환
     */
    static nav_msgs::msg::Path createGlobalPathMsg(const std::vector<Eigen::Vector2d>& global_path, 
                                                   const std::string& frame_id = "map") {
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = frame_id;
        
        for (const auto& point : global_path) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = frame_id;
            pose.pose.position.x = point[0];
            pose.pose.position.y = point[1];
            pose.pose.position.z = 0.0;
            
            // 방향은 단순화하여 z축 방향으로 설정
            pose.pose.orientation.x = 0.0;
            pose.pose.orientation.y = 0.0;
            pose.pose.orientation.z = 0.0;
            pose.pose.orientation.w = 1.0;
            
            path_msg.poses.push_back(pose);
        }
        
        return path_msg;
    }

    /**
     * DWA 후보 궤적을 RViz2에서 시각화할 MarkerArray 메시지로 변환
     */
    static visualization_msgs::msg::MarkerArray createTrajectoryMarkersMsg(
            const std::vector<Trajectory>& trajectories, 
            const Trajectory& best_trajectory,
            int max_trajectories = 10,
            const std::string& frame_id = "map") {
        
        visualization_msgs::msg::MarkerArray marker_array;
        
        // 최대 표시할 후보 궤적 수 제한
        int num_trajectories = std::min(static_cast<int>(trajectories.size()), max_trajectories);
        
        // 먼저 최적 궤적을 추가 (녹색)
        auto best_marker = createTrajectoryMarker(best_trajectory, 0, 
                                                 0.0, 1.0, 0.0, 1.0,  // 녹색
                                                 0.05, frame_id);
        marker_array.markers.push_back(best_marker);
        
        // 다른 후보 궤적들 추가 (빨간색, 반투명)
        int marker_id = 1;
        for (int i = 0; i < num_trajectories; ++i) {
            // 이미 최적 궤적인 경우 건너뛰기
            if (&trajectories[i] == &best_trajectory) {
                continue;
            }
            
            auto marker = createTrajectoryMarker(trajectories[i], marker_id, 
                                               1.0, 0.0, 0.0, 0.3,  // 빨간색, 반투명
                                               0.02, frame_id);
            marker_array.markers.push_back(marker);
            marker_id++;
        }
        
        return marker_array;
    }
    
private:
    /**
     * 단일 궤적에 대한 Marker 메시지 생성
     */
    static visualization_msgs::msg::Marker createTrajectoryMarker(
            const Trajectory& trajectory, 
            int id, 
            float r, float g, float b, float a,  // 색상 RGBA
            float line_width,                  // 선 두께
            const std::string& frame_id) {
        
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame_id;
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.scale.x = line_width;  // 선 두께
        
        // 색상 설정
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = a;
        
        // 궤적 점들 추가
        for (const auto& state : trajectory.states) {
            geometry_msgs::msg::Point point;
            point.x = state.x;
            point.y = state.y;
            point.z = 0.0;
            marker.points.push_back(point);
        }
        
        return marker;
    }
};

} // namespace utils
} // namespace dwa_planner_cpp

#endif // VISUALIZATION_HPP 