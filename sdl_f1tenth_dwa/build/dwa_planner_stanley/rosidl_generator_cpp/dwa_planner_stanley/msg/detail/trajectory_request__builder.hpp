// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__BUILDER_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__BUILDER_HPP_

#include "dwa_planner_stanley/msg/detail/trajectory_request__struct.hpp"
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <algorithm>
#include <utility>


namespace dwa_planner_stanley
{

namespace msg
{

namespace builder
{

class Init_TrajectoryRequest_predict_time
{
public:
  explicit Init_TrajectoryRequest_predict_time(::dwa_planner_stanley::msg::TrajectoryRequest & msg)
  : msg_(msg)
  {}
  ::dwa_planner_stanley::msg::TrajectoryRequest predict_time(::dwa_planner_stanley::msg::TrajectoryRequest::_predict_time_type arg)
  {
    msg_.predict_time = std::move(arg);
    return std::move(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

class Init_TrajectoryRequest_num_trajectories
{
public:
  explicit Init_TrajectoryRequest_num_trajectories(::dwa_planner_stanley::msg::TrajectoryRequest & msg)
  : msg_(msg)
  {}
  Init_TrajectoryRequest_predict_time num_trajectories(::dwa_planner_stanley::msg::TrajectoryRequest::_num_trajectories_type arg)
  {
    msg_.num_trajectories = std::move(arg);
    return Init_TrajectoryRequest_predict_time(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

class Init_TrajectoryRequest_obstacles
{
public:
  explicit Init_TrajectoryRequest_obstacles(::dwa_planner_stanley::msg::TrajectoryRequest & msg)
  : msg_(msg)
  {}
  Init_TrajectoryRequest_num_trajectories obstacles(::dwa_planner_stanley::msg::TrajectoryRequest::_obstacles_type arg)
  {
    msg_.obstacles = std::move(arg);
    return Init_TrajectoryRequest_num_trajectories(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

class Init_TrajectoryRequest_goal_point
{
public:
  explicit Init_TrajectoryRequest_goal_point(::dwa_planner_stanley::msg::TrajectoryRequest & msg)
  : msg_(msg)
  {}
  Init_TrajectoryRequest_obstacles goal_point(::dwa_planner_stanley::msg::TrajectoryRequest::_goal_point_type arg)
  {
    msg_.goal_point = std::move(arg);
    return Init_TrajectoryRequest_obstacles(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

class Init_TrajectoryRequest_current_state
{
public:
  explicit Init_TrajectoryRequest_current_state(::dwa_planner_stanley::msg::TrajectoryRequest & msg)
  : msg_(msg)
  {}
  Init_TrajectoryRequest_goal_point current_state(::dwa_planner_stanley::msg::TrajectoryRequest::_current_state_type arg)
  {
    msg_.current_state = std::move(arg);
    return Init_TrajectoryRequest_goal_point(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

class Init_TrajectoryRequest_header
{
public:
  Init_TrajectoryRequest_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TrajectoryRequest_current_state header(::dwa_planner_stanley::msg::TrajectoryRequest::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_TrajectoryRequest_current_state(msg_);
  }

private:
  ::dwa_planner_stanley::msg::TrajectoryRequest msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::dwa_planner_stanley::msg::TrajectoryRequest>()
{
  return dwa_planner_stanley::msg::builder::Init_TrajectoryRequest_header();
}

}  // namespace dwa_planner_stanley

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__BUILDER_HPP_
