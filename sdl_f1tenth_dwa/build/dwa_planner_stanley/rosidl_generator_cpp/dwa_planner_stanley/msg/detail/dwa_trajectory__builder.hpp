// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__BUILDER_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__BUILDER_HPP_

#include "dwa_planner_stanley/msg/detail/dwa_trajectory__struct.hpp"
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <algorithm>
#include <utility>


namespace dwa_planner_stanley
{

namespace msg
{

namespace builder
{

class Init_DWATrajectory_cost
{
public:
  explicit Init_DWATrajectory_cost(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  ::dwa_planner_stanley::msg::DWATrajectory cost(::dwa_planner_stanley::msg::DWATrajectory::_cost_type arg)
  {
    msg_.cost = std::move(arg);
    return std::move(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_steering_angles
{
public:
  explicit Init_DWATrajectory_steering_angles(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  Init_DWATrajectory_cost steering_angles(::dwa_planner_stanley::msg::DWATrajectory::_steering_angles_type arg)
  {
    msg_.steering_angles = std::move(arg);
    return Init_DWATrajectory_cost(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_velocities
{
public:
  explicit Init_DWATrajectory_velocities(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  Init_DWATrajectory_steering_angles velocities(::dwa_planner_stanley::msg::DWATrajectory::_velocities_type arg)
  {
    msg_.velocities = std::move(arg);
    return Init_DWATrajectory_steering_angles(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_yaw
{
public:
  explicit Init_DWATrajectory_yaw(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  Init_DWATrajectory_velocities yaw(::dwa_planner_stanley::msg::DWATrajectory::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_DWATrajectory_velocities(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_y
{
public:
  explicit Init_DWATrajectory_y(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  Init_DWATrajectory_yaw y(::dwa_planner_stanley::msg::DWATrajectory::_y_type arg)
  {
    msg_.y = std::move(arg);
    return Init_DWATrajectory_yaw(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_x
{
public:
  explicit Init_DWATrajectory_x(::dwa_planner_stanley::msg::DWATrajectory & msg)
  : msg_(msg)
  {}
  Init_DWATrajectory_y x(::dwa_planner_stanley::msg::DWATrajectory::_x_type arg)
  {
    msg_.x = std::move(arg);
    return Init_DWATrajectory_y(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

class Init_DWATrajectory_header
{
public:
  Init_DWATrajectory_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_DWATrajectory_x header(::dwa_planner_stanley::msg::DWATrajectory::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_DWATrajectory_x(msg_);
  }

private:
  ::dwa_planner_stanley::msg::DWATrajectory msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::dwa_planner_stanley::msg::DWATrajectory>()
{
  return dwa_planner_stanley::msg::builder::Init_DWATrajectory_header();
}

}  // namespace dwa_planner_stanley

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__BUILDER_HPP_
