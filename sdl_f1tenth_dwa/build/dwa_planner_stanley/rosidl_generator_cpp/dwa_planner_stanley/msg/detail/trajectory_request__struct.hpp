// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_HPP_

#include <rosidl_runtime_cpp/bounded_vector.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>
#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__dwa_planner_stanley__msg__TrajectoryRequest __attribute__((deprecated))
#else
# define DEPRECATED__dwa_planner_stanley__msg__TrajectoryRequest __declspec(deprecated)
#endif

namespace dwa_planner_stanley
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct TrajectoryRequest_
{
  using Type = TrajectoryRequest_<ContainerAllocator>;

  explicit TrajectoryRequest_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->num_trajectories = 0l;
      this->predict_time = 0.0f;
    }
  }

  explicit TrajectoryRequest_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->num_trajectories = 0l;
      this->predict_time = 0.0f;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _current_state_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _current_state_type current_state;
  using _goal_point_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _goal_point_type goal_point;
  using _obstacles_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _obstacles_type obstacles;
  using _num_trajectories_type =
    int32_t;
  _num_trajectories_type num_trajectories;
  using _predict_time_type =
    float;
  _predict_time_type predict_time;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__current_state(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->current_state = _arg;
    return *this;
  }
  Type & set__goal_point(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->goal_point = _arg;
    return *this;
  }
  Type & set__obstacles(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->obstacles = _arg;
    return *this;
  }
  Type & set__num_trajectories(
    const int32_t & _arg)
  {
    this->num_trajectories = _arg;
    return *this;
  }
  Type & set__predict_time(
    const float & _arg)
  {
    this->predict_time = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> *;
  using ConstRawPtr =
    const dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__dwa_planner_stanley__msg__TrajectoryRequest
    std::shared_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__dwa_planner_stanley__msg__TrajectoryRequest
    std::shared_ptr<dwa_planner_stanley::msg::TrajectoryRequest_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TrajectoryRequest_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->current_state != other.current_state) {
      return false;
    }
    if (this->goal_point != other.goal_point) {
      return false;
    }
    if (this->obstacles != other.obstacles) {
      return false;
    }
    if (this->num_trajectories != other.num_trajectories) {
      return false;
    }
    if (this->predict_time != other.predict_time) {
      return false;
    }
    return true;
  }
  bool operator!=(const TrajectoryRequest_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TrajectoryRequest_

// alias to use template instance with default allocator
using TrajectoryRequest =
  dwa_planner_stanley::msg::TrajectoryRequest_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace dwa_planner_stanley

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_HPP_
