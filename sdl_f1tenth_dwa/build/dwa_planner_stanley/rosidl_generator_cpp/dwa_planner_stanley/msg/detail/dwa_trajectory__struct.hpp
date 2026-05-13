// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_HPP_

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
# define DEPRECATED__dwa_planner_stanley__msg__DWATrajectory __attribute__((deprecated))
#else
# define DEPRECATED__dwa_planner_stanley__msg__DWATrajectory __declspec(deprecated)
#endif

namespace dwa_planner_stanley
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct DWATrajectory_
{
  using Type = DWATrajectory_<ContainerAllocator>;

  explicit DWATrajectory_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->cost = 0.0f;
    }
  }

  explicit DWATrajectory_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->cost = 0.0f;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _x_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _x_type x;
  using _y_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _y_type y;
  using _yaw_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _yaw_type yaw;
  using _velocities_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _velocities_type velocities;
  using _steering_angles_type =
    std::vector<float, typename ContainerAllocator::template rebind<float>::other>;
  _steering_angles_type steering_angles;
  using _cost_type =
    float;
  _cost_type cost;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__x(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->x = _arg;
    return *this;
  }
  Type & set__y(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->y = _arg;
    return *this;
  }
  Type & set__yaw(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->yaw = _arg;
    return *this;
  }
  Type & set__velocities(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->velocities = _arg;
    return *this;
  }
  Type & set__steering_angles(
    const std::vector<float, typename ContainerAllocator::template rebind<float>::other> & _arg)
  {
    this->steering_angles = _arg;
    return *this;
  }
  Type & set__cost(
    const float & _arg)
  {
    this->cost = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> *;
  using ConstRawPtr =
    const dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__dwa_planner_stanley__msg__DWATrajectory
    std::shared_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__dwa_planner_stanley__msg__DWATrajectory
    std::shared_ptr<dwa_planner_stanley::msg::DWATrajectory_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const DWATrajectory_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->x != other.x) {
      return false;
    }
    if (this->y != other.y) {
      return false;
    }
    if (this->yaw != other.yaw) {
      return false;
    }
    if (this->velocities != other.velocities) {
      return false;
    }
    if (this->steering_angles != other.steering_angles) {
      return false;
    }
    if (this->cost != other.cost) {
      return false;
    }
    return true;
  }
  bool operator!=(const DWATrajectory_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct DWATrajectory_

// alias to use template instance with default allocator
using DWATrajectory =
  dwa_planner_stanley::msg::DWATrajectory_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace dwa_planner_stanley

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_HPP_
