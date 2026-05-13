// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__TRAITS_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__TRAITS_HPP_

#include "dwa_planner_stanley/msg/detail/trajectory_request__struct.hpp"
#include <rosidl_runtime_cpp/traits.hpp>
#include <stdint.h>
#include <type_traits>

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<dwa_planner_stanley::msg::TrajectoryRequest>()
{
  return "dwa_planner_stanley::msg::TrajectoryRequest";
}

template<>
inline const char * name<dwa_planner_stanley::msg::TrajectoryRequest>()
{
  return "dwa_planner_stanley/msg/TrajectoryRequest";
}

template<>
struct has_fixed_size<dwa_planner_stanley::msg::TrajectoryRequest>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<dwa_planner_stanley::msg::TrajectoryRequest>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<dwa_planner_stanley::msg::TrajectoryRequest>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__TRAITS_HPP_
