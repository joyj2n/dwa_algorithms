// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__TRAITS_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__TRAITS_HPP_

#include "dwa_planner_stanley/msg/detail/dwa_trajectory__struct.hpp"
#include <rosidl_runtime_cpp/traits.hpp>
#include <stdint.h>
#include <type_traits>

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<dwa_planner_stanley::msg::DWATrajectory>()
{
  return "dwa_planner_stanley::msg::DWATrajectory";
}

template<>
inline const char * name<dwa_planner_stanley::msg::DWATrajectory>()
{
  return "dwa_planner_stanley/msg/DWATrajectory";
}

template<>
struct has_fixed_size<dwa_planner_stanley::msg::DWATrajectory>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<dwa_planner_stanley::msg::DWATrajectory>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<dwa_planner_stanley::msg::DWATrajectory>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__TRAITS_HPP_
