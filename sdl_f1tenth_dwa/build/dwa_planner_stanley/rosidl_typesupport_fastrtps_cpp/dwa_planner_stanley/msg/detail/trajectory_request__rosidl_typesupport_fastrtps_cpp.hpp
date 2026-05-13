// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__rosidl_typesupport_fastrtps_cpp.hpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "dwa_planner_stanley/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"
#include "dwa_planner_stanley/msg/detail/trajectory_request__struct.hpp"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

#include "fastcdr/Cdr.h"

namespace dwa_planner_stanley
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_dwa_planner_stanley
cdr_serialize(
  const dwa_planner_stanley::msg::TrajectoryRequest & ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_dwa_planner_stanley
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  dwa_planner_stanley::msg::TrajectoryRequest & ros_message);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_dwa_planner_stanley
get_serialized_size(
  const dwa_planner_stanley::msg::TrajectoryRequest & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_dwa_planner_stanley
max_serialized_size_TrajectoryRequest(
  bool & full_bounded,
  size_t current_alignment);

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace dwa_planner_stanley

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_dwa_planner_stanley
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, dwa_planner_stanley, msg, TrajectoryRequest)();

#ifdef __cplusplus
}
#endif

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
