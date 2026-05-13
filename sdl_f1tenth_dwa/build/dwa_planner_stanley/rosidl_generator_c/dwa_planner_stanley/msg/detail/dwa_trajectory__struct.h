// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_H_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'x'
// Member 'y'
// Member 'yaw'
// Member 'velocities'
// Member 'steering_angles'
#include "rosidl_runtime_c/primitives_sequence.h"

// Struct defined in msg/DWATrajectory in the package dwa_planner_stanley.
typedef struct dwa_planner_stanley__msg__DWATrajectory
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__float__Sequence x;
  rosidl_runtime_c__float__Sequence y;
  rosidl_runtime_c__float__Sequence yaw;
  rosidl_runtime_c__float__Sequence velocities;
  rosidl_runtime_c__float__Sequence steering_angles;
  float cost;
} dwa_planner_stanley__msg__DWATrajectory;

// Struct for a sequence of dwa_planner_stanley__msg__DWATrajectory.
typedef struct dwa_planner_stanley__msg__DWATrajectory__Sequence
{
  dwa_planner_stanley__msg__DWATrajectory * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} dwa_planner_stanley__msg__DWATrajectory__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__STRUCT_H_
