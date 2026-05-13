// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_H_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_H_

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
// Member 'current_state'
// Member 'goal_point'
// Member 'obstacles'
#include "rosidl_runtime_c/primitives_sequence.h"

// Struct defined in msg/TrajectoryRequest in the package dwa_planner_stanley.
typedef struct dwa_planner_stanley__msg__TrajectoryRequest
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__float__Sequence current_state;
  rosidl_runtime_c__float__Sequence goal_point;
  rosidl_runtime_c__float__Sequence obstacles;
  int32_t num_trajectories;
  float predict_time;
} dwa_planner_stanley__msg__TrajectoryRequest;

// Struct for a sequence of dwa_planner_stanley__msg__TrajectoryRequest.
typedef struct dwa_planner_stanley__msg__TrajectoryRequest__Sequence
{
  dwa_planner_stanley__msg__TrajectoryRequest * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} dwa_planner_stanley__msg__TrajectoryRequest__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__TRAJECTORY_REQUEST__STRUCT_H_
