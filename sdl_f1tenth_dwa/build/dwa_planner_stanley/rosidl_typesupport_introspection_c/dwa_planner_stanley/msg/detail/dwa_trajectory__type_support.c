// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "dwa_planner_stanley/msg/detail/dwa_trajectory__rosidl_typesupport_introspection_c.h"
#include "dwa_planner_stanley/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "dwa_planner_stanley/msg/detail/dwa_trajectory__functions.h"
#include "dwa_planner_stanley/msg/detail/dwa_trajectory__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `x`
// Member `y`
// Member `yaw`
// Member `velocities`
// Member `steering_angles`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  dwa_planner_stanley__msg__DWATrajectory__init(message_memory);
}

void DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_fini_function(void * message_memory)
{
  dwa_planner_stanley__msg__DWATrajectory__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_member_array[7] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "x",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, x),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "y",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, y),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "yaw",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, yaw),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "velocities",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, velocities),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "steering_angles",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, steering_angles),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "cost",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley__msg__DWATrajectory, cost),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_members = {
  "dwa_planner_stanley__msg",  // message namespace
  "DWATrajectory",  // message name
  7,  // number of fields
  sizeof(dwa_planner_stanley__msg__DWATrajectory),
  DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_member_array,  // message members
  DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_init_function,  // function to initialize message memory (memory has to be allocated)
  DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_type_support_handle = {
  0,
  &DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_dwa_planner_stanley
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, dwa_planner_stanley, msg, DWATrajectory)() {
  DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  if (!DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_type_support_handle.typesupport_identifier) {
    DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &DWATrajectory__rosidl_typesupport_introspection_c__DWATrajectory_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
