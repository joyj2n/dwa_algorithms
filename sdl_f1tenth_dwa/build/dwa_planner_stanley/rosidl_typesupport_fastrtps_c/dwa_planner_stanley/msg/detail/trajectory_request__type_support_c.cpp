// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice
#include "dwa_planner_stanley/msg/detail/trajectory_request__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "dwa_planner_stanley/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "dwa_planner_stanley/msg/detail/trajectory_request__struct.h"
#include "dwa_planner_stanley/msg/detail/trajectory_request__functions.h"
#include "fastcdr/Cdr.h"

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

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "rosidl_runtime_c/primitives_sequence.h"  // current_state, goal_point, obstacles
#include "rosidl_runtime_c/primitives_sequence_functions.h"  // current_state, goal_point, obstacles
#include "std_msgs/msg/detail/header__functions.h"  // header

// forward declare type support functions
ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_dwa_planner_stanley
size_t get_serialized_size_std_msgs__msg__Header(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_dwa_planner_stanley
size_t max_serialized_size_std_msgs__msg__Header(
  bool & full_bounded,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_dwa_planner_stanley
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, std_msgs, msg, Header)();


using _TrajectoryRequest__ros_msg_type = dwa_planner_stanley__msg__TrajectoryRequest;

static bool _TrajectoryRequest__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _TrajectoryRequest__ros_msg_type * ros_message = static_cast<const _TrajectoryRequest__ros_msg_type *>(untyped_ros_message);
  // Field name: header
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, std_msgs, msg, Header
      )()->data);
    if (!callbacks->cdr_serialize(
        &ros_message->header, cdr))
    {
      return false;
    }
  }

  // Field name: current_state
  {
    size_t size = ros_message->current_state.size;
    auto array_ptr = ros_message->current_state.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: goal_point
  {
    size_t size = ros_message->goal_point.size;
    auto array_ptr = ros_message->goal_point.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: obstacles
  {
    size_t size = ros_message->obstacles.size;
    auto array_ptr = ros_message->obstacles.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: num_trajectories
  {
    cdr << ros_message->num_trajectories;
  }

  // Field name: predict_time
  {
    cdr << ros_message->predict_time;
  }

  return true;
}

static bool _TrajectoryRequest__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _TrajectoryRequest__ros_msg_type * ros_message = static_cast<_TrajectoryRequest__ros_msg_type *>(untyped_ros_message);
  // Field name: header
  {
    const message_type_support_callbacks_t * callbacks =
      static_cast<const message_type_support_callbacks_t *>(
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(
        rosidl_typesupport_fastrtps_c, std_msgs, msg, Header
      )()->data);
    if (!callbacks->cdr_deserialize(
        cdr, &ros_message->header))
    {
      return false;
    }
  }

  // Field name: current_state
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);
    if (ros_message->current_state.data) {
      rosidl_runtime_c__float__Sequence__fini(&ros_message->current_state);
    }
    if (!rosidl_runtime_c__float__Sequence__init(&ros_message->current_state, size)) {
      return "failed to create array for field 'current_state'";
    }
    auto array_ptr = ros_message->current_state.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: goal_point
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);
    if (ros_message->goal_point.data) {
      rosidl_runtime_c__float__Sequence__fini(&ros_message->goal_point);
    }
    if (!rosidl_runtime_c__float__Sequence__init(&ros_message->goal_point, size)) {
      return "failed to create array for field 'goal_point'";
    }
    auto array_ptr = ros_message->goal_point.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: obstacles
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);
    if (ros_message->obstacles.data) {
      rosidl_runtime_c__float__Sequence__fini(&ros_message->obstacles);
    }
    if (!rosidl_runtime_c__float__Sequence__init(&ros_message->obstacles, size)) {
      return "failed to create array for field 'obstacles'";
    }
    auto array_ptr = ros_message->obstacles.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: num_trajectories
  {
    cdr >> ros_message->num_trajectories;
  }

  // Field name: predict_time
  {
    cdr >> ros_message->predict_time;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_dwa_planner_stanley
size_t get_serialized_size_dwa_planner_stanley__msg__TrajectoryRequest(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _TrajectoryRequest__ros_msg_type * ros_message = static_cast<const _TrajectoryRequest__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name header

  current_alignment += get_serialized_size_std_msgs__msg__Header(
    &(ros_message->header), current_alignment);
  // field.name current_state
  {
    size_t array_size = ros_message->current_state.size;
    auto array_ptr = ros_message->current_state.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name goal_point
  {
    size_t array_size = ros_message->goal_point.size;
    auto array_ptr = ros_message->goal_point.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name obstacles
  {
    size_t array_size = ros_message->obstacles.size;
    auto array_ptr = ros_message->obstacles.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name num_trajectories
  {
    size_t item_size = sizeof(ros_message->num_trajectories);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name predict_time
  {
    size_t item_size = sizeof(ros_message->predict_time);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _TrajectoryRequest__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_dwa_planner_stanley__msg__TrajectoryRequest(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_dwa_planner_stanley
size_t max_serialized_size_dwa_planner_stanley__msg__TrajectoryRequest(
  bool & full_bounded,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;
  (void)full_bounded;

  // member: header
  {
    size_t array_size = 1;


    for (size_t index = 0; index < array_size; ++index) {
      current_alignment +=
        max_serialized_size_std_msgs__msg__Header(
        full_bounded, current_alignment);
    }
  }
  // member: current_state
  {
    size_t array_size = 0;
    full_bounded = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: goal_point
  {
    size_t array_size = 0;
    full_bounded = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: obstacles
  {
    size_t array_size = 0;
    full_bounded = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: num_trajectories
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: predict_time
  {
    size_t array_size = 1;

    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  return current_alignment - initial_alignment;
}

static size_t _TrajectoryRequest__max_serialized_size(bool & full_bounded)
{
  return max_serialized_size_dwa_planner_stanley__msg__TrajectoryRequest(
    full_bounded, 0);
}


static message_type_support_callbacks_t __callbacks_TrajectoryRequest = {
  "dwa_planner_stanley::msg",
  "TrajectoryRequest",
  _TrajectoryRequest__cdr_serialize,
  _TrajectoryRequest__cdr_deserialize,
  _TrajectoryRequest__get_serialized_size,
  _TrajectoryRequest__max_serialized_size
};

static rosidl_message_type_support_t _TrajectoryRequest__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_TrajectoryRequest,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, dwa_planner_stanley, msg, TrajectoryRequest)() {
  return &_TrajectoryRequest__type_support;
}

#if defined(__cplusplus)
}
#endif
