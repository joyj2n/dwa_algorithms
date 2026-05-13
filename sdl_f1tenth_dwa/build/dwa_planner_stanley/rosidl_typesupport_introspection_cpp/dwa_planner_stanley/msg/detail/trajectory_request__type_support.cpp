// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "dwa_planner_stanley/msg/detail/trajectory_request__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace dwa_planner_stanley
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void TrajectoryRequest_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) dwa_planner_stanley::msg::TrajectoryRequest(_init);
}

void TrajectoryRequest_fini_function(void * message_memory)
{
  auto typed_message = static_cast<dwa_planner_stanley::msg::TrajectoryRequest *>(message_memory);
  typed_message->~TrajectoryRequest();
}

size_t size_function__TrajectoryRequest__current_state(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__TrajectoryRequest__current_state(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__TrajectoryRequest__current_state(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__TrajectoryRequest__current_state(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__TrajectoryRequest__goal_point(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__TrajectoryRequest__goal_point(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__TrajectoryRequest__goal_point(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__TrajectoryRequest__goal_point(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__TrajectoryRequest__obstacles(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__TrajectoryRequest__obstacles(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__TrajectoryRequest__obstacles(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__TrajectoryRequest__obstacles(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember TrajectoryRequest_message_member_array[6] = {
  {
    "header",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<std_msgs::msg::Header>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, header),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "current_state",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, current_state),  // bytes offset in struct
    nullptr,  // default value
    size_function__TrajectoryRequest__current_state,  // size() function pointer
    get_const_function__TrajectoryRequest__current_state,  // get_const(index) function pointer
    get_function__TrajectoryRequest__current_state,  // get(index) function pointer
    resize_function__TrajectoryRequest__current_state  // resize(index) function pointer
  },
  {
    "goal_point",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, goal_point),  // bytes offset in struct
    nullptr,  // default value
    size_function__TrajectoryRequest__goal_point,  // size() function pointer
    get_const_function__TrajectoryRequest__goal_point,  // get_const(index) function pointer
    get_function__TrajectoryRequest__goal_point,  // get(index) function pointer
    resize_function__TrajectoryRequest__goal_point  // resize(index) function pointer
  },
  {
    "obstacles",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, obstacles),  // bytes offset in struct
    nullptr,  // default value
    size_function__TrajectoryRequest__obstacles,  // size() function pointer
    get_const_function__TrajectoryRequest__obstacles,  // get_const(index) function pointer
    get_function__TrajectoryRequest__obstacles,  // get(index) function pointer
    resize_function__TrajectoryRequest__obstacles  // resize(index) function pointer
  },
  {
    "num_trajectories",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_INT32,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, num_trajectories),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "predict_time",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::TrajectoryRequest, predict_time),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers TrajectoryRequest_message_members = {
  "dwa_planner_stanley::msg",  // message namespace
  "TrajectoryRequest",  // message name
  6,  // number of fields
  sizeof(dwa_planner_stanley::msg::TrajectoryRequest),
  TrajectoryRequest_message_member_array,  // message members
  TrajectoryRequest_init_function,  // function to initialize message memory (memory has to be allocated)
  TrajectoryRequest_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t TrajectoryRequest_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &TrajectoryRequest_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace dwa_planner_stanley


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<dwa_planner_stanley::msg::TrajectoryRequest>()
{
  return &::dwa_planner_stanley::msg::rosidl_typesupport_introspection_cpp::TrajectoryRequest_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, dwa_planner_stanley, msg, TrajectoryRequest)() {
  return &::dwa_planner_stanley::msg::rosidl_typesupport_introspection_cpp::TrajectoryRequest_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
