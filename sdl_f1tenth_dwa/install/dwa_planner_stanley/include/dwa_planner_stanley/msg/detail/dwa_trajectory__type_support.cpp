// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "dwa_planner_stanley/msg/detail/dwa_trajectory__struct.hpp"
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

void DWATrajectory_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) dwa_planner_stanley::msg::DWATrajectory(_init);
}

void DWATrajectory_fini_function(void * message_memory)
{
  auto typed_message = static_cast<dwa_planner_stanley::msg::DWATrajectory *>(message_memory);
  typed_message->~DWATrajectory();
}

size_t size_function__DWATrajectory__x(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__DWATrajectory__x(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__DWATrajectory__x(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__DWATrajectory__x(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__DWATrajectory__y(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__DWATrajectory__y(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__DWATrajectory__y(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__DWATrajectory__y(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__DWATrajectory__yaw(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__DWATrajectory__yaw(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__DWATrajectory__yaw(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__DWATrajectory__yaw(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__DWATrajectory__velocities(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__DWATrajectory__velocities(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__DWATrajectory__velocities(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__DWATrajectory__velocities(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

size_t size_function__DWATrajectory__steering_angles(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<float> *>(untyped_member);
  return member->size();
}

const void * get_const_function__DWATrajectory__steering_angles(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<float> *>(untyped_member);
  return &member[index];
}

void * get_function__DWATrajectory__steering_angles(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<float> *>(untyped_member);
  return &member[index];
}

void resize_function__DWATrajectory__steering_angles(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<float> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember DWATrajectory_message_member_array[7] = {
  {
    "header",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<std_msgs::msg::Header>(),  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, header),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "x",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, x),  // bytes offset in struct
    nullptr,  // default value
    size_function__DWATrajectory__x,  // size() function pointer
    get_const_function__DWATrajectory__x,  // get_const(index) function pointer
    get_function__DWATrajectory__x,  // get(index) function pointer
    resize_function__DWATrajectory__x  // resize(index) function pointer
  },
  {
    "y",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, y),  // bytes offset in struct
    nullptr,  // default value
    size_function__DWATrajectory__y,  // size() function pointer
    get_const_function__DWATrajectory__y,  // get_const(index) function pointer
    get_function__DWATrajectory__y,  // get(index) function pointer
    resize_function__DWATrajectory__y  // resize(index) function pointer
  },
  {
    "yaw",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, yaw),  // bytes offset in struct
    nullptr,  // default value
    size_function__DWATrajectory__yaw,  // size() function pointer
    get_const_function__DWATrajectory__yaw,  // get_const(index) function pointer
    get_function__DWATrajectory__yaw,  // get(index) function pointer
    resize_function__DWATrajectory__yaw  // resize(index) function pointer
  },
  {
    "velocities",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, velocities),  // bytes offset in struct
    nullptr,  // default value
    size_function__DWATrajectory__velocities,  // size() function pointer
    get_const_function__DWATrajectory__velocities,  // get_const(index) function pointer
    get_function__DWATrajectory__velocities,  // get(index) function pointer
    resize_function__DWATrajectory__velocities  // resize(index) function pointer
  },
  {
    "steering_angles",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, steering_angles),  // bytes offset in struct
    nullptr,  // default value
    size_function__DWATrajectory__steering_angles,  // size() function pointer
    get_const_function__DWATrajectory__steering_angles,  // get_const(index) function pointer
    get_function__DWATrajectory__steering_angles,  // get(index) function pointer
    resize_function__DWATrajectory__steering_angles  // resize(index) function pointer
  },
  {
    "cost",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(dwa_planner_stanley::msg::DWATrajectory, cost),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers DWATrajectory_message_members = {
  "dwa_planner_stanley::msg",  // message namespace
  "DWATrajectory",  // message name
  7,  // number of fields
  sizeof(dwa_planner_stanley::msg::DWATrajectory),
  DWATrajectory_message_member_array,  // message members
  DWATrajectory_init_function,  // function to initialize message memory (memory has to be allocated)
  DWATrajectory_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t DWATrajectory_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &DWATrajectory_message_members,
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
get_message_type_support_handle<dwa_planner_stanley::msg::DWATrajectory>()
{
  return &::dwa_planner_stanley::msg::rosidl_typesupport_introspection_cpp::DWATrajectory_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, dwa_planner_stanley, msg, DWATrajectory)() {
  return &::dwa_planner_stanley::msg::rosidl_typesupport_introspection_cpp::DWATrajectory_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
