// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice
#include "dwa_planner_stanley/msg/detail/dwa_trajectory__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `x`
// Member `y`
// Member `yaw`
// Member `velocities`
// Member `steering_angles`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
dwa_planner_stanley__msg__DWATrajectory__init(dwa_planner_stanley__msg__DWATrajectory * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // x
  if (!rosidl_runtime_c__float__Sequence__init(&msg->x, 0)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // y
  if (!rosidl_runtime_c__float__Sequence__init(&msg->y, 0)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // yaw
  if (!rosidl_runtime_c__float__Sequence__init(&msg->yaw, 0)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // velocities
  if (!rosidl_runtime_c__float__Sequence__init(&msg->velocities, 0)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // steering_angles
  if (!rosidl_runtime_c__float__Sequence__init(&msg->steering_angles, 0)) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
    return false;
  }
  // cost
  return true;
}

void
dwa_planner_stanley__msg__DWATrajectory__fini(dwa_planner_stanley__msg__DWATrajectory * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // x
  rosidl_runtime_c__float__Sequence__fini(&msg->x);
  // y
  rosidl_runtime_c__float__Sequence__fini(&msg->y);
  // yaw
  rosidl_runtime_c__float__Sequence__fini(&msg->yaw);
  // velocities
  rosidl_runtime_c__float__Sequence__fini(&msg->velocities);
  // steering_angles
  rosidl_runtime_c__float__Sequence__fini(&msg->steering_angles);
  // cost
}

bool
dwa_planner_stanley__msg__DWATrajectory__are_equal(const dwa_planner_stanley__msg__DWATrajectory * lhs, const dwa_planner_stanley__msg__DWATrajectory * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // x
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->x), &(rhs->x)))
  {
    return false;
  }
  // y
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->y), &(rhs->y)))
  {
    return false;
  }
  // yaw
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->yaw), &(rhs->yaw)))
  {
    return false;
  }
  // velocities
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->velocities), &(rhs->velocities)))
  {
    return false;
  }
  // steering_angles
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->steering_angles), &(rhs->steering_angles)))
  {
    return false;
  }
  // cost
  if (lhs->cost != rhs->cost) {
    return false;
  }
  return true;
}

bool
dwa_planner_stanley__msg__DWATrajectory__copy(
  const dwa_planner_stanley__msg__DWATrajectory * input,
  dwa_planner_stanley__msg__DWATrajectory * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // x
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->x), &(output->x)))
  {
    return false;
  }
  // y
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->y), &(output->y)))
  {
    return false;
  }
  // yaw
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->yaw), &(output->yaw)))
  {
    return false;
  }
  // velocities
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->velocities), &(output->velocities)))
  {
    return false;
  }
  // steering_angles
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->steering_angles), &(output->steering_angles)))
  {
    return false;
  }
  // cost
  output->cost = input->cost;
  return true;
}

dwa_planner_stanley__msg__DWATrajectory *
dwa_planner_stanley__msg__DWATrajectory__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__DWATrajectory * msg = (dwa_planner_stanley__msg__DWATrajectory *)allocator.allocate(sizeof(dwa_planner_stanley__msg__DWATrajectory), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(dwa_planner_stanley__msg__DWATrajectory));
  bool success = dwa_planner_stanley__msg__DWATrajectory__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
dwa_planner_stanley__msg__DWATrajectory__destroy(dwa_planner_stanley__msg__DWATrajectory * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    dwa_planner_stanley__msg__DWATrajectory__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__init(dwa_planner_stanley__msg__DWATrajectory__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__DWATrajectory * data = NULL;

  if (size) {
    data = (dwa_planner_stanley__msg__DWATrajectory *)allocator.zero_allocate(size, sizeof(dwa_planner_stanley__msg__DWATrajectory), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = dwa_planner_stanley__msg__DWATrajectory__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        dwa_planner_stanley__msg__DWATrajectory__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
dwa_planner_stanley__msg__DWATrajectory__Sequence__fini(dwa_planner_stanley__msg__DWATrajectory__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      dwa_planner_stanley__msg__DWATrajectory__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

dwa_planner_stanley__msg__DWATrajectory__Sequence *
dwa_planner_stanley__msg__DWATrajectory__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__DWATrajectory__Sequence * array = (dwa_planner_stanley__msg__DWATrajectory__Sequence *)allocator.allocate(sizeof(dwa_planner_stanley__msg__DWATrajectory__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = dwa_planner_stanley__msg__DWATrajectory__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
dwa_planner_stanley__msg__DWATrajectory__Sequence__destroy(dwa_planner_stanley__msg__DWATrajectory__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    dwa_planner_stanley__msg__DWATrajectory__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__are_equal(const dwa_planner_stanley__msg__DWATrajectory__Sequence * lhs, const dwa_planner_stanley__msg__DWATrajectory__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!dwa_planner_stanley__msg__DWATrajectory__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__copy(
  const dwa_planner_stanley__msg__DWATrajectory__Sequence * input,
  dwa_planner_stanley__msg__DWATrajectory__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(dwa_planner_stanley__msg__DWATrajectory);
    dwa_planner_stanley__msg__DWATrajectory * data =
      (dwa_planner_stanley__msg__DWATrajectory *)realloc(output->data, allocation_size);
    if (!data) {
      return false;
    }
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!dwa_planner_stanley__msg__DWATrajectory__init(&data[i])) {
        /* free currently allocated and return false */
        for (; i-- > output->capacity; ) {
          dwa_planner_stanley__msg__DWATrajectory__fini(&data[i]);
        }
        free(data);
        return false;
      }
    }
    output->data = data;
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!dwa_planner_stanley__msg__DWATrajectory__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
