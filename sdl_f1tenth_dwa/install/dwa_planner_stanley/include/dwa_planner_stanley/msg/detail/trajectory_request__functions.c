// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from dwa_planner_stanley:msg/TrajectoryRequest.idl
// generated code does not contain a copyright notice
#include "dwa_planner_stanley/msg/detail/trajectory_request__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `current_state`
// Member `goal_point`
// Member `obstacles`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
dwa_planner_stanley__msg__TrajectoryRequest__init(dwa_planner_stanley__msg__TrajectoryRequest * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    dwa_planner_stanley__msg__TrajectoryRequest__fini(msg);
    return false;
  }
  // current_state
  if (!rosidl_runtime_c__float__Sequence__init(&msg->current_state, 0)) {
    dwa_planner_stanley__msg__TrajectoryRequest__fini(msg);
    return false;
  }
  // goal_point
  if (!rosidl_runtime_c__float__Sequence__init(&msg->goal_point, 0)) {
    dwa_planner_stanley__msg__TrajectoryRequest__fini(msg);
    return false;
  }
  // obstacles
  if (!rosidl_runtime_c__float__Sequence__init(&msg->obstacles, 0)) {
    dwa_planner_stanley__msg__TrajectoryRequest__fini(msg);
    return false;
  }
  // num_trajectories
  // predict_time
  return true;
}

void
dwa_planner_stanley__msg__TrajectoryRequest__fini(dwa_planner_stanley__msg__TrajectoryRequest * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // current_state
  rosidl_runtime_c__float__Sequence__fini(&msg->current_state);
  // goal_point
  rosidl_runtime_c__float__Sequence__fini(&msg->goal_point);
  // obstacles
  rosidl_runtime_c__float__Sequence__fini(&msg->obstacles);
  // num_trajectories
  // predict_time
}

bool
dwa_planner_stanley__msg__TrajectoryRequest__are_equal(const dwa_planner_stanley__msg__TrajectoryRequest * lhs, const dwa_planner_stanley__msg__TrajectoryRequest * rhs)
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
  // current_state
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->current_state), &(rhs->current_state)))
  {
    return false;
  }
  // goal_point
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->goal_point), &(rhs->goal_point)))
  {
    return false;
  }
  // obstacles
  if (!rosidl_runtime_c__float__Sequence__are_equal(
      &(lhs->obstacles), &(rhs->obstacles)))
  {
    return false;
  }
  // num_trajectories
  if (lhs->num_trajectories != rhs->num_trajectories) {
    return false;
  }
  // predict_time
  if (lhs->predict_time != rhs->predict_time) {
    return false;
  }
  return true;
}

bool
dwa_planner_stanley__msg__TrajectoryRequest__copy(
  const dwa_planner_stanley__msg__TrajectoryRequest * input,
  dwa_planner_stanley__msg__TrajectoryRequest * output)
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
  // current_state
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->current_state), &(output->current_state)))
  {
    return false;
  }
  // goal_point
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->goal_point), &(output->goal_point)))
  {
    return false;
  }
  // obstacles
  if (!rosidl_runtime_c__float__Sequence__copy(
      &(input->obstacles), &(output->obstacles)))
  {
    return false;
  }
  // num_trajectories
  output->num_trajectories = input->num_trajectories;
  // predict_time
  output->predict_time = input->predict_time;
  return true;
}

dwa_planner_stanley__msg__TrajectoryRequest *
dwa_planner_stanley__msg__TrajectoryRequest__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__TrajectoryRequest * msg = (dwa_planner_stanley__msg__TrajectoryRequest *)allocator.allocate(sizeof(dwa_planner_stanley__msg__TrajectoryRequest), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(dwa_planner_stanley__msg__TrajectoryRequest));
  bool success = dwa_planner_stanley__msg__TrajectoryRequest__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
dwa_planner_stanley__msg__TrajectoryRequest__destroy(dwa_planner_stanley__msg__TrajectoryRequest * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    dwa_planner_stanley__msg__TrajectoryRequest__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__init(dwa_planner_stanley__msg__TrajectoryRequest__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__TrajectoryRequest * data = NULL;

  if (size) {
    data = (dwa_planner_stanley__msg__TrajectoryRequest *)allocator.zero_allocate(size, sizeof(dwa_planner_stanley__msg__TrajectoryRequest), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = dwa_planner_stanley__msg__TrajectoryRequest__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        dwa_planner_stanley__msg__TrajectoryRequest__fini(&data[i - 1]);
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
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__fini(dwa_planner_stanley__msg__TrajectoryRequest__Sequence * array)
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
      dwa_planner_stanley__msg__TrajectoryRequest__fini(&array->data[i]);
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

dwa_planner_stanley__msg__TrajectoryRequest__Sequence *
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  dwa_planner_stanley__msg__TrajectoryRequest__Sequence * array = (dwa_planner_stanley__msg__TrajectoryRequest__Sequence *)allocator.allocate(sizeof(dwa_planner_stanley__msg__TrajectoryRequest__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = dwa_planner_stanley__msg__TrajectoryRequest__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__destroy(dwa_planner_stanley__msg__TrajectoryRequest__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    dwa_planner_stanley__msg__TrajectoryRequest__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__are_equal(const dwa_planner_stanley__msg__TrajectoryRequest__Sequence * lhs, const dwa_planner_stanley__msg__TrajectoryRequest__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!dwa_planner_stanley__msg__TrajectoryRequest__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
dwa_planner_stanley__msg__TrajectoryRequest__Sequence__copy(
  const dwa_planner_stanley__msg__TrajectoryRequest__Sequence * input,
  dwa_planner_stanley__msg__TrajectoryRequest__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(dwa_planner_stanley__msg__TrajectoryRequest);
    dwa_planner_stanley__msg__TrajectoryRequest * data =
      (dwa_planner_stanley__msg__TrajectoryRequest *)realloc(output->data, allocation_size);
    if (!data) {
      return false;
    }
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!dwa_planner_stanley__msg__TrajectoryRequest__init(&data[i])) {
        /* free currently allocated and return false */
        for (; i-- > output->capacity; ) {
          dwa_planner_stanley__msg__TrajectoryRequest__fini(&data[i]);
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
    if (!dwa_planner_stanley__msg__TrajectoryRequest__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
