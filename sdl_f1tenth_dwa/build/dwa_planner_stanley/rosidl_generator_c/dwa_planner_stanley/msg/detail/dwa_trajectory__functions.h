// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from dwa_planner_stanley:msg/DWATrajectory.idl
// generated code does not contain a copyright notice

#ifndef DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__FUNCTIONS_H_
#define DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "dwa_planner_stanley/msg/rosidl_generator_c__visibility_control.h"

#include "dwa_planner_stanley/msg/detail/dwa_trajectory__struct.h"

/// Initialize msg/DWATrajectory message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * dwa_planner_stanley__msg__DWATrajectory
 * )) before or use
 * dwa_planner_stanley__msg__DWATrajectory__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__init(dwa_planner_stanley__msg__DWATrajectory * msg);

/// Finalize msg/DWATrajectory message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
void
dwa_planner_stanley__msg__DWATrajectory__fini(dwa_planner_stanley__msg__DWATrajectory * msg);

/// Create msg/DWATrajectory message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * dwa_planner_stanley__msg__DWATrajectory__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
dwa_planner_stanley__msg__DWATrajectory *
dwa_planner_stanley__msg__DWATrajectory__create();

/// Destroy msg/DWATrajectory message.
/**
 * It calls
 * dwa_planner_stanley__msg__DWATrajectory__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
void
dwa_planner_stanley__msg__DWATrajectory__destroy(dwa_planner_stanley__msg__DWATrajectory * msg);

/// Check for msg/DWATrajectory message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__are_equal(const dwa_planner_stanley__msg__DWATrajectory * lhs, const dwa_planner_stanley__msg__DWATrajectory * rhs);

/// Copy a msg/DWATrajectory message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__copy(
  const dwa_planner_stanley__msg__DWATrajectory * input,
  dwa_planner_stanley__msg__DWATrajectory * output);

/// Initialize array of msg/DWATrajectory messages.
/**
 * It allocates the memory for the number of elements and calls
 * dwa_planner_stanley__msg__DWATrajectory__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__init(dwa_planner_stanley__msg__DWATrajectory__Sequence * array, size_t size);

/// Finalize array of msg/DWATrajectory messages.
/**
 * It calls
 * dwa_planner_stanley__msg__DWATrajectory__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
void
dwa_planner_stanley__msg__DWATrajectory__Sequence__fini(dwa_planner_stanley__msg__DWATrajectory__Sequence * array);

/// Create array of msg/DWATrajectory messages.
/**
 * It allocates the memory for the array and calls
 * dwa_planner_stanley__msg__DWATrajectory__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
dwa_planner_stanley__msg__DWATrajectory__Sequence *
dwa_planner_stanley__msg__DWATrajectory__Sequence__create(size_t size);

/// Destroy array of msg/DWATrajectory messages.
/**
 * It calls
 * dwa_planner_stanley__msg__DWATrajectory__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
void
dwa_planner_stanley__msg__DWATrajectory__Sequence__destroy(dwa_planner_stanley__msg__DWATrajectory__Sequence * array);

/// Check for msg/DWATrajectory message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__are_equal(const dwa_planner_stanley__msg__DWATrajectory__Sequence * lhs, const dwa_planner_stanley__msg__DWATrajectory__Sequence * rhs);

/// Copy an array of msg/DWATrajectory messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_dwa_planner_stanley
bool
dwa_planner_stanley__msg__DWATrajectory__Sequence__copy(
  const dwa_planner_stanley__msg__DWATrajectory__Sequence * input,
  dwa_planner_stanley__msg__DWATrajectory__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // DWA_PLANNER_STANLEY__MSG__DETAIL__DWA_TRAJECTORY__FUNCTIONS_H_
