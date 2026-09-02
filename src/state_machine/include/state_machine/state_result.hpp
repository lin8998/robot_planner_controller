#ifndef STATE_MACHINE__STATE_RESULT_HPP_
#define STATE_MACHINE__STATE_RESULT_HPP_

namespace state_machine
{

enum class StateResult
{
  RUNNING,
  SUCCEEDED,
  FAILED,
  CANCELED
};

enum class TaskStatus
{
  IDLE,
  RUNNING,
  SUCCEEDED,
  FAILED,
  CANCELED
};

}  // namespace state_machine

#endif  // STATE_MACHINE__STATE_RESULT_HPP_
