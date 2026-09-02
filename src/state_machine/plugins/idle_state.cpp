#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "state_machine/state.hpp"

namespace state_machine
{

class IdleState : public State
{
public:
  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name) override
  {
    (void)parent;
    (void)name;
  }

  PortDefinitions providedPorts() const override
  {
    return {};
  }

  void onEnter() override {}

  StateResult onTick(StatePorts & ports) override
  {
    (void)ports;
    return StateResult::RUNNING;
  }

  void onExit() override {}
  void cancel() override {}
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::IdleState, state_machine::State)
