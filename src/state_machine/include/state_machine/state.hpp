#ifndef STATE_MACHINE__STATE_HPP_
#define STATE_MACHINE__STATE_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "state_machine/state_ports.hpp"
#include "state_machine/state_result.hpp"

namespace state_machine
{

class State
{
public:
  using Ptr = std::shared_ptr<State>;

  virtual ~State() = default;

  virtual void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name) = 0;
  virtual PortDefinitions providedPorts() const = 0;
  virtual void onEnter() = 0;
  virtual StateResult onTick(StatePorts & ports) = 0;
  virtual void onExit() = 0;
  virtual void cancel() = 0;
};

}  // namespace state_machine

#endif  // STATE_MACHINE__STATE_HPP_
