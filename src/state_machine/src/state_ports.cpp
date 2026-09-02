#include "state_machine/state_ports.hpp"

#include <stdexcept>
#include <utility>

#include "blackboard.hpp"

namespace state_machine
{

StatePorts::StatePorts(
  const std::shared_ptr<Blackboard> & blackboard,
  const PortDefinitions & definitions)
: blackboard_(blackboard)
{
  for (const auto & definition : definitions) {
    auto & ports = definition.direction == PortDirection::INPUT ? inputs_ : outputs_;
    const auto inserted = ports.emplace(definition.name, definition.type);
    if (!inserted.second && inserted.first->second != definition.type) {
      throw std::runtime_error("状态端口重复且类型不一致: " + definition.name);
    }
  }
}

StatePorts::~StatePorts() = default;

std::any StatePorts::readInput(
  const std::string & name,
  const std::type_index & type) const
{
  const auto input = inputs_.find(name);
  if (input == inputs_.end()) {
    throw std::runtime_error("状态没有声明输入端口: " + name);
  }
  if (input->second != type) {
    throw std::runtime_error("状态输入端口类型错误: " + name);
  }
  return blackboard_->getAny(name, type);
}

void StatePorts::writeOutput(
  const std::string & name,
  const std::type_index & type,
  std::any value)
{
  const auto output = outputs_.find(name);
  if (output == outputs_.end()) {
    throw std::runtime_error("状态没有声明输出端口: " + name);
  }
  if (output->second != type) {
    throw std::runtime_error("状态输出端口类型错误: " + name);
  }
  blackboard_->setAny(name, type, std::move(value));
}

}  // namespace state_machine
