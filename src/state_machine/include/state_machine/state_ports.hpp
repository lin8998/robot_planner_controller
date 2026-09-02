#ifndef STATE_MACHINE__STATE_PORTS_HPP_
#define STATE_MACHINE__STATE_PORTS_HPP_

#include <any>
#include <memory>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace state_machine
{

class Blackboard;
class StateMachine;

template<typename T>
struct PortKey
{
  const char * name;
};

namespace keys
{

inline constexpr PortKey<geometry_msgs::msg::PoseStamped> Goal{"goal"};
inline constexpr PortKey<std::string> PlannerId{"planner_id"};
inline constexpr PortKey<nav_msgs::msg::Path> Path{"path"};
inline constexpr PortKey<std::string> ControllerId{"controller_id"};
inline constexpr PortKey<std::string> GoalCheckerId{"goal_checker_id"};
inline constexpr PortKey<float> DistanceRemaining{"distance_remaining"};
inline constexpr PortKey<float> CurrentSpeed{"current_speed"};
inline constexpr PortKey<bool> RecoveryRequested{"recovery_requested"};
inline constexpr PortKey<nav_msgs::msg::Path> OdomHistory{"odom_history"};

}  // namespace keys

enum class PortDirection
{
  INPUT,
  OUTPUT
};

struct PortDefinition
{
  PortDefinition(
    std::string port_name,
    std::type_index port_type,
    PortDirection port_direction)
  : name(std::move(port_name)), type(port_type), direction(port_direction) {}

  std::string name;
  std::type_index type;
  PortDirection direction;
};

using PortDefinitions = std::vector<PortDefinition>;

template<typename T>
PortDefinition inputPort(const PortKey<T> & key)
{
  return PortDefinition(key.name, std::type_index(typeid(T)), PortDirection::INPUT);
}

template<typename T>
PortDefinition outputPort(const PortKey<T> & key)
{
  return PortDefinition(key.name, std::type_index(typeid(T)), PortDirection::OUTPUT);
}

class StatePorts
{
public:
  ~StatePorts();

  template<typename T>
  T getInput(const PortKey<T> & key) const
  {
    return std::any_cast<T>(readInput(key.name, std::type_index(typeid(T))));
  }

  template<typename T>
  void setOutput(const PortKey<T> & key, const T & value)
  {
    writeOutput(key.name, std::type_index(typeid(T)), std::any(value));
  }

private:
  StatePorts(
    const std::shared_ptr<Blackboard> & blackboard,
    const PortDefinitions & definitions);

  std::any readInput(
    const std::string & name,
    const std::type_index & type) const;
  void writeOutput(
    const std::string & name,
    const std::type_index & type,
    std::any value);

  std::shared_ptr<Blackboard> blackboard_;
  std::unordered_map<std::string, std::type_index> inputs_;
  std::unordered_map<std::string, std::type_index> outputs_;

  friend class StateMachine;
};

}  // namespace state_machine

#endif  // STATE_MACHINE__STATE_PORTS_HPP_
