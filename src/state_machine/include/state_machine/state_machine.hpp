#ifndef STATE_MACHINE__STATE_MACHINE_HPP_
#define STATE_MACHINE__STATE_MACHINE_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "state_machine/state_ports.hpp"
#include "state_machine/state.hpp"
#include "state_machine/state_result.hpp"

namespace state_machine
{

class Blackboard;

struct Feedback
{
  float distance_remaining{0.0F};
  float current_speed{0.0F};
  uint16_t number_of_recoveries{0};
};

class StateMachine
{
public:
  StateMachine();
  ~StateMachine();

  void configure(const rclcpp::Node::WeakPtr & parent);
  bool start(
    const geometry_msgs::msg::PoseStamped & goal,
    const std::string & planner_id,
    const std::string & controller_id,
    const std::string & goal_checker_id);
  TaskStatus tick();
  void cancel();

  bool isRunning() const;
  std::string getCurrentStateName() const;
  Feedback getFeedback() const;

private:
  void loadStatePlugins();
  void transitionTo(const std::string & state_id);
  TaskStatus finish(TaskStatus status);

  rclcpp::Node::WeakPtr node_;
  pluginlib::ClassLoader<State> state_loader_;
  std::unordered_map<std::string, State::Ptr> states_;
  std::vector<std::string> state_ids_;

  std::shared_ptr<Blackboard> blackboard_;
  State::Ptr current_state_;
  std::unique_ptr<StatePorts> current_ports_;
  std::string current_state_id_;
  std::string idle_state_id_{"Idle"};
  std::string planning_state_id_{"Planning"};
  std::string follow_path_state_id_{"FollowPath"};
  std::string obstacle_waiting_state_id_{"ObstacleWaiting"};

  int max_obstacle_replans_{3};
  int obstacle_replans_{0};

  bool initialized_{false};
  bool running_{false};
};

}  // namespace state_machine

#endif  // STATE_MACHINE__STATE_MACHINE_HPP_
