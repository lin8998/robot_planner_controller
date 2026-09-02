#ifndef STATE_MACHINE__BLACKBOARD_HPP_
#define STATE_MACHINE__BLACKBOARD_HPP_

#include <any>
#include <mutex>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <utility>

#include "state_machine/state_ports.hpp"

namespace state_machine
{

class Blackboard
{
public:
  template<typename T>
  void set(const PortKey<T> & key, const T & value)
  {
    setAny(key.name, std::type_index(typeid(T)), std::any(value));
  }

  template<typename T>
  bool get(const PortKey<T> & key, T & value) const
  {
    std::any stored_value;
    if (!getAnyIfPresent(key.name, std::type_index(typeid(T)), stored_value)) {
      return false;
    }
    value = std::any_cast<T>(stored_value);
    return true;
  }

  void setAny(
    const std::string & name,
    const std::type_index & type,
    std::any value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto existing = values_.find(name);
    if (existing != values_.end() && existing->second.type != type) {
      throw std::runtime_error("Blackboard 端口类型冲突: " + name);
    }
    values_.insert_or_assign(name, Entry(type, std::move(value)));
  }

  std::any getAny(
    const std::string & name,
    const std::type_index & type) const
  {
    std::any value;
    if (!getAnyIfPresent(name, type, value)) {
      throw std::runtime_error("Blackboard 缺少输入端口: " + name);
    }
    return value;
  }

private:
  struct Entry
  {
    Entry(std::type_index entry_type, std::any entry_value)
    : type(entry_type), value(std::move(entry_value)) {}

    std::type_index type;
    std::any value;
  };

  bool getAnyIfPresent(
    const std::string & name,
    const std::type_index & type,
    std::any & value) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto entry = values_.find(name);
    if (entry == values_.end()) {
      return false;
    }
    if (entry->second.type != type) {
      throw std::runtime_error("Blackboard 端口读取类型错误: " + name);
    }
    value = entry->second.value;
    return true;
  }

  mutable std::mutex mutex_;
  std::unordered_map<std::string, Entry> values_;
};

}  // namespace state_machine

#endif  // STATE_MACHINE__BLACKBOARD_HPP_
