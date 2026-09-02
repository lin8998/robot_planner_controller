#ifndef CONTROLLER__EXCEPTIONS_HPP_
#define CONTROLLER__EXCEPTIONS_HPP_

#include <stdexcept>
#include <string>

namespace controller
{

class ControllerException : public std::runtime_error
{
public:
  explicit ControllerException(const std::string & message)
  : std::runtime_error(message) {}
};

class InvalidPath : public ControllerException
{
public:
  explicit InvalidPath(const std::string & message)
  : ControllerException(message) {}
};

class ControllerTFError : public ControllerException
{
public:
  explicit ControllerTFError(const std::string & message)
  : ControllerException(message) {}
};

class NoValidControl : public ControllerException
{
public:
  explicit NoValidControl(const std::string & message)
  : ControllerException(message) {}
};

class CollisionAhead : public NoValidControl
{
public:
  explicit CollisionAhead(const std::string & message)
  : NoValidControl(message) {}
};

}  // namespace controller

#endif  // CONTROLLER__EXCEPTIONS_HPP_
