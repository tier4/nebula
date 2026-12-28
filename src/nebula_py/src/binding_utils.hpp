// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// What the Python bindings of all vendors have in common.

#pragma once

#include <nebula_core_common/loggers/logger.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosidl_runtime_cpp/traits.hpp>

#include <pybind11/pybind11.h>

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace nebula::python
{
namespace py = pybind11;

/// @throws std::invalid_argument (ValueError in Python) if `data` is not a valid serialized MsgT
template <typename MsgT>
MsgT deserialize(const py::bytes & data)
{
  const std::string error_prefix =
    std::string("Could not deserialize ") + rosidl_generator_traits::name<MsgT>() + ": ";

  const std::string_view buffer = data;
  if (buffer.empty()) {
    throw std::invalid_argument(error_prefix + "the serialized message is empty");
  }

  rclcpp::SerializedMessage serialized(buffer.size());
  auto & rcl_msg = serialized.get_rcl_serialized_message();
  std::memcpy(rcl_msg.buffer, buffer.data(), buffer.size());
  rcl_msg.buffer_length = buffer.size();

  MsgT msg;
  try {
    rclcpp::Serialization<MsgT>().deserialize_message(&serialized, &msg);
  } catch (const std::runtime_error & e) {
    throw std::invalid_argument(error_prefix + e.what());
  }
  return msg;
}

template <typename MsgT>
py::bytes serialize(const MsgT & msg)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<MsgT>().serialize_message(&msg, &serialized);
  const auto & rcl_msg = serialized.get_rcl_serialized_message();
  return py::bytes(reinterpret_cast<const char *>(rcl_msg.buffer), rcl_msg.buffer_length);
}

/// Forwards to Python's `logging`. Acquires the GIL itself, so that decoders which log from a
/// native worker thread, or after releasing the GIL, do not crash the interpreter.
class PythonLogger final : public nebula::drivers::loggers::Logger
{
public:
  explicit PythonLogger(std::string name) : name_(std::move(name))
  {
    py::gil_scoped_acquire gil;
    logger_ = py::module_::import("logging").attr("getLogger")(name_);
  }

  /// Dropping the last reference to a Python object is itself a call into Python.
  ~PythonLogger() override
  {
    py::gil_scoped_acquire gil;
    logger_ = py::object{};
  }

  void debug(const std::string & message) override { log("debug", message); }
  void info(const std::string & message) override { log("info", message); }
  void warn(const std::string & message) override { log("warning", message); }
  void error(const std::string & message) override { log("error", message); }

  std::shared_ptr<Logger> child(const std::string & name) override
  {
    return std::make_shared<PythonLogger>(name_ + "." + name);
  }

private:
  void log(const char * level, const std::string & message)
  {
    py::gil_scoped_acquire gil;
    logger_.attr(level)(message);
  }

  std::string name_;
  py::object logger_;
};
}  // namespace nebula::python
