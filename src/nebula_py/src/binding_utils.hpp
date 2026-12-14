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

template <typename Message>
Message deserialize(const py::bytes & data)
{
  const std::string prefix =
    std::string("Could not deserialize ") + rosidl_generator_traits::name<Message>() + ": ";
  const std::string_view bytes = data;
  if (bytes.empty()) throw std::invalid_argument(prefix + "the serialized message is empty");
  rclcpp::SerializedMessage serialized(bytes.size());
  auto & buffer = serialized.get_rcl_serialized_message();
  std::memcpy(buffer.buffer, bytes.data(), bytes.size());
  buffer.buffer_length = bytes.size();
  Message message;
  try {
    rclcpp::Serialization<Message>().deserialize_message(&serialized, &message);
  } catch (const std::runtime_error & error) {
    throw std::invalid_argument(prefix + error.what());
  }
  return message;
}

template <typename Message>
py::bytes serialize(const Message & message)
{
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<Message>().serialize_message(&message, &serialized);
  const auto & buffer = serialized.get_rcl_serialized_message();
  return py::bytes(reinterpret_cast<const char *>(buffer.buffer), buffer.buffer_length);
}

/// Safe for synchronous decoders and native worker threads while Python is running.
class PythonLogger final : public drivers::loggers::Logger
{
public:
  explicit PythonLogger(std::string name) : name_(std::move(name))
  {
    py::gil_scoped_acquire gil;
    logger_ = py::module_::import("logging").attr("getLogger")(name_);
  }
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
