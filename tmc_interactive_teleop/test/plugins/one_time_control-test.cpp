/*
Copyright (c) 2026 TOYOTA MOTOR CORPORATION
All rights reserved.
Redistribution and use in source and binary forms, with or without
modification, are permitted (subject to the limitations in the disclaimer
below) provided that the following conditions are met:
* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.
* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.
* Neither the name of the copyright holder nor the names of its contributors may be used
  to endorse or promote products derived from this software without specific
  prior written permission.
NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
DAMAGE.
*/

#include <string>
#include <vector>
#include "one_time_control-test.hpp"

namespace tmc_interactive_teleop {
OneTimeControlTest1::OneTimeControlTest1() {}

void OneTimeControlTest1::Initialize(
  rclcpp::Node::SharedPtr & node,
  const std::string & name, const std::vector<std::string> & params,
  const boost::weak_ptr<InteractiveTeleop> & server) {
  test_result_pub_ = node->create_publisher<std_msgs::msg::String>(
    "test_result", rclcpp::SystemDefaultsQoS());

  params_ = params;
  server_ = server;
  // Add the prefix "params" to check if the parameter can be read
  for (uint8_t i = 0; i < params_.size(); i++) {
    name_ += params_[i] + "_";
  }
  name_ += name;
}

void OneTimeControlTest1::Activate() {
  // Return a String to test if it was called
  std_msgs::msg::String test_result;
  test_result.data = "Activate:name:" + name_;
  test_result_pub_->publish(test_result);
}

void OneTimeControlTest1::Deactivate() {
  // Return a String to test if it was called
  std_msgs::msg::String test_result;
  test_result.data = "Deactivate:name:" + name_;
  test_result_pub_->publish(test_result);
}

OneTimeControlTest2::OneTimeControlTest2() {}

void OneTimeControlTest2::Initialize(
  rclcpp::Node::SharedPtr & node,
  const std::string & name, const std::vector<std::string> & params,
  const boost::weak_ptr<InteractiveTeleop> & server) {
  test_result_pub_ = node->create_publisher<std_msgs::msg::String>(
    "test_result", rclcpp::SystemDefaultsQoS());

  params_ = params;
  server_ = server;
  // Add the prefix "params" to check if the parameter can be read
  for (uint8_t i = 0; i < params_.size(); i++) {
    name_ += params_[i] + "_";
  }
  name_ += name;
}

void OneTimeControlTest2::Activate() {
  // Return a String to test if it was called
  std_msgs::msg::String test_result;
  test_result.data = "Activate:name:" + name_;
  test_result_pub_->publish(test_result);
}

void OneTimeControlTest2::Deactivate() {
  // Return a String to test if it was called
  std_msgs::msg::String test_result;
  test_result.data = "Deactivate:name:" + name_;
  test_result_pub_->publish(test_result);
}
}  // namespace tmc_interactive_teleop
