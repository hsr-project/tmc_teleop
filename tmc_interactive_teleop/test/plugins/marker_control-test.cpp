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
#include "marker_control-test.hpp"

namespace tmc_interactive_teleop {
MarkerControlTest1::MarkerControlTest1() {}

void MarkerControlTest1::Initialize(
  rclcpp::Node::SharedPtr & node,
  const std::string & name, const std::vector<std::string> & params,
  const AbstractMarker::Ptr & marker, const std::vector<std::string> & menu_items,
  const boost::weak_ptr<InteractiveTeleop> & server) {
  test_result_pub_ = node->create_publisher<std_msgs::msg::String>(
    "test_result", rclcpp::SystemDefaultsQoS());

  params_ = params;
  marker_ = marker;
  server_ = server;
  menu_items_ = menu_items;
  // Add the prefix "params" to check if the parameter can be read
  for (uint8_t i = 0; i < params_.size(); i++) {
    name_ += params_[i] + "_";
  }
  name_ += name;
}

void MarkerControlTest1::Callback(const FeedbackConstPtr & feedback) {
  // Return a String to test if the callback has been invoked
  std_msgs::msg::String test_result;
  test_result.data = "name:" + name_ + ":marker_name:" + marker_->marker().name;
  test_result_pub_->publish(test_result);
}

MarkerControlTest2::MarkerControlTest2() {}

void MarkerControlTest2::Initialize(
  rclcpp::Node::SharedPtr & node,
  const std::string & name, const std::vector<std::string> & params,
  const AbstractMarker::Ptr & marker, const std::vector<std::string> & menu_items,
  const boost::weak_ptr<InteractiveTeleop> & server) {
  test_result_pub_ = node->create_publisher<std_msgs::msg::String>(
    "test_result", rclcpp::SystemDefaultsQoS());

  params_ = params;
  marker_ = marker;
  server_ = server;
  // Add the prefix "params" to check if the parameter can be read
  for (uint8_t i = 0; i < params_.size(); i++) {
    name_ += params_[i] + "_";
  }
  name_ += name;
}

void MarkerControlTest2::Callback(const FeedbackConstPtr & feedback) {
  // Return a String to test if the callback has been invoked
  std_msgs::msg::String test_result;
  test_result.data = "name:" + name_ + ":marker_name:" + marker_->marker().name;
  test_result_pub_->publish(test_result);
}
}  // namespace tmc_interactive_teleop
