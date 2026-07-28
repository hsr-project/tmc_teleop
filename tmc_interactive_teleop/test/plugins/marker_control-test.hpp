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
#ifndef TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_TEST_HPP_
#define TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_TEST_HPP_

#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/server.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_server_goal_handle.hpp>
#include <std_msgs/msg/string.hpp>
#include <tmc_interactive_teleop/marker_control.hpp>

namespace tmc_interactive_teleop {

class MarkerControlTest1 : public AbstractMarkerControl {
 public:
  typedef boost::shared_ptr<MarkerControlTest1> Ptr;
  using AbstractMarkerControl::FeedbackConstPtr;
  using AbstractMarkerControl::name_;
  using AbstractMarkerControl::marker_;
  using AbstractMarkerControl::control_group_name_;
  using AbstractMarkerControl::server_;
  MarkerControlTest1();
  virtual ~MarkerControlTest1() {}
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const AbstractMarker::Ptr & marker, const std::vector<std::string> & menu_items,
    const boost::weak_ptr<InteractiveTeleop> & server);
  virtual void Callback(const FeedbackConstPtr & feedback);

 private:
  std::vector<std::string> params_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr test_result_pub_;
};

class MarkerControlTest2 : public AbstractMarkerControl {
 public:
  typedef boost::shared_ptr<MarkerControlTest2> Ptr;
  using AbstractMarkerControl::FeedbackConstPtr;
  using AbstractMarkerControl::name_;
  using AbstractMarkerControl::marker_;
  using AbstractMarkerControl::control_group_name_;
  using AbstractMarkerControl::server_;
  MarkerControlTest2();
  virtual ~MarkerControlTest2() {}
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const AbstractMarker::Ptr & marker, const std::vector<std::string> & menu_items,
    const boost::weak_ptr<InteractiveTeleop> & server);
  virtual void Callback(const FeedbackConstPtr & feedback);

 private:
  std::vector<std::string> params_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr test_result_pub_;
};
}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_TEST_HPP_
