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
#ifndef TMC_INTERACTIVE_TELEOP_MARKER_TEST_HPP_
#define TMC_INTERACTIVE_TELEOP_MARKER_TEST_HPP_

#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/server.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_server_goal_handle.hpp>
#include <tmc_interactive_teleop/marker.hpp>

namespace tmc_interactive_teleop {

class MarkerTest1 : public AbstractMarker {
 public:
  typedef boost::shared_ptr<MarkerTest1> Ptr;
  using AbstractMarker::marker_;
  MarkerTest1() {}
  virtual ~MarkerTest1() {}
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const boost::weak_ptr<tmc_interactive_teleop::InteractiveTeleop> & server,
    const std::string & tf_prefix) {
    // Add the prefix "params" to check if the param can be read
    for (uint8_t i = 0; i < params.size(); i++) {
      marker_.name += params[i] + "_";
    }
    marker_.name += name;
  }
};

class MarkerTest2 : public AbstractMarker {
 public:
  typedef boost::shared_ptr<MarkerTest2> Ptr;
  using AbstractMarker::marker_;
  MarkerTest2() {}
  virtual ~MarkerTest2() {}
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const boost::weak_ptr<tmc_interactive_teleop::InteractiveTeleop> & server,
    const std::string & tf_prefix) {
    // Add the prefix "params" to check if the param can be read
    for (uint8_t i = 0; i < params.size(); i++) {
      marker_.name += params[i] + "_";
    }
    marker_.name += name;
  }
};
}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_MARKER_TEST_HPP_
