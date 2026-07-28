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
/// @author   Kiyohiro Sogen
#ifndef TMC_INTERACTIVE_TELEOP_MARKER_HPP_
#define TMC_INTERACTIVE_TELEOP_MARKER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <boost/shared_ptr.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>

namespace tmc_interactive_teleop {

class InteractiveTeleop;

/// @class AbstractMarker
/// @brief Abstract class for control markers
class AbstractMarker {
 public:
  typedef std::shared_ptr<AbstractMarker> Ptr;
  typedef visualization_msgs::msg::InteractiveMarker Marker;

  virtual ~AbstractMarker() {}

  /// Initialization
  /// @param [in] name  Name
  /// @param [in] params General parameter list
  /// @param [in] server Control server
  /// @param [in] tf_prefix tf prefix
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const boost::weak_ptr<InteractiveTeleop> & server,
    const std::string & tf_prefix) = 0;

  virtual std::string name() const {return marker_.name;}

  virtual const Marker & marker() const {return marker_;}

  /// Update markers based on joint angle information
  /// @param [in] joint_state Joint angle information
  virtual void UpdateMarker(const sensor_msgs::msg::JointState & joint_state) {}

 protected:
  AbstractMarker() {}

  /// Appearance of control markers
  Marker marker_;
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_MARKER_HPP_
