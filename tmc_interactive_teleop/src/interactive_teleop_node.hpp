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
#ifndef TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_NODE_HPP_
#define TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_NODE_HPP_

#include <memory>
#include <string>
#include <boost/utility.hpp>
#include "plugin_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tmc_interactive_teleop/interactive_teleop.hpp"
#include "tmc_interactive_teleop_msgs/srv/list_control_group.hpp"
#include "tmc_interactive_teleop_msgs/srv/reset.hpp"
#include "tmc_interactive_teleop_msgs/srv/switch_control_group.hpp"

namespace tmc_interactive_teleop {

/// @class InteractiveTeleopNode
/// @brief Interactive control node class
class InteractiveTeleopNode : private boost::noncopyable {
 public:
  explicit InteractiveTeleopNode(rclcpp::Node::SharedPtr & private_node);

  void Run();

 private:
  /// Load settings
  void LoadConfig_();

  /// Service to toggle the state of the control group
  bool SwitchControlGroup_(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request> req,
    std::shared_ptr<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response> res);

  /// Service to get the state of the control group
  bool ListControlGroup_(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request> req,
    std::shared_ptr<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response> res);

  /// Service to disable all control groups
  bool Reset_(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<tmc_interactive_teleop_msgs::srv::Reset::Request> req,
    std::shared_ptr<tmc_interactive_teleop_msgs::srv::Reset::Response> res);

  /// Node handle
  rclcpp::Node::SharedPtr private_node_;

  /// Plugin loader
  PluginLoader::Ptr plugin_loader_;

  /// Interactive control
  InteractiveTeleop::Ptr teleop_;

  /// Service server to switch the state of the control group
  rclcpp::Service<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>::SharedPtr
    switch_service_server_;

  /// Service server to get the state of the control group
  rclcpp::Service<tmc_interactive_teleop_msgs::srv::ListControlGroup>::SharedPtr
    list_service_server_;

  /// Service server to disable all control groups
  rclcpp::Service<tmc_interactive_teleop_msgs::srv::Reset>::SharedPtr reset_service_server_;

  // Get parameters with default values
  template<typename ParameterType>
  auto GetParameter(
    const rclcpp::Node::SharedPtr & node,
    const std::string & name,
    const ParameterType & default_value) {
    if (!node->has_parameter(name)) {
      return node->declare_parameter<ParameterType>(name, default_value);
    } else {
      return node->get_parameter(name).get_value<ParameterType>();
    }
  }
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_NODE_HPP_
