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

#include "interactive_teleop_node.hpp"
#include <memory>
#include <string>
#include <vector>
#include <tmc_utils/parameters.hpp>
#include "tmc_interactive_teleop_msgs/msg/control_group_state.hpp"

namespace tmc_interactive_teleop {

InteractiveTeleopNode::InteractiveTeleopNode(
  rclcpp::Node::SharedPtr & private_node)
: private_node_(private_node),
  teleop_(new InteractiveTeleop(private_node)) {
  try {
    // Load configuration file name
    std::string config_file_name = tmc_utils::GetParameter(private_node, "config_file_name", "");
    plugin_loader_.reset(
      new PluginLoader(
        private_node_, config_file_name,
        boost::weak_ptr<tmc_interactive_teleop::InteractiveTeleop>(teleop_)));
    LoadConfig_();
    // Provide service
    switch_service_server_ =
      private_node_->create_service<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
      "switch_control_group",
      std::bind(
        &InteractiveTeleopNode::SwitchControlGroup_, this,
        std::placeholders::_1,
        std::placeholders::_2,
        std::placeholders::_3));

    list_service_server_ =
      private_node_->create_service<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
      "list_control_group",
      std::bind(
        &InteractiveTeleopNode::ListControlGroup_, this,
        std::placeholders::_1,
        std::placeholders::_2,
        std::placeholders::_3));

    reset_service_server_ =
      private_node_->create_service<tmc_interactive_teleop_msgs::srv::Reset>(
      "reset",
      std::bind(
        &InteractiveTeleopNode::Reset_, this,
        std::placeholders::_1,
        std::placeholders::_2,
        std::placeholders::_3));

    // Activate if there is a setting to make it Active at startup
    std::vector<std::string> init_active_control_group_names;
    private_node_->declare_parameter(
      "init_active_control_group_names",
      std::vector<std::string>({}));
    if (private_node->has_parameter("init_active_control_group_names")) {
      init_active_control_group_names = private_node_->get_parameter(
        "init_active_control_group_names").get_value<std::vector<std::string>>();
    }
    for (std::vector<std::string>::const_iterator it_name = init_active_control_group_names.begin();
      it_name != init_active_control_group_names.end(); ++it_name) {
      teleop_->Activate(*it_name);
    }
  } catch (const std::exception & ex) {
    RCLCPP_INFO_ONCE(private_node_->get_logger(), "%s", ex.what());
    throw ex;
  }
}

// Load settings
void InteractiveTeleopNode::LoadConfig_() {
  // Load control group name
  std::vector<std::string> control_group_names;
  if (!plugin_loader_->ParseControlGroup(control_group_names)) {
    throw std::runtime_error("No control group.");
  }

  // Register plugins belonging to the control group to the server
  for (std::vector<std::string>::const_iterator it_control_group = control_group_names.begin();
    it_control_group != control_group_names.end(); ++it_control_group) {
    bool has_plugin = false;
    // Marker control related
    std::vector<AbstractMarkerControl::Ptr> marker_controls;
    if (plugin_loader_->LoadPlugin(*it_control_group, marker_controls)) {
      for (std::vector<AbstractMarkerControl::Ptr>::const_iterator it_control =
        marker_controls.begin();
        it_control != marker_controls.end(); ++it_control) {
        teleop_->Insert(*it_control_group, *it_control);
        has_plugin = true;
      }
    }

    // Joystick control related
    std::vector<AbstractJoystickControl::Ptr> joystick_controls;
    if (plugin_loader_->LoadPlugin(*it_control_group, joystick_controls)) {
      for (std::vector<AbstractJoystickControl::Ptr>::const_iterator it_control =
        joystick_controls.begin();
        it_control != joystick_controls.end(); ++it_control) {
        teleop_->Insert(*it_control_group, *it_control);
        has_plugin = true;
      }
    }

    // One-time control related
    std::vector<AbstractOneTimeControl::Ptr> one_time_controls;
    if (plugin_loader_->LoadPlugin(*it_control_group, one_time_controls)) {
      for (std::vector<AbstractOneTimeControl::Ptr>::const_iterator it_control =
        one_time_controls.begin();
        it_control != one_time_controls.end(); ++it_control) {
        teleop_->Insert(*it_control_group, *it_control);
        has_plugin = true;
      }
    }
    if (!has_plugin) {
      throw std::runtime_error("control_group has no plugin members.");
    }
  }
}

void InteractiveTeleopNode::Run() {
  rclcpp::executors::MultiThreadedExecutor spinner;
  spinner.add_node(private_node_->get_node_base_interface());
  spinner.spin();
}

// Service to switch the state of the control group
bool InteractiveTeleopNode::SwitchControlGroup_(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request> req,
  std::shared_ptr<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response> res) {
  switch (req->type) {
    case tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::DEACTIVATE: {
      res->result = teleop_->Deactivate(req->control_group_name);
      break;
    }
    case tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::ACTIVATE: {
      res->result = teleop_->Activate(req->control_group_name);
      break;
    }
    case tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::TOGGLE: {
      res->result = teleop_->Toggle(req->control_group_name);
      break;
    }
    default: {
      RCLCPP_WARN(private_node_->get_logger(), "Invalid SwitchControlGroup type is requested.");
      res->result = false;
    }
  }
  res->state.name = req->control_group_name;
  if (teleop_->IsActive(req->control_group_name)) {
    res->state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE;
  } else {
    res->state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE;
  }
  return true;
}

// Service to get the state of the control group
bool InteractiveTeleopNode::ListControlGroup_(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request> req,
  std::shared_ptr<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response> res) {
  res->result = true;
  std::vector<std::string> control_group_names;

  // If control_group_names is empty, return all states
  if (req->control_group_names.empty()) {
    control_group_names = teleop_->all_control_group_names();
  } else {
    // Check if the requested control_group_names exist
    for (std::vector<std::string>::const_iterator it_name = req->control_group_names.begin();
      it_name != req->control_group_names.end(); ++it_name) {
      if (!teleop_->Exists(*it_name)) {
        res->result = false;
      }
    }
    // Adopt if all exist
    if (res->result) {
      control_group_names = req->control_group_names;
    }
  }

  // Query state
  res->states.states.clear();
  for (std::vector<std::string>::const_iterator it_name = control_group_names.begin();
    it_name != control_group_names.end(); ++it_name) {
    tmc_interactive_teleop_msgs::msg::ControlGroupState state;
    state.name = *it_name;
    if (teleop_->IsActive(*it_name)) {
      state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE;
    } else {
      state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE;
    }
    res->states.states.push_back(state);
  }
  return true;
}

// Disable all control groups
bool InteractiveTeleopNode::Reset_(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<tmc_interactive_teleop_msgs::srv::Reset::Request> req,
  std::shared_ptr<tmc_interactive_teleop_msgs::srv::Reset::Response> res) {
  std::vector<std::string> active_control_group_names = teleop_->active_control_group_names();
  for (std::vector<std::string>::const_iterator it_name = active_control_group_names.begin();
    it_name != active_control_group_names.end(); ++it_name) {
    if (!teleop_->Deactivate(*it_name)) {
      res->result = false;
    }
  }
  res->result = true;
  return true;
}

}  // namespace tmc_interactive_teleop
