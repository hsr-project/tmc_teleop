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
#ifndef TMC_INTERACTIVE_TELEOP_PLUGIN_LOADER_HPP_
#define TMC_INTERACTIVE_TELEOP_PLUGIN_LOADER_HPP_

#include <string>
#include <vector>
#include <boost/shared_ptr.hpp>
#include <pluginlib/class_loader.hpp>
#include "rclcpp/rclcpp.hpp"
#include "tmc_interactive_teleop/interactive_teleop.hpp"
#include "xml_property_parser.hpp"

namespace tmc_interactive_teleop {

/// @class PluginLoader
/// @brief Class for loading plugins for InteractiveTeleopNode
class PluginLoader {
 public:
  typedef boost::shared_ptr<PluginLoader> Ptr;

  /// Constructor
  /// @param [in] node ROS node pointer
  /// @param [in] file_name Configuration file name
  /// @param [in] server Server
  PluginLoader(
    rclcpp::Node::SharedPtr & node, const std::string & file_name,
    const boost::weak_ptr<InteractiveTeleop> & server);
  ~PluginLoader() {}

  /// Parse the control group name
  /// @param [out] Control group name
  /// @return true: Success false: Failure or does not exist
  bool ParseControlGroup(std::vector<std::string> & dst_control_group_names);

  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin(
    const std::string & control_group_name,
    std::vector<AbstractMarkerControl::Ptr> & dst_plugin);

  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin(
    const std::string & control_group_name,
    std::vector<AbstractJoystickControl::Ptr> & dst_plugin);

  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin(
    const std::string & control_group_name,
    std::vector<AbstractOneTimeControl::Ptr> & dst_plugin);

 private:
  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] plugin_name Plugin name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin_(
    const std::string & control_group_name, const std::string & plugin_name,
    AbstractMarkerControl::Ptr & dst_plugin);

  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] plugin_name Plugin name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin_(
    const std::string & control_group_name, const std::string & plugin_name,
    AbstractJoystickControl::Ptr & dst_plugin);

  /// Load plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] plugin_name Plugin name
  /// @param [out] dst_plugin Plugin
  /// @return true: Success false: Failure or does not exist
  bool LoadPlugin_(
    const std::string & control_group_name, const std::string & plugin_name,
    AbstractOneTimeControl::Ptr & dst_plugin);

  /// Get the plugin names belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] tag_name Tag name
  /// @param [out] dst_plugin_names Plugin names
  /// @return true: Success false: Failure or does not exist
  bool ParsePluginNames_(
    const std::string & control_group_name, const std::string & tag_name,
    std::vector<std::string> & dst_plugin_names);

  /// Get the types and parameters of plugins belonging to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] tag_name Tag name
  /// @param [in] plugin_name Plugin name
  /// @param [out] dst_plugin_type Plugin type
  /// @param [out] dst_params List of parameters
  /// @return true: Success false: Failure or does not exist
  bool ParsePlugin_(
    const std::string & control_group_name, const std::string & tag_name,
    const std::string & plugin_name,
    std::string & dst_plugin_type, std::vector<std::string> & dst_params);

  /// Node handle
  rclcpp::Node::SharedPtr node_;

  /// Marker class loader
  pluginlib::ClassLoader<tmc_interactive_teleop::AbstractMarker> marker_loader_;

  /// Marker control class loader
  pluginlib::ClassLoader<tmc_interactive_teleop::AbstractMarkerControl> marker_control_loader_;

  /// Joystick control class loader
  pluginlib::ClassLoader<tmc_interactive_teleop::AbstractJoystickControl> joystick_control_loader_;

  /// One-time control class loader
  pluginlib::ClassLoader<tmc_interactive_teleop::AbstractOneTimeControl> one_time_control_loader_;

  /// XML parser
  XmlPropertyParser::Ptr parser_;

  /// Control server
  boost::weak_ptr<tmc_interactive_teleop::InteractiveTeleop> server_;
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_PLUGIN_LOADER_HPP_
