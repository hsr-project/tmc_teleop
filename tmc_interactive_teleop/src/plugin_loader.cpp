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

#include "plugin_loader.hpp"
#include <algorithm>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"

namespace tmc_interactive_teleop {

// Constructor
PluginLoader::PluginLoader(
  rclcpp::Node::SharedPtr & node,
  const std::string & file_name,
  const boost::weak_ptr<InteractiveTeleop> & server)
: marker_loader_("tmc_interactive_teleop", "tmc_interactive_teleop::AbstractMarker"),
  marker_control_loader_("tmc_interactive_teleop", "tmc_interactive_teleop::AbstractMarkerControl"),
  joystick_control_loader_("tmc_interactive_teleop",
    "tmc_interactive_teleop::AbstractJoystickControl"),
  one_time_control_loader_("tmc_interactive_teleop",
    "tmc_interactive_teleop::AbstractOneTimeControl"),
  parser_(new XmlPropertyParser(file_name)),
  server_(server),
  node_(node) {}

// Parse the control group
bool PluginLoader::ParseControlGroup(std::vector<std::string> & dst_control_group_names) {
  if (!parser_->ParseChildAttributes(
      "interactive_teleop", "control_group", "name",
      dst_control_group_names)) {
    return false;
  }
  // Check if the control group name is unique
  for (std::vector<std::string>::const_iterator it_name = dst_control_group_names.begin();
    it_name != dst_control_group_names.end(); ++it_name) {
    if (std::count(dst_control_group_names.begin(), dst_control_group_names.end(), *it_name) != 1) {
      return false;
    }
  }
  return true;
}

// Load marker control
bool PluginLoader::LoadPlugin(
  const std::string & control_group_name,
  std::vector<AbstractMarkerControl::Ptr> & dst_plugin) {
  std::vector<std::string> plugin_names;
  if (!ParsePluginNames_(control_group_name, "MarkerControl", plugin_names)) {
    std::cerr << "Plugin False" << std::endl;
    return false;
  }

  dst_plugin.clear();
  for (std::vector<std::string>::const_iterator it_plugin_name = plugin_names.begin();
    it_plugin_name != plugin_names.end(); ++it_plugin_name) {
    AbstractMarkerControl::Ptr plugin;
    if (!LoadPlugin_(control_group_name, *it_plugin_name, plugin)) {
      std::cerr << "LoadPlugin_ False" << std::endl;
      return false;
    }
    dst_plugin.push_back(plugin);
  }
  return true;
}

// Load joystick control
bool PluginLoader::LoadPlugin(
  const std::string & control_group_name,
  std::vector<AbstractJoystickControl::Ptr> & dst_plugin) {
  std::vector<std::string> plugin_names;
  if (!ParsePluginNames_(control_group_name, "JoystickControl", plugin_names)) {
    return false;
  }

  dst_plugin.clear();
  for (std::vector<std::string>::const_iterator it_plugin_name = plugin_names.begin();
    it_plugin_name != plugin_names.end(); ++it_plugin_name) {
    AbstractJoystickControl::Ptr plugin;
    if (!LoadPlugin_(control_group_name, *it_plugin_name, plugin)) {
      return false;
    }
    dst_plugin.push_back(plugin);
  }
  return true;
}

// Load one-time control
bool PluginLoader::LoadPlugin(
  const std::string & control_group_name,
  std::vector<AbstractOneTimeControl::Ptr> & dst_plugin) {
  std::vector<std::string> plugin_names;
  if (!ParsePluginNames_(control_group_name, "OneTimeControl", plugin_names)) {
    return false;
  }

  dst_plugin.clear();
  for (std::vector<std::string>::const_iterator it_plugin_name = plugin_names.begin();
    it_plugin_name != plugin_names.end(); ++it_plugin_name) {
    AbstractOneTimeControl::Ptr plugin;
    if (!LoadPlugin_(control_group_name, *it_plugin_name, plugin)) {
      return false;
    }
    dst_plugin.push_back(plugin);
  }
  return true;
}

// Load marker control
bool PluginLoader::LoadPlugin_(
  const std::string & control_group_name, const std::string & plugin_name,
  AbstractMarkerControl::Ptr & dst_plugin) {
  std::string plugin_type;
  std::vector<std::string> params;
  std::vector<std::string> marker_params;
  if (!ParsePlugin_(control_group_name, "MarkerControl", plugin_name, plugin_type, params)) {
    return false;
  }

  // Parse marker name
  std::string marker_name;
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .GetElementByAttribute("MarkerControl", "name", plugin_name)
    .ParseAttribute("Marker", "name", marker_name)) {
    return false;
  }

  // Parse marker type
  std::string marker_type;
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .GetElementByAttribute("MarkerControl", "name", plugin_name)
    .ParseAttribute("Marker", "type", marker_type)) {
    return false;
  }

  // Retrieve marker parameters
  // Parameters are optional, return empty if none
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .GetElementByAttribute("MarkerControl", "name", plugin_name)
    .GetElementByAttribute("Marker", "name", marker_name)
    .ParseChildElements("param", marker_params)) {
    marker_params.clear();
  }

  // Parse the list of menu names if a menu exists
  std::vector<std::string> menu_items;
  parser_->GetElementByAttribute("interactive_teleop.control_group", "name", control_group_name)
  .GetElementByAttribute("MarkerControl", "name", plugin_name)
  .ParseChildElements("Menu", "Item", menu_items);

  try {
    // Generate marker
    AbstractMarker::Ptr marker = marker_loader_.createSharedInstance(marker_type);
    // Ensure marker names are globally unique as per interactive_teleop specifications
    marker_name = plugin_name + "/" + marker_name;

    std::string marker_prefix;
    if (node_->has_parameter("namespace")) {
      marker_prefix = node_->get_parameter("namespace").get_value<std::string>();
    }

    if (marker_prefix == "/") {
      marker_prefix = std::string();
    }
    marker->Initialize(node_, marker_name, marker_params, server_, marker_prefix);

    dst_plugin = marker_control_loader_.createSharedInstance(plugin_type);
    dst_plugin->Initialize(node_, plugin_name, params, marker, menu_items, server_);
  } catch (const pluginlib::PluginlibException & ex) {
    std::cerr << ex.what() << std::endl;
    return false;
  }
  return true;
}

// Load joystick control
bool PluginLoader::LoadPlugin_(
  const std::string & control_group_name, const std::string & plugin_name,
  AbstractJoystickControl::Ptr & dst_plugin) {
  std::string plugin_type;
  std::vector<std::string> params;
  if (!ParsePlugin_(control_group_name, "JoystickControl", plugin_name, plugin_type, params)) {
    return false;
  }
  try {
    dst_plugin = joystick_control_loader_.createSharedInstance(plugin_type);
    dst_plugin->Initialize(node_, plugin_name, params, server_);
  } catch (const pluginlib::PluginlibException & ex) {
    std::cerr << ex.what() << std::endl;
    return false;
  }
  return true;
}

// Load one-time control
bool PluginLoader::LoadPlugin_(
  const std::string & control_group_name, const std::string & plugin_name,
  AbstractOneTimeControl::Ptr & dst_plugin) {
  std::string plugin_type;
  std::vector<std::string> params;
  if (!ParsePlugin_(control_group_name, "OneTimeControl", plugin_name, plugin_type, params)) {
    return false;
  }
  try {
    dst_plugin = one_time_control_loader_.createSharedInstance(plugin_type);
    dst_plugin->Initialize(node_, plugin_name, params, server_);
  } catch (const pluginlib::PluginlibException & ex) {
    std::cerr << ex.what() << std::endl;
    return false;
  }
  return true;
}

// Retrieve plugin names belonging to the control group
bool PluginLoader::ParsePluginNames_(
  const std::string & control_group_name, const std::string & tag_name,
  std::vector<std::string> & dst_plugin_names) {
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .ParseChildAttributes(tag_name, "name", dst_plugin_names)) {
    return false;
  }
  // Check if the plugin name is unique
  for (std::vector<std::string>::const_iterator it_name = dst_plugin_names.begin();
    it_name != dst_plugin_names.end();
    ++it_name) {
    if (std::count(dst_plugin_names.begin(), dst_plugin_names.end(), *it_name) != 1) {
      return false;
    }
  }
  return true;
}

// Retrieve plugin types and parameters belonging to the control group
bool PluginLoader::ParsePlugin_(
  const std::string & control_group_name, const std::string & tag_name,
  const std::string & plugin_name, std::string & dst_plugin_type,
  std::vector<std::string> & dst_params) {
  // Retrieve type (required)
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .GetElementByAttribute(tag_name, "name", plugin_name)
    .ParseAttribute("type", dst_plugin_type)) {
    return false;
  }

  // Retrieve parameters
  // Parameters are optional, return empty if none
  if (!parser_->GetElementByAttribute(
      "interactive_teleop.control_group", "name",
      control_group_name)
    .GetElementByAttribute(tag_name, "name", plugin_name)
    .ParseChildElements("param", dst_params)) {
    dst_params.clear();
  }
  return true;
}
}  // namespace tmc_interactive_teleop
