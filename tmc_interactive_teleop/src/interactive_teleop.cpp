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

#include "tmc_interactive_teleop/interactive_teleop.hpp"
#include <set>
#include <string>
#include <vector>
#include <boost/foreach.hpp>
#include "tmc_interactive_teleop_msgs/msg/control_group_states.hpp"

namespace tmc_interactive_teleop {

InteractiveTeleop::InteractiveTeleop(rclcpp::Node::SharedPtr & private_node)
: marker_server_("marker_server", private_node),
  node_handle_(private_node) {
  joystick_sub_ = node_handle_->create_subscription<sensor_msgs::msg::Joy>(
    "default_joystick_topic", 1,
    std::bind(&InteractiveTeleop::JoystickCallback_, this, std::placeholders::_1));

  control_group_states_pub_ =
    node_handle_->create_publisher<tmc_interactive_teleop_msgs::msg::ControlGroupStates>(
    "control_group_states", rclcpp::SystemDefaultsQoS());
}

// Delete all control groups
void InteractiveTeleop::Clear() {
  marker_server_.clear();
  marker_controls_.Clear();
  joystick_controls_.Clear();
  one_time_controls_.Clear();

  boost::mutex::scoped_lock lock(control_group_names_lock_);
  active_control_group_names_.clear();
  all_control_group_names_.clear();
}

// Delete controls related to the control group
void InteractiveTeleop::Erase(const std::string & control_group_name) {
  std::vector<AbstractMarkerControl::Ptr> marker_controls;
  // Delete from marker server
  if (marker_controls_.ExtractChildren(control_group_name, marker_controls)) {
    BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
      marker_server_.erase(marker_control->marker_name());
      marker_server_.applyChanges();
    }
  }

  marker_controls_.Erase(control_group_name);
  joystick_controls_.Erase(control_group_name);
  one_time_controls_.Erase(control_group_name);

  boost::mutex::scoped_lock lock(control_group_names_lock_);
  active_control_group_names_.erase(control_group_name);
  all_control_group_names_.erase(control_group_name);
}

// Add controls related to the control group
bool InteractiveTeleop::Insert(
  const std::string & control_group_name,
  const AbstractMarkerControl::Ptr & control) {
  if (!control) {
    return false;
  }
  marker_controls_.Insert(control_group_name, control);

  boost::mutex::scoped_lock lock(control_group_names_lock_);
  all_control_group_names_.insert(control_group_name);
  return true;
}

// Add controls related to the control group
bool InteractiveTeleop::Insert(
  const std::string & control_group_name,
  const AbstractJoystickControl::Ptr & control) {
  if (!control) {
    return false;
  }
  joystick_controls_.Insert(control_group_name, control);

  boost::mutex::scoped_lock lock(control_group_names_lock_);
  all_control_group_names_.insert(control_group_name);
  return true;
}

// Add controls related to the control group
bool InteractiveTeleop::Insert(
  const std::string & control_group_name,
  const AbstractOneTimeControl::Ptr & control) {
  if (!control) {
    return false;
  }
  one_time_controls_.Insert(control_group_name, control);

  boost::mutex::scoped_lock lock(control_group_names_lock_);
  all_control_group_names_.insert(control_group_name);
  return true;
}

// Enable controls related to the control group
bool InteractiveTeleop::Activate(const std::string & control_group_name) {
  if (!Exists(control_group_name)) {
    return false;
  }
  std::vector<AbstractMarkerControl::Ptr> marker_controls;
  if (marker_controls_.ExtractChildren(control_group_name, marker_controls)) {
    BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
      marker_server_.insert(
        marker_control->marker(),
        std::bind(&AbstractMarkerControl::Callback, marker_control, std::placeholders::_1));

      marker_control->Activate();
      // Register if there is a menu
      if (marker_control->menu_items().size() != 0 && !marker_control->is_menu_initialized()) {
        BOOST_FOREACH(std::string menu_item, marker_control->menu_items()) {
          marker_control->menu_handler().insert(
            menu_item,
            std::bind(&AbstractMarkerControl::Callback, marker_control, std::placeholders::_1));
        }
        marker_control->set_is_menu_initialized(true);
      }
      marker_control->menu_handler().apply(marker_server_, marker_control->marker().name);

      marker_server_.applyChanges();
    }
  }

  std::vector<AbstractJoystickControl::Ptr> joystick_controls;
  if (joystick_controls_.ExtractChildren(control_group_name, joystick_controls)) {
    BOOST_FOREACH(AbstractJoystickControl::Ptr joystick_control, joystick_controls) {
      joystick_control->Activate();
    }
  }

  std::vector<AbstractOneTimeControl::Ptr> one_time_controls;
  if (one_time_controls_.ExtractChildren(control_group_name, one_time_controls)) {
    BOOST_FOREACH(AbstractOneTimeControl::Ptr one_time_control, one_time_controls) {
      one_time_control->Activate();
    }
  }

  {
    boost::mutex::scoped_lock lock(control_group_names_lock_);
    active_control_group_names_.insert(control_group_name);
  }
  PublishControlGroupStates_();
  return true;
}

// Disable controls related to the control group
bool InteractiveTeleop::Deactivate(const std::string & control_group_name) {
  if (!Exists(control_group_name)) {
    return false;
  }

  std::vector<AbstractMarkerControl::Ptr> marker_controls;
  if (marker_controls_.ExtractChildren(control_group_name, marker_controls)) {
    BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
      marker_server_.erase(marker_control->marker_name());
      marker_server_.applyChanges();
      marker_control->Deactivate();
    }
  }

  std::vector<AbstractJoystickControl::Ptr> joystick_controls;
  if (joystick_controls_.ExtractChildren(control_group_name, joystick_controls)) {
    BOOST_FOREACH(AbstractJoystickControl::Ptr joystick_control, joystick_controls) {
      joystick_control->Deactivate();
    }
  }

  std::vector<AbstractOneTimeControl::Ptr> one_time_controls;
  if (one_time_controls_.ExtractChildren(control_group_name, one_time_controls)) {
    BOOST_FOREACH(AbstractOneTimeControl::Ptr one_time_control, one_time_controls) {
      one_time_control->Deactivate();
    }
  }

  {
    boost::mutex::scoped_lock lock(control_group_names_lock_);
    active_control_group_names_.erase(control_group_name);
  }
  PublishControlGroupStates_();
  return true;
}

// Toggle enable/disable of controls related to the control group
bool InteractiveTeleop::Toggle(const std::string & control_group_name) {
  if (!Exists(control_group_name)) {
    return false;
  }

  if (IsActive(control_group_name)) {
    Deactivate(control_group_name);
  } else {
    Activate(control_group_name);
  }
  return true;
}

// Update marker position
bool InteractiveTeleop::UpdateMarkerPose(
  const std::string & control_group_name, const std::string & marker_control_name,
  const geometry_msgs::msg::PoseStamped & marker_pose_stamped) {
  if (!Exists(control_group_name)) {
    return false;
  }

  bool is_updated = false;
  std::vector<AbstractMarkerControl::Ptr> marker_controls;
  if (marker_controls_.ExtractChildren(control_group_name, marker_controls)) {
    BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
      if (marker_control->name() == marker_control_name) {
        is_updated =
          marker_server_.setPose(
          marker_control->marker_name(), marker_pose_stamped.pose, marker_pose_stamped.header);
      }
    }
  }
  if (is_updated) {
    marker_server_.applyChanges();
  }

  return is_updated;
}

// Update marker
bool InteractiveTeleop::UpdateMarker(
  const std::string & control_group_name, const std::string & marker_control_name,
  const AbstractMarker::Marker & marker) {
  if (!Exists(control_group_name)) {
    return false;
  }

  bool is_updated = false;
  std::vector<AbstractMarkerControl::Ptr> marker_controls;
  if (marker_controls_.ExtractChildren(control_group_name, marker_controls)) {
    BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
      if (marker_control->name() == marker_control_name) {
        marker_server_.erase(marker_control->marker_name());
        marker_server_.insert(
          marker,
          boost::bind(&AbstractMarkerControl::Callback, marker_control, boost::placeholders::_1));
        marker_server_.applyChanges();
        is_updated = true;
      }
    }
  }

  return is_updated;
}

// Notify the marker where the event occurred and the type of event
void InteractiveTeleop::NotifyMarkerEvent(const std::string & marker_name, uint8_t event_type) {
  for (std::set<std::string>::const_iterator it_group_name = active_control_group_names_.begin();
    it_group_name != active_control_group_names_.end(); ++it_group_name) {
    std::vector<AbstractMarkerControl::Ptr> marker_controls;
    if (marker_controls_.ExtractChildren(*it_group_name, marker_controls)) {
      BOOST_FOREACH(AbstractMarkerControl::Ptr marker_control, marker_controls) {
        marker_control->NotifyMarkerEvent(marker_name, event_type);
      }
    }
  }
}

// Return enable/disable status of the control group
bool InteractiveTeleop::IsActive(const std::string & control_group_name) {
  boost::mutex::scoped_lock lock(control_group_names_lock_);
  std::set<std::string>::const_iterator it_find = active_control_group_names_.find(
    control_group_name);
  if (it_find == active_control_group_names_.end()) {
    return false;
  }
  return true;
}

// Check if the control group exists
bool InteractiveTeleop::Exists(const std::string & control_group_name) {
  boost::mutex::scoped_lock lock(control_group_names_lock_);
  std::set<std::string>::const_iterator it_find = all_control_group_names_.find(control_group_name);
  if (it_find == all_control_group_names_.end()) {
    return false;
  }
  return true;
}

// Process based on joystick input
void InteractiveTeleop::JoystickCallback_(const sensor_msgs::msg::Joy::SharedPtr feedback) {
  std::vector<AbstractJoystickControl::Ptr> active_controls;
  joystick_controls_.ExtractChildren(active_control_group_names_, active_controls);
  BOOST_FOREACH(AbstractJoystickControl::Ptr joystick_control, active_controls) {
    joystick_control->Callback(feedback);
  }
}

// Send the state of the control group
void InteractiveTeleop::PublishControlGroupStates_() {
  tmc_interactive_teleop_msgs::msg::ControlGroupStates states;
  std::vector<std::string> control_group_names = all_control_group_names();
  for (std::vector<std::string>::const_iterator it_name = control_group_names.begin();
    it_name != control_group_names.end(); ++it_name) {
    tmc_interactive_teleop_msgs::msg::ControlGroupState state;
    state.name = *it_name;
    if (IsActive(*it_name)) {
      state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE;
    } else {
      state.state = tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE;
    }
    states.states.push_back(state);
  }
  control_group_states_pub_->publish(states);
}

}  // namespace tmc_interactive_teleop
