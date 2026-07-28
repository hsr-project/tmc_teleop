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
#ifndef TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_HPP_
#define TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_HPP_

#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include <boost/thread.hpp>
#include <boost/utility.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>

#include "tmc_interactive_teleop_msgs/msg/control_group_states.hpp"

#include "tmc_interactive_teleop/joystick_control.hpp"
#include "tmc_interactive_teleop/marker_control.hpp"
#include "tmc_interactive_teleop/one_time_control.hpp"

namespace tmc_interactive_teleop {

/// @class InteractiveTeleop
/// @brief Interactive control class
class InteractiveTeleop : private boost::noncopyable {
 public:
  typedef boost::shared_ptr<InteractiveTeleop> Ptr;
  explicit InteractiveTeleop(rclcpp::Node::SharedPtr & private_node);

  std::vector<std::string> all_control_group_names() const {
    return std::vector<std::string>(
      all_control_group_names_.begin(),
      all_control_group_names_.end());
  }

  std::vector<std::string> active_control_group_names() const {
    return std::vector<std::string>(
      active_control_group_names_.begin(), active_control_group_names_.end());
  }

  /// Clear all controls
  void Clear();

  /// Clear controls related to the control group
  /// @param [in] control_group_name Control group name
  void Erase(const std::string & control_group_name);

  /// Add controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] control Control
  /// @return true: Success false: Failure
  bool Insert(const std::string & control_group_name, const AbstractMarkerControl::Ptr & control);

  /// Add controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] control Control
  /// @return true: Success false: Failure
  bool Insert(const std::string & control_group_name, const AbstractJoystickControl::Ptr & control);

  /// Add controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @param [in] control Control
  /// @return true: Success false: Failure
  bool Insert(const std::string & control_group_name, const AbstractOneTimeControl::Ptr & control);

  /// Enable controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @return true: Exists false: Does not exist
  bool Activate(const std::string & control_group_name);

  /// Disable controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @return true: Exists false: Does not exist
  bool Deactivate(const std::string & control_group_name);

  /// Toggle enable/disable state of controls related to the control group
  /// @param [in] control_group_name Control group name
  /// @return true: Exists false: Does not exist
  bool Toggle(const std::string & control_group_name);

  /// Update marker position and orientation
  /// @param [in] control_group_name Control group name
  /// @param [in] marker_control_name Marker control name
  /// @param [in] marker_pose_stamped Marker position and orientation
  /// @return true: Exists false: Does not exist
  bool UpdateMarkerPose(
    const std::string & control_group_name, const std::string & marker_control_name,
    const geometry_msgs::msg::PoseStamped & marker_pose_stamped);


  /// Update marker
  /// @param [in] control_group_name Control group name
  /// @param [in] marker_control_name Marker control name
  /// @param [in] marker Marker to update
  /// @return true: Exists false: Does not exist
  bool UpdateMarker(
    const std::string & control_group_name, const std::string & marker_control_name,
    const AbstractMarker::Marker & marker);

  /// Return enable/disable state of the control group
  /// @param [in] control_group_name Control group name
  /// @return true: Enabled false: Disabled
  bool IsActive(const std::string & control_group_name);

  /// Check if the control group exists
  /// @param [in] control_group_name Control group name
  /// @return true: Exists false: Does not exist
  bool Exists(const std::string & control_group_name);

  /// Notify the marker and event type where the event occurred
  /// @param [in] marker_name Marker name where the event occurred
  /// @param [in] event_type Event type
  void NotifyMarkerEvent(const std::string & marker_name, uint8_t event_type);

 private:
  /// @class ControlGroupChildBuffer
  /// @brief Helper class for handling child members related to the control group
  template<class ChildType>
  class ControlGroupChildBuffer {
   public:
    typedef std::multimap<std::string, typename ChildType::Ptr> Children;

    /// Clear all child members
    void Clear() {
      boost::mutex::scoped_lock lock(lock_);
      children_.clear();
    }

    /// Clear child members related to the control group
    /// @param [in] control_group_name Control group name
    void Erase(const std::string & control_group_name) {
      boost::mutex::scoped_lock lock(lock_);
      children_.erase(control_group_name);
    }

    /// Add child members related to the control group
    /// @param [in] control_group_name Control group name
    /// @param [in] child Child member
    void Insert(const std::string & control_group_name, const typename ChildType::Ptr child) {
      boost::mutex::scoped_lock lock(lock_);
      child->set_control_group_name(control_group_name);
      children_.insert(std::make_pair(control_group_name, child));
    }

    /// Check if child members related to the control group exist
    /// @param [in] control_group_name Control group name
    /// @return true: Exists false: Does not exist
    bool ExistsChild(const std::string & control_group_name) {
      boost::mutex::scoped_lock lock(lock_);
      typename std::map<std::string, typename ChildType::Ptr>::const_iterator it_control =
        children_.find(control_group_name);
      if (it_control != children_.end()) {
        return true;
      }
      return false;
    }

    /// Retrieve multiple child members related to the control group
    /// @param [in] control_group_name Control group name
    /// @param [out] dst_child Child member
    /// @return true: Exists false: Does not exist
    bool ExtractChildren(
      const std::string & control_group_name,
      std::vector<typename ChildType::Ptr> & dst_children) {
      if (!ExistsChild(control_group_name)) {
        return false;
      }
      boost::mutex::scoped_lock lock(lock_);
      std::pair<typename Children::const_iterator, typename Children::const_iterator> find_range =
        children_.equal_range(control_group_name);
      dst_children.clear();
      for (typename Children::const_iterator it_child = find_range.first;
        it_child != find_range.second; ++it_child) {
        dst_children.push_back(it_child->second);
      }
      return true;
    }

    /// Retrieve multiple child members related to the control groups
    /// @param [in] control_group_names Control group names
    /// @param [out] dst_children Child members
    /// @return true: Exists false: Does not exist
    bool ExtractChildren(
      const std::set<std::string> & control_group_names,
      std::vector<typename ChildType::Ptr> & dst_children) {
      dst_children.clear();
      for (std::set<std::string>::const_iterator it_group_name = control_group_names.begin();
        it_group_name != control_group_names.end(); ++it_group_name) {
        std::vector<typename ChildType::Ptr> local_children;
        if (ExtractChildren(*it_group_name, local_children)) {
          dst_children.insert(dst_children.end(), local_children.begin(), local_children.end());
        }
      }
      return !dst_children.empty();
    }

    /// Retrieve multiple child members related to the control groups
    /// @param [in] control_group_names Control group names
    /// @param [out] dst_children Child members
    /// @return true: Exists false: Does not exist
    bool ExtractChildren(
      const std::vector<std::string> & control_group_names,
      std::vector<typename ChildType::Ptr> dst_children) {
      std::set<std::string> group_names(control_group_names.begin(), control_group_names.end());
      return ExtractChildren(control_group_names, dst_children);
    }

   private:
    /// Pair of control group and control
    Children children_;
    /// Exclusive control lock
    boost::mutex lock_;
  };

  /// Processing based on joystick input
  /// @param [in] feedback Feedback
  void JoystickCallback_(const sensor_msgs::msg::Joy::SharedPtr feedback);

  /// Send control group state
  void PublishControlGroupStates_();

  /// Subscribe to joystick input
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joystick_sub_;

  /// Control group state transmission joystick_sub_
  rclcpp::Publisher<tmc_interactive_teleop_msgs::msg::ControlGroupStates>::SharedPtr
    control_group_states_pub_;

  /// Control group for joystick
  ControlGroupChildBuffer<AbstractJoystickControl> joystick_controls_;

  /// One-time control group
  ControlGroupChildBuffer<AbstractOneTimeControl> one_time_controls_;

  /// Control group for marker input
  ControlGroupChildBuffer<AbstractMarkerControl> marker_controls_;

  /// Marker server
  interactive_markers::InteractiveMarkerServer marker_server_;

  /// Names of enabled control groups
  std::set<std::string> active_control_group_names_;

  /// Names of all control groups
  std::set<std::string> all_control_group_names_;

  /// Exclusive control lock related to control group names
  boost::mutex control_group_names_lock_;

  /// Node handle
  rclcpp::Node::SharedPtr node_handle_;
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_INTERACTIVE_TELEOP_HPP_
