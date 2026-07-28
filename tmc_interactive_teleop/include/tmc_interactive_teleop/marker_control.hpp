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
#ifndef TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_HPP_
#define TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_HPP_

#include <memory>
#include <string>
#include <vector>
#include <boost/shared_ptr.hpp>
#include <boost/weak_ptr.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include "rclcpp/rclcpp.hpp"
#include "tmc_interactive_teleop/marker.hpp"

namespace tmc_interactive_teleop {

/// @class AbstractMarkerControl
/// @brief Abstract control class based on marker input
class AbstractMarkerControl {
 public:
  typedef std::shared_ptr<AbstractMarkerControl> Ptr;
  typedef visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr FeedbackConstPtr;

  AbstractMarkerControl()
  : is_menu_initialized_(false) {}
  virtual ~AbstractMarkerControl() {}

  /// Initialization
  /// @param [in] name  Name
  /// @param [in] params Generic parameter list
  /// @param [in] marker Marker
  /// @param [in] menu_items Menu name list
  /// @param [in] server Control server
  virtual void Initialize(
    rclcpp::Node::SharedPtr & node,
    const std::string & name, const std::vector<std::string> & params,
    const AbstractMarker::Ptr & marker, const std::vector<std::string> & menu_items,
    const boost::weak_ptr<InteractiveTeleop> & server) = 0;

  virtual std::string name() const {return name_;}

  virtual std::string control_group_name() const {return control_group_name_;}

  virtual void set_control_group_name(const std::string & control_group_name) {
    control_group_name_ = control_group_name;
  }

  virtual std::string marker_name() const {return marker_->marker().name;}

  virtual const AbstractMarker::Marker & marker() const {return marker_->marker();}

  virtual const std::vector<std::string> & menu_items() const {return menu_items_;}

  virtual interactive_markers::MenuHandler & menu_handler() {return menu_handler_;}

  /// Processing based on marker input
  /// @param [in] feedback Feedback
  virtual void Callback(const FeedbackConstPtr & feedback) = 0;

  /// Process executed only once during activation
  virtual void Activate() {}

  /// Process executed only once during deactivation
  virtual void Deactivate() {}

  // Get menu initialization flag
  virtual bool is_menu_initialized() {return is_menu_initialized_;}

  // Set menu initialization flag
  virtual void set_is_menu_initialized(bool is_menu_initialized) {
    is_menu_initialized_ = is_menu_initialized;
  }

  /// Notify the group of the marker where the event occurred and the type of event
  /// @param [in] marker_name Name of the marker where the event occurred
  /// @param [in] event_type Type of the occurred event
  virtual void NotifyMarkerEvent(const std::string & marker_name, uint8_t event_type) {}

 protected:
  /// Control name
  std::string name_;

  /// Marker
  tmc_interactive_teleop::AbstractMarker::Ptr marker_;

  /// Menu handler
  interactive_markers::MenuHandler menu_handler_;

  /// Menu name list
  std::vector<std::string> menu_items_;

  /// Whether the menu has been initialized
  bool is_menu_initialized_;

  /// Name of the associated control group
  std::string control_group_name_;

  /// Control server
  boost::weak_ptr<tmc_interactive_teleop::InteractiveTeleop> server_;
};

}  // namespace tmc_interactive_teleop

#endif  // TMC_INTERACTIVE_TELEOP_MARKER_CONTROL_HPP_
