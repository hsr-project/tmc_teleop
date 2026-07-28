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
#include <string>
#include <vector>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tmc_interactive_teleop_msgs/srv/list_control_group.hpp>
#include <tmc_interactive_teleop_msgs/srv/reset.hpp>
#include <tmc_interactive_teleop_msgs/srv/switch_control_group.hpp>
#include "../src/plugin_loader.hpp"

namespace {
const double kTimeout = 5.0;
}  // unnamed namespace

namespace tmc_interactive_teleop {
/// Class to test if a topic is published
template<class MessageType>
class TestSubscriber {
 public:
  TestSubscriber()
  : is_sub_(false) {}
  void Init(const rclcpp::Node::SharedPtr & node, const std::string & topic) {
    node_ = node;
    subscriber_ = node->create_subscription<MessageType>(
      topic, 1, std::bind(&TestSubscriber<MessageType>::Callback, this, std::placeholders::_1));
  }
  bool WaitForMessage(const double timeout_arg, MessageType & dst_value) {
    is_sub_ = false;
    const auto timeout = node_->get_clock()->now() + rclcpp::Duration::from_seconds(timeout_arg);
    rclcpp::WallRate rate(10.0);
    while (rclcpp::ok()) {
      if (node_->get_clock()->now() > timeout) {
        return false;
      }
      if (is_sub_) {
        dst_value = value_;
        return true;
      }
      rclcpp::spin_some(node_->get_node_base_interface());
      rate.sleep();
    }
    return false;
  }

  bool WaitUntilConnectionEstablished(const double timeout_arg) {
    rclcpp::WallRate loop_rate(10.0);
    const auto timeout = node_->get_clock()->now() + rclcpp::Duration::from_seconds(timeout_arg);
    while (subscriber_->get_publisher_count() == 0 && (node_->now() > timeout)) {
      rclcpp::spin_some(node_->get_node_base_interface());
      loop_rate.sleep();
    }
    if (subscriber_->get_publisher_count() == 0) {
      return false;
    }
    return true;
  }

 private:
  void Callback(const MessageType & msg) {
    value_ = msg;
    is_sub_ = true;
  }

  typename rclcpp::Subscription<MessageType>::SharedPtr subscriber_;
  rclcpp::Node::SharedPtr node_;
  MessageType value_;
  bool is_sub_;
};

class InteractiveTeleopTest : public ::testing::Test {
 protected:
  InteractiveTeleopTest() {
    node_ = rclcpp::Node::make_shared("interactive_teleop_test");
    joystick_pub_ = node_->create_publisher<sensor_msgs::msg::Joy>(
      "default_joystick_topic",
      rclcpp::SystemDefaultsQoS());

    marker_feedback_pub_ =
      node_->create_publisher<visualization_msgs::msg::InteractiveMarkerFeedback>(
      "/marker_server/feedback", rclcpp::SystemDefaultsQoS());

    test_result_sub_.Init(node_, "test_result");
    control_group_states_sub_.Init(node_, "control_group_states");
  }

  virtual ~InteractiveTeleopTest() {
    loader_.reset();
    teleop_.reset();
  }

  virtual void SetUp() {
    teleop_.reset(new InteractiveTeleop(node_));
    loader_.reset(
      new PluginLoader(
        node_, "test/config/interactive_teleop_config_normal.xml",
        boost::weak_ptr<InteractiveTeleop>(teleop_)));
    std::vector<AbstractMarkerControl::Ptr> marker_control1;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group1", marker_control1));
    std::vector<AbstractMarkerControl::Ptr> marker_control2;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group2", marker_control2));
    std::vector<AbstractMarkerControl::Ptr> marker_control3;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group3", marker_control3));
    std::vector<AbstractJoystickControl::Ptr> joystick_control1;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group1", joystick_control1));
    std::vector<AbstractJoystickControl::Ptr> joystick_control2;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group2", joystick_control2));
    std::vector<AbstractOneTimeControl::Ptr> one_time_control1;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group1", one_time_control1));
    std::vector<AbstractOneTimeControl::Ptr> one_time_control2;
    ASSERT_TRUE(loader_->LoadPlugin("normal_group2", one_time_control2));
    EXPECT_TRUE(teleop_->Insert("normal_group1", marker_control1[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group1", joystick_control1[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group1", one_time_control1[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group2", marker_control2[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group2", joystick_control2[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group2", one_time_control2[0]));
    EXPECT_TRUE(teleop_->Insert("normal_group3", marker_control3[0]));
    ASSERT_TRUE(WaitUntilConnectionEstablished(kTimeout));
    ASSERT_TRUE(test_result_sub_.WaitUntilConnectionEstablished(kTimeout));
    ASSERT_TRUE(control_group_states_sub_.WaitUntilConnectionEstablished(kTimeout));
    marker_control1.clear();
    marker_control2.clear();
    marker_control3.clear();
    joystick_control1.clear();
    joystick_control2.clear();
    one_time_control1.clear();
    one_time_control2.clear();
  }

  bool WaitUntilConnectionEstablished(double max_duration) {
    rclcpp::WallRate loop_rate(10.0);
    const auto timeout = node_->get_clock()->now() + rclcpp::Duration::from_seconds(max_duration);
    while (((joystick_pub_->get_subscription_count() == 0) ||
      (marker_feedback_pub_->get_subscription_count() == 0)) && (node_->now() > timeout)) {
      loop_rate.sleep();
    }
    return node_->now() < timeout;
  }

  TestSubscriber<std_msgs::msg::String> test_result_sub_;
  TestSubscriber<tmc_interactive_teleop_msgs::msg::ControlGroupStates> control_group_states_sub_;
  /// Joystick input subscription
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joystick_sub_;

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joystick_pub_;
  rclcpp::Publisher<visualization_msgs::msg::InteractiveMarkerFeedback>::SharedPtr
    marker_feedback_pub_;
  InteractiveTeleop::Ptr teleop_;

  rclcpp::Node::SharedPtr node_;
  PluginLoader::Ptr loader_;
  std::string normal_config_;
};

// Adding controls - Normal case
TEST_F(InteractiveTeleopTest, InsertNormal) {
  teleop_.reset(new InteractiveTeleop(node_));
  loader_.reset(
    new PluginLoader(
      node_, "test/config/interactive_teleop_config_normal.xml",
      boost::weak_ptr<InteractiveTeleop>(teleop_)));
  std::vector<AbstractMarkerControl::Ptr> marker_control1;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group1", marker_control1));
  std::vector<AbstractMarkerControl::Ptr> marker_control2;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group2", marker_control2));
  std::vector<AbstractMarkerControl::Ptr> marker_control3;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group3", marker_control3));
  std::vector<AbstractJoystickControl::Ptr> joystick_control1;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group1", joystick_control1));
  std::vector<AbstractJoystickControl::Ptr> joystick_control2;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group2", joystick_control2));
  std::vector<AbstractOneTimeControl::Ptr> one_time_control1;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group1", one_time_control1));
  std::vector<AbstractOneTimeControl::Ptr> one_time_control2;
  ASSERT_TRUE(loader_->LoadPlugin("normal_group2", one_time_control2));

  std::vector<std::string> all_control_group_names;
  std::vector<std::string> active_control_group_names;
  // Adding normal_group1
  EXPECT_TRUE(teleop_->Insert("normal_group1", marker_control1[0]));
  EXPECT_TRUE(teleop_->Insert("normal_group1", joystick_control1[0]));
  EXPECT_TRUE(teleop_->Insert("normal_group1", one_time_control1[0]));
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  ASSERT_EQ(1U, all_control_group_names.size());
  ASSERT_EQ(0U, active_control_group_names.size());
  EXPECT_EQ("normal_group1", all_control_group_names.at(0));
  // Adding normal_group2
  EXPECT_TRUE(teleop_->Insert("normal_group2", marker_control2[0]));
  EXPECT_TRUE(teleop_->Insert("normal_group2", joystick_control2[0]));
  EXPECT_TRUE(teleop_->Insert("normal_group2", one_time_control2[0]));
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(2U, all_control_group_names.size());
  EXPECT_EQ(0U, active_control_group_names.size());

  // Adding normal_group3
  EXPECT_TRUE(teleop_->Insert("normal_group3", marker_control3[0]));
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(3U, all_control_group_names.size());
  EXPECT_EQ(0U, active_control_group_names.size());
}
// Adding controls - Abnormal case
TEST_F(InteractiveTeleopTest, InsertFail) {
  AbstractMarkerControl::Ptr marker_control1;
  AbstractJoystickControl::Ptr joystick_control1;
  AbstractOneTimeControl::Ptr one_time_control1;

  // Null pointer
  EXPECT_FALSE(teleop_->Insert("normal_group1", marker_control1));
  EXPECT_FALSE(teleop_->Insert("normal_group1", joystick_control1));
  EXPECT_FALSE(teleop_->Insert("normal_group1", one_time_control1));
}
// Erasing controls - Normal case
TEST_F(InteractiveTeleopTest, EraseClearNormal) {
  std::vector<std::string> all_control_group_names;
  std::vector<std::string> active_control_group_names;
  teleop_->Erase("normal_group3");
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(2U, all_control_group_names.size());
  EXPECT_EQ(0U, active_control_group_names.size());

  // Do nothing if the control group does not exist
  teleop_->Erase("non_exist_group");
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(2U, all_control_group_names.size());
  EXPECT_EQ(0U, active_control_group_names.size());

  teleop_->Clear();
  all_control_group_names = teleop_->all_control_group_names();
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(0U, all_control_group_names.size());
  EXPECT_EQ(0U, active_control_group_names.size());
}
// Checking control existence - Normal case
TEST_F(InteractiveTeleopTest, ExistsNormal) {
  EXPECT_TRUE(teleop_->Exists("normal_group2"));
  teleop_->Erase("normal_group2");
  EXPECT_FALSE(teleop_->Exists("normal_group2"));
  EXPECT_FALSE(teleop_->Exists("non_exist_group2"));
}

// Testing only control state changes - Normal case
TEST_F(InteractiveTeleopTest, ActivateDeactivateToggleNormal) {
  std::vector<std::string> active_control_group_names;
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(0U, active_control_group_names.size());

  EXPECT_FALSE(teleop_->IsActive("normal_group3"));
  EXPECT_TRUE(teleop_->Activate("normal_group3"));
  active_control_group_names = teleop_->active_control_group_names();
  ASSERT_EQ(1U, active_control_group_names.size());
  EXPECT_EQ("normal_group3", active_control_group_names.at(0));
  EXPECT_TRUE(teleop_->IsActive("normal_group3"));

  EXPECT_TRUE(teleop_->Deactivate("normal_group3"));
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(0U, active_control_group_names.size());
  EXPECT_FALSE(teleop_->IsActive("normal_group3"));

  EXPECT_FALSE(teleop_->IsActive("normal_group1"));
  EXPECT_FALSE(teleop_->IsActive("normal_group2"));
  EXPECT_TRUE(teleop_->Activate("normal_group1"));
  EXPECT_TRUE(teleop_->Activate("normal_group2"));
  active_control_group_names = teleop_->active_control_group_names();
  EXPECT_EQ(2U, active_control_group_names.size());
  EXPECT_TRUE(teleop_->IsActive("normal_group1"));
  EXPECT_TRUE(teleop_->IsActive("normal_group2"));

  // State inversion
  EXPECT_TRUE(teleop_->Toggle("normal_group1"));
  active_control_group_names = teleop_->active_control_group_names();
  ASSERT_EQ(1U, active_control_group_names.size());
  EXPECT_EQ("normal_group2", active_control_group_names.at(0));
  EXPECT_FALSE(teleop_->IsActive("normal_group1"));
  EXPECT_TRUE(teleop_->IsActive("normal_group2"));
}

// Testing only control state changes - Abnormal case
TEST_F(InteractiveTeleopTest, ActivateDeactivateToggleFail) {
  // Nonexistent group name
  EXPECT_FALSE(teleop_->IsActive("non_exist_group3"));
  EXPECT_FALSE(teleop_->Activate("non_exist_group3"));
  EXPECT_FALSE(teleop_->Deactivate("non_exist_group3"));
  EXPECT_FALSE(teleop_->Toggle("non_exist_group3"));
}

// Marker control operation test - Normal case
TEST_F(InteractiveTeleopTest, MarkerControlNormal) {
  visualization_msgs::msg::InteractiveMarkerFeedback feedback;
  std_msgs::msg::String test_result;
  EXPECT_TRUE(teleop_->Activate("normal_group1"));
  // Receive and remove responses for groups with OneTimeControl
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));

  // Sending marker feedback
  feedback.marker_name = "marker_control_test1/marker_test1";
  marker_feedback_pub_->publish(feedback);
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ(
    "name:hoge1_hoge2_marker_control_test1:marker_name:marker_control_test1/marker_test1",
    test_result.data);

  EXPECT_TRUE(teleop_->Deactivate("normal_group1"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));

  // Testing with another control
  EXPECT_TRUE(teleop_->Activate("normal_group3"));

  feedback.marker_name = "hogehoge1_hogehoge2_marker_control_test1/marker_test2";
  marker_feedback_pub_->publish(feedback);
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ(
    "name:hogehogehoge1_marker_control_test1:marker_name:hogehoge1_hogehoge2_marker_control_test1/marker_test2",
    test_result.data);

  EXPECT_TRUE(teleop_->Deactivate("normal_group3"));
}

// Joystick control operation test - Normal case
TEST_F(InteractiveTeleopTest, JoystickControlNormal) {
  sensor_msgs::msg::Joy joy;
  joy.axes.push_back(1.0);
  std_msgs::msg::String test_result;
  EXPECT_TRUE(teleop_->Activate("normal_group2"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));

  // Sending joystick input
  joystick_pub_->publish(joy);
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("name:hogehoge2_joystick_control_test2", test_result.data);

  EXPECT_TRUE(teleop_->Deactivate("normal_group2"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));

  // Testing with another control
  EXPECT_TRUE(teleop_->Activate("normal_group1"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));

  joystick_pub_->publish(joy);
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("name:hoge2_joystick_control_test1", test_result.data);

  EXPECT_TRUE(teleop_->Deactivate("normal_group1"));
}

// One-time control operation test - Normal case
TEST_F(InteractiveTeleopTest, OneTimeControlNormal) {
  std_msgs::msg::String test_result;
  // Returns processing result once with Activate
  EXPECT_TRUE(teleop_->Activate("normal_group1"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("Activate:name:hoge3_one_time_control_test1", test_result.data);

  // Returns processing result once with Deactivate WaitForMessage
  EXPECT_TRUE(teleop_->Deactivate("normal_group1"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("Deactivate:name:hoge3_one_time_control_test1", test_result.data);

  // Testing with another control
  EXPECT_TRUE(teleop_->Activate("normal_group2"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("Activate:name:hogehoge3_one_time_control_test2", test_result.data);
  EXPECT_TRUE(teleop_->Deactivate("normal_group2"));
  EXPECT_TRUE(test_result_sub_.WaitForMessage(kTimeout, test_result));
  EXPECT_EQ("Deactivate:name:hogehoge3_one_time_control_test2", test_result.data);
}

// Control group state transmission test - Normal case
TEST_F(InteractiveTeleopTest, PublishControlGroupStates) {
  tmc_interactive_teleop_msgs::msg::ControlGroupStates states;
  EXPECT_TRUE(teleop_->Activate("normal_group1"));
  EXPECT_TRUE(control_group_states_sub_.WaitForMessage(kTimeout, states));
  ASSERT_EQ(3U, states.states.size());
  EXPECT_EQ("normal_group1", states.states.at(0).name);
  EXPECT_EQ("normal_group2", states.states.at(1).name);
  EXPECT_EQ("normal_group3", states.states.at(2).name);
  EXPECT_EQ(tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, states.states.at(0).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    states.states.at(1).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    states.states.at(2).state);

  EXPECT_TRUE(teleop_->Toggle("normal_group2"));
  EXPECT_TRUE(control_group_states_sub_.WaitForMessage(kTimeout, states));
  ASSERT_EQ(3U, states.states.size());
  EXPECT_EQ("normal_group1", states.states.at(0).name);
  EXPECT_EQ("normal_group2", states.states.at(1).name);
  EXPECT_EQ("normal_group3", states.states.at(2).name);
  EXPECT_EQ(tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, states.states.at(0).state);
  EXPECT_EQ(tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, states.states.at(1).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    states.states.at(2).state);

  EXPECT_TRUE(teleop_->Deactivate("normal_group1"));
  EXPECT_TRUE(control_group_states_sub_.WaitForMessage(kTimeout, states));
  ASSERT_EQ(3U, states.states.size());
  EXPECT_EQ("normal_group1", states.states.at(0).name);
  EXPECT_EQ("normal_group2", states.states.at(1).name);
  EXPECT_EQ("normal_group3", states.states.at(2).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    states.states.at(0).state);
  EXPECT_EQ(tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, states.states.at(1).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    states.states.at(2).state);
}
}  // namespace tmc_interactive_teleop

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
