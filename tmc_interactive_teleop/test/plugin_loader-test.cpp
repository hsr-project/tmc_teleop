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
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>
#include <tmc_interactive_teleop/interactive_teleop.hpp>
#include "../src/plugin_loader.hpp"

namespace tmc_interactive_teleop {

class PluginLoaderTest : public ::testing::Test {
 protected:
  PluginLoaderTest() {
    node_ = rclcpp::Node::make_shared("plugin_loader_test");
  }
  virtual ~PluginLoaderTest() {}
  virtual void SetUp() {}
  rclcpp::Node::SharedPtr node_;
};

TEST_F(PluginLoaderTest, ConstructFail) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  EXPECT_ANY_THROW(
    PluginLoader loader(
      node_, "hoge.xml", boost::weak_ptr<InteractiveTeleop>(
        server)));
}

// Parse control group - normal case
TEST_F(PluginLoaderTest, ParseControlGroupNormal) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  std::vector<std::string> control_group_names;
  EXPECT_TRUE(loader.ParseControlGroup(control_group_names));
  EXPECT_EQ(5U, control_group_names.size());
  EXPECT_EQ("normal_group1", control_group_names.at(0));
  EXPECT_EQ("normal_group2", control_group_names.at(1));
  EXPECT_EQ("normal_group3", control_group_names.at(2));
  EXPECT_EQ("normal_group4", control_group_names.at(3));
  EXPECT_EQ("normal_group5", control_group_names.at(4));
}

// Parse control group - abnormal case
TEST_F(PluginLoaderTest, ParseControlGroupFail1) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_fail1.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // No control group tags
  std::vector<std::string> control_group_names;
  EXPECT_FALSE(loader.ParseControlGroup(control_group_names));
}

// Parse control group - abnormal case
TEST_F(PluginLoaderTest, ParseControlGroupFail2) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_fail2.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Control group name is not unique
  std::vector<std::string> control_group_names;
  EXPECT_FALSE(loader.ParseControlGroup(control_group_names));
}

// Load marker control - normal case
TEST_F(PluginLoaderTest, LoadPluginMarkerControlNormal) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  std::vector<AbstractMarkerControl::Ptr> plugin;
  EXPECT_TRUE(loader.LoadPlugin("normal_group1", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("marker_control_test1/marker_test1", plugin[0]->marker_name());
  EXPECT_EQ("hoge1_hoge2_marker_control_test1", plugin[0]->name());

  EXPECT_TRUE(loader.LoadPlugin("normal_group3", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("hogehoge1_hogehoge2_marker_control_test1/marker_test2", plugin[0]->marker_name());
  EXPECT_EQ("hogehogehoge1_marker_control_test1", plugin[0]->name());
  std::vector<std::string> menu_items = plugin[0]->menu_items();
  EXPECT_EQ("hoge1", menu_items.at(0));
  EXPECT_EQ("hoge2", menu_items.at(1));

  EXPECT_TRUE(loader.LoadPlugin("normal_group5", plugin));
  ASSERT_EQ(2U, plugin.size());
  EXPECT_EQ("marker_control_test1/marker_test1", plugin[0]->marker_name());
  EXPECT_EQ("hoge1_marker_control_test1", plugin[0]->name());
  EXPECT_EQ("marker_control_test2/marker_test2", plugin[1]->marker_name());
  EXPECT_EQ("hoge2_marker_control_test2", plugin[1]->name());
}

// Load marker control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginMarkerControlFail1) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  // Get test configuration file name
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Non-existent control group name
  std::vector<AbstractMarkerControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("hoge", plugin));

  // Specify a control group with no plugin
  EXPECT_FALSE(loader.LoadPlugin("normal_group4", plugin));
}

// Load marker control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginMarkerControlFail2) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_fail3.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Specify a non-existent plugin
  std::vector<AbstractMarkerControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("marker_control_fail_group1", plugin));

  // Specify a non-existent plugin
  EXPECT_FALSE(loader.LoadPlugin("marker_control_fail_group2", plugin));

  // No Marker tag
  EXPECT_FALSE(loader.LoadPlugin("marker_control_fail_group3", plugin));

  // Plugin name is not unique
  EXPECT_FALSE(loader.LoadPlugin("marker_control_fail_group4", plugin));
}

// Load joystick control - normal case
TEST_F(PluginLoaderTest, LoadPluginJoystickControlNormal) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  std::vector<AbstractJoystickControl::Ptr> plugin;
  EXPECT_TRUE(loader.LoadPlugin("normal_group1", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("hoge2_joystick_control_test1", plugin[0]->name());

  EXPECT_TRUE(loader.LoadPlugin("normal_group2", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("hogehoge2_joystick_control_test2", plugin[0]->name());

  EXPECT_TRUE(loader.LoadPlugin("normal_group5", plugin));
  ASSERT_EQ(2U, plugin.size());
  EXPECT_EQ("hogehoge2_joystick_control_test2", plugin[0]->name());
  EXPECT_EQ("hogehoge1_joystick_control_test1", plugin[1]->name());
}

// Load joystick control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginJoystickControlFail1) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Non-existent control group name
  std::vector<AbstractJoystickControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("hoge", plugin));
  // Specify a control group with no plugin
  EXPECT_FALSE(loader.LoadPlugin("normal_group3", plugin));
}

// Load joystick control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginJoystickControlFail2) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  // Get test configuration file name
  PluginLoader loader(node_, "test/config/interactive_teleop_config_fail3.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Specify a non-existent plugin
  std::vector<AbstractJoystickControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("joystick_control_fail_group1", plugin));

  // Plugin name is not unique
  EXPECT_FALSE(loader.LoadPlugin("joystick_control_fail_group2", plugin));
}

// Load one-time control - normal case
TEST_F(PluginLoaderTest, LoadPluginOneTimeControlNormal) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  // Get test configuration file name
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  std::vector<AbstractOneTimeControl::Ptr> plugin;
  EXPECT_TRUE(loader.LoadPlugin("normal_group1", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("hoge3_one_time_control_test1", plugin[0]->name());

  EXPECT_TRUE(loader.LoadPlugin("normal_group2", plugin));
  ASSERT_EQ(1U, plugin.size());
  EXPECT_EQ("hogehoge3_one_time_control_test2", plugin[0]->name());

  EXPECT_TRUE(loader.LoadPlugin("normal_group5", plugin));
  ASSERT_EQ(2U, plugin.size());
  EXPECT_EQ("hogehogehoge1_one_time_control_test1", plugin[0]->name());
  EXPECT_EQ("hogehogehoge2_one_time_control_test2", plugin[1]->name());
}

// Load one-time control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginOneTimeControlFail1) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_normal.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Non-existent control group name
  std::vector<AbstractOneTimeControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("hoge", plugin));
  // Specify a control group with no plugin
  EXPECT_FALSE(loader.LoadPlugin("normal_group3", plugin));
}

// Load one-time control - abnormal case
TEST_F(PluginLoaderTest, LoadPluginOneTimeControlFail2) {
  InteractiveTeleop::Ptr server(new InteractiveTeleop(node_));
  PluginLoader loader(node_, "test/config/interactive_teleop_config_fail3.xml",
    boost::weak_ptr<InteractiveTeleop>(server));

  // Specify a non-existent plugin
  std::vector<AbstractOneTimeControl::Ptr> plugin;
  EXPECT_FALSE(loader.LoadPlugin("one_time_control_fail_group1", plugin));

  // Plugin name is not unique
  EXPECT_FALSE(loader.LoadPlugin("one_time_control_fail_group1", plugin));
}
}  // namespace tmc_interactive_teleop

int main(int argc, char ** argv) {
  // Necessary to use ros::NodeHandle within InteractiveTeleop
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
