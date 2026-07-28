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

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <tmc_interactive_teleop_msgs/srv/list_control_group.hpp>
#include <tmc_interactive_teleop_msgs/srv/reset.hpp>
#include <tmc_interactive_teleop_msgs/srv/switch_control_group.hpp>

namespace tmc_interactive_teleop {

class InteractiveTeleopNodeTest : public ::testing::Test {
 protected:
  InteractiveTeleopNodeTest() {
    node_ = rclcpp::Node::make_shared("interactive_teleop_node_test");
  }
  virtual ~InteractiveTeleopNodeTest() {}
  virtual void SetUp() {}
  rclcpp::Node::SharedPtr node_;
};

// Test normal case for control group state toggle service
TEST_F(InteractiveTeleopNodeTest, SwitchControlGroupNormal) {
  auto switch_req =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request>();
  auto list_req = std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request>();

  auto switch_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response>();
  auto list_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response>();

  auto switch_client = node_->create_client<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
    "switch_control_group");
  auto list_client = node_->create_client<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
    "list_control_group");
  switch_client->wait_for_service();
  list_client->wait_for_service();

  // Set state to Active
  switch_req->control_group_name = "normal_group3";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::ACTIVATE;
  auto switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE,
    switch_res_data->state.state);

  // Check state
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group3");

  auto list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(1U, list_res_data->states.states.size());

  EXPECT_EQ("normal_group3", list_res_data->states.states.at(0).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, list_res_data->states.states.at(
      0).state);

  // Set state to Deactive
  switch_req->control_group_name = "normal_group3";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::DEACTIVATE;

  switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data->result);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    switch_res_data->state.state);

  // Check state
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group3");
  list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(1U, list_res_data->states.states.size());
  EXPECT_EQ("normal_group3", list_res_data->states.states.at(0).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      0).state);

  // Toggle state
  switch_req->control_group_name = "normal_group1";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::TOGGLE;

  switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data->result);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE,
    switch_res_data->state.state);

  // Check state
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group1");
  list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(1U, list_res_data->states.states.size());
  EXPECT_EQ("normal_group1", list_res_data->states.states.at(0).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE,
    list_res_data->states.states.at(0).state);

  // Set state to Deactive
  switch_req->control_group_name = "normal_group1";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::DEACTIVATE;

  switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data->result);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE,
    switch_res_data->state.state);

  // Check state
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group1");
  list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(1U, list_res_data->states.states.size());
  EXPECT_EQ("normal_group1", list_res_data->states.states.at(0).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      0).state);
}
// Test abnormal case for control group state toggle service
TEST_F(InteractiveTeleopNodeTest, SwitchControlGroupFail) {
  auto switch_req =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request>();
  auto list_req = std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request>();

  auto switch_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response>();
  auto list_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response>();

  auto switch_client = node_->create_client<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
    "switch_control_group");
  auto list_client = node_->create_client<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
    "list_control_group");

  switch_client->wait_for_service();
  list_client->wait_for_service();

  // Perform query on a non-existent group
  switch_req->control_group_name = "non_exist_goup3";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::ACTIVATE;

  auto switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_FALSE(switch_res_data->result);
}

// Test normal case for control group state check service
TEST_F(InteractiveTeleopNodeTest, ListControlGroupNormal) {
  auto switch_req =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request>();
  auto list_req = std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request>();

  auto switch_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response>();
  auto list_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response>();

  auto switch_client = node_->create_client<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
    "switch_control_group");
  auto list_client = node_->create_client<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
    "list_control_group");

  switch_client->wait_for_service();
  list_client->wait_for_service();

  // Query all groups
  list_req->control_group_names.clear();
  auto list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  EXPECT_EQ(5U, list_res_data->states.states.size());

  // Set only one group to Active
  switch_req->control_group_name = "normal_group1";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::ACTIVATE;

  auto switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data->result);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE,
    switch_res_data->state.state);

  // Query multiple groups
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group2");
  list_req->control_group_names.push_back("normal_group1");
  list_req->control_group_names.push_back("normal_group3");
  list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(3U, list_res_data->states.states.size());

  // Should be in the same order as the request
  EXPECT_EQ("normal_group2", list_res_data->states.states.at(0).name);
  EXPECT_EQ("normal_group1", list_res_data->states.states.at(1).name);
  EXPECT_EQ("normal_group3", list_res_data->states.states.at(2).name);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      0).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE, list_res_data->states.states.at(
      1).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      2).state);
}
// Test abnormal case for control group state check service
TEST_F(InteractiveTeleopNodeTest, ListControlGroupFail) {
  auto switch_req =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request>();
  auto list_req = std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request>();

  auto switch_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response>();
  auto list_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response>();

  auto switch_client = node_->create_client<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
    "switch_control_group");
  auto list_client = node_->create_client<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
    "list_control_group");

  switch_client->wait_for_service();
  list_client->wait_for_service();

  // Non-existent group
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("non_exist_group3");
  auto list_res = list_client->async_send_request(list_req);

  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_FALSE(list_res_data->result);


  // Mixed with non-existent group
  list_req->control_group_names.clear();
  list_req->control_group_names.push_back("normal_group1");
  list_req->control_group_names.push_back("non_exist_group3");
  list_req->control_group_names.push_back("normal_group2");

  list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_FALSE(list_res_data->result);
}
// Test normal case for control group reset service
TEST_F(InteractiveTeleopNodeTest, ResetNormal) {
  auto switch_req =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request>();
  auto list_req = std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Request>();
  auto reset_req = std::make_shared<tmc_interactive_teleop_msgs::srv::Reset::Request>();

  auto switch_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Response>();
  auto list_res_data =
    std::make_shared<tmc_interactive_teleop_msgs::srv::ListControlGroup::Response>();
  auto reset_res_data = std::make_shared<tmc_interactive_teleop_msgs::srv::Reset::Response>();

  auto switch_client = node_->create_client<tmc_interactive_teleop_msgs::srv::SwitchControlGroup>(
    "switch_control_group");
  auto list_client = node_->create_client<tmc_interactive_teleop_msgs::srv::ListControlGroup>(
    "list_control_group");
  auto reset_client = node_->create_client<tmc_interactive_teleop_msgs::srv::Reset>("reset");

  switch_client->wait_for_service();
  list_client->wait_for_service();
  reset_client->wait_for_service();

  // Set only one group to Active
  switch_req->control_group_name = "normal_group1";
  switch_req->type = tmc_interactive_teleop_msgs::srv::SwitchControlGroup::Request::ACTIVATE;
  auto switch_res = switch_client->async_send_request(switch_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      switch_res) == rclcpp::FutureReturnCode::SUCCESS);
  switch_res_data = switch_res.get();
  EXPECT_TRUE(switch_res_data->result);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::ACTIVE,
    switch_res_data->state.state);

  // Reset state
  auto reset_res = reset_client->async_send_request(reset_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      reset_res) == rclcpp::FutureReturnCode::SUCCESS);
  reset_res_data = reset_res.get();
  EXPECT_TRUE(reset_res_data->result);

  // Query all states
  list_req->control_group_names.clear();
  auto list_res = list_client->async_send_request(list_req);
  EXPECT_TRUE(
    rclcpp::spin_until_future_complete(
      node_,
      list_res) == rclcpp::FutureReturnCode::SUCCESS);
  list_res_data = list_res.get();
  EXPECT_TRUE(list_res_data->result);
  ASSERT_EQ(5U, list_res_data->states.states.size());

  // All should be INACTIVE
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      0).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      1).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      2).state);
  EXPECT_EQ(
    tmc_interactive_teleop_msgs::msg::ControlGroupState::INACTIVE, list_res_data->states.states.at(
      3).state);
}
}  // namespace tmc_interactive_teleop

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
