// Copyright 2026 the Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_socketcan/socket_can_receiver.hpp"
#include "ros2_socketcan/socket_can_receiver_node.hpp"
#include "ros2_socketcan/socket_can_sender_node.hpp"

using namespace std::chrono_literals;
using lifecycle_msgs::msg::State;

// With the auto_configure and auto_activate parameters, a node runs its own
// transitions when it spins. No service request and no transition event from
// another process is involved, so these tests only spin the node.

namespace
{
constexpr auto kInterface = "vcan0";
constexpr auto kMissingInterface = "nocan9";

bool vcan0_available()
{
  try {
    drivers::socketcan::SocketCanReceiver receiver{kInterface};
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

template<typename NodeT>
class AutoLifecycle : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  // Most tests open the interface. Without vcan0 they are skipped, unless the
  // environment requires it, as in the vcan CI job.
  bool require_vcan0()
  {
    if (vcan0_available()) {
      return true;
    }
    if (std::getenv("ROS2_SOCKETCAN_REQUIRE_VCAN0") != nullptr) {
      ADD_FAILURE() << "vcan0 is required by ROS2_SOCKETCAN_REQUIRE_VCAN0 but not available";
    }
    return false;
  }

  std::shared_ptr<NodeT> make_node(
    bool auto_configure, bool auto_activate, const std::string & interface = kInterface)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {{"interface", interface}, {"auto_configure", auto_configure},
        {"auto_activate", auto_activate}});
    auto node = std::make_shared<NodeT>(std::move(options));
    executor_.add_node(node->get_node_base_interface());
    return node;
  }

  // Spins until the node is in the expected state, for 2 seconds at most.
  uint8_t spin_until(const std::shared_ptr<NodeT> & node, uint8_t expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (node->get_current_state().id() != expected &&
      std::chrono::steady_clock::now() < deadline)
    {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(1ms);
    }
    return node->get_current_state().id();
  }

  // Spins for a while, to give a transition that must not happen the time to happen.
  uint8_t spin_for_a_while(const std::shared_ptr<NodeT> & node)
  {
    const auto deadline = std::chrono::steady_clock::now() + 300ms;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(1ms);
    }
    return node->get_current_state().id();
  }

  // Counts the configure transitions of the node. The node classes are final, so the
  // transition callback is replaced by one that counts and then runs the one of the node.
  void count_configure_attempts(const std::shared_ptr<NodeT> & node)
  {
    auto * raw_node = node.get();
    node->register_on_configure(
      [this, raw_node](const rclcpp_lifecycle::State & state) {
        ++configure_attempts_;
        return raw_node->on_configure(state);
      });
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  int configure_attempts_{0};
};

using NodeTypes = ::testing::Types<
  drivers::socketcan::SocketCanSenderNode, drivers::socketcan::SocketCanReceiverNode>;
TYPED_TEST_SUITE_P(AutoLifecycle);
}  // namespace

// The parameters are false by default: a node that is run directly or loaded
// into a container waits for its transitions, as before.
TYPED_TEST_P(AutoLifecycle, stays_unconfigured_by_default)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"interface", kInterface}});
  auto node = std::make_shared<TypeParam>(std::move(options));
  this->executor_.add_node(node->get_node_base_interface());
  EXPECT_FALSE(node->get_parameter("auto_configure").as_bool());
  EXPECT_FALSE(node->get_parameter("auto_activate").as_bool());
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);
}

TYPED_TEST_P(AutoLifecycle, configures_and_activates_itself)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, true);
  EXPECT_EQ(node->get_current_state().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->spin_until(node, State::PRIMARY_STATE_ACTIVE), State::PRIMARY_STATE_ACTIVE);
}

TYPED_TEST_P(AutoLifecycle, auto_configure_alone_stops_at_inactive)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, false);
  EXPECT_EQ(
    this->spin_until(node, State::PRIMARY_STATE_INACTIVE), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_INACTIVE);
}

// auto_activate does not depend on who configures the node.
TYPED_TEST_P(AutoLifecycle, auto_activate_alone_activates_after_a_manual_configure)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(false, true);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);

  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_until(node, State::PRIMARY_STATE_ACTIVE), State::PRIMARY_STATE_ACTIVE);
}

// auto_configure acts once, at startup. auto_activate acts after each configure.
TYPED_TEST_P(AutoLifecycle, activates_again_after_cleanup_and_configure)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, true);
  ASSERT_EQ(this->spin_until(node, State::PRIMARY_STATE_ACTIVE), State::PRIMARY_STATE_ACTIVE);

  EXPECT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);

  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_until(node, State::PRIMARY_STATE_ACTIVE), State::PRIMARY_STATE_ACTIVE);
}

// A manual transition that comes first wins: the node does not configure twice.
TYPED_TEST_P(AutoLifecycle, accepts_a_manual_configure_before_it_spins)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, true);
  this->count_configure_attempts(node);
  EXPECT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_until(node, State::PRIMARY_STATE_ACTIVE), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(this->configure_attempts_, 1);
}

// A transition requested by hand before the node spins is kept. The automatic transition
// that is still pending must not undo it.
TYPED_TEST_P(AutoLifecycle, keeps_a_manual_deactivate_before_it_spins)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(false, true);
  ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(node->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_INACTIVE);
}

TYPED_TEST_P(AutoLifecycle, keeps_a_manual_cleanup_before_it_spins)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, false);
  this->count_configure_attempts(node);
  ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->configure_attempts_, 1);
}

TYPED_TEST_P(AutoLifecycle, keeps_a_manual_cleanup_before_it_spins_with_both_parameters)
{
  if (!this->require_vcan0()) {
    GTEST_SKIP() << "vcan0 is not available";
  }
  auto node = this->make_node(true, true);
  this->count_configure_attempts(node);
  ASSERT_EQ(node->configure().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->configure_attempts_, 1);
}

// A configure that fails is attempted once and is not retried. This test needs no CAN
// interface.
TYPED_TEST_P(AutoLifecycle, configures_once_when_the_interface_is_missing)
{
  auto node = this->make_node(true, true, kMissingInterface);
  this->count_configure_attempts(node);
  EXPECT_EQ(this->spin_for_a_while(node), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(this->configure_attempts_, 1);
}

REGISTER_TYPED_TEST_SUITE_P(
  AutoLifecycle,
  stays_unconfigured_by_default,
  configures_and_activates_itself,
  auto_configure_alone_stops_at_inactive,
  auto_activate_alone_activates_after_a_manual_configure,
  activates_again_after_cleanup_and_configure,
  accepts_a_manual_configure_before_it_spins,
  keeps_a_manual_deactivate_before_it_spins,
  keeps_a_manual_cleanup_before_it_spins,
  keeps_a_manual_cleanup_before_it_spins_with_both_parameters,
  configures_once_when_the_interface_is_missing);
INSTANTIATE_TYPED_TEST_SUITE_P(SocketCan, AutoLifecycle, NodeTypes, );
