// Copyright 2021 the Autoware Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Co-developed by Tier IV, Inc. and Apex.AI, Inc.

#include "ros2_socketcan/socket_can_receiver_node.hpp"
#include "ros2_socketcan/socket_can_common.hpp"

#ifdef USE_AGNOCAST_ENABLED
#include <agnocast_cie_thread_configurator/cie_thread_configurator.hpp>
#endif

#include <pthread.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace lc = rclcpp_lifecycle;
using LNI = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface;
using lifecycle_msgs::msg::State;
using namespace std::chrono_literals;

namespace
{
// Sets the kernel name of a thread. The kernel keeps at most 15 characters.
void set_thread_name(std::thread & thread, const std::string & name)
{
  pthread_setname_np(thread.native_handle(), name.substr(0, 15).c_str());
}
}  // namespace

namespace drivers
{
namespace socketcan
{
SocketCanReceiverNode::SocketCanReceiverNode(rclcpp::NodeOptions options)
: lc::LifecycleNode("socket_can_receiver_node", options)
{
  interface_ = this->declare_parameter("interface", "can0");
  use_bus_time_ = this->declare_parameter<bool>("use_bus_time", false);
  enable_fd_ = this->declare_parameter<bool>("enable_can_fd", false);
  warn_on_receive_timeout_ = this->declare_parameter<bool>("warn_on_receive_timeout", true);
  double interval_sec = this->declare_parameter("interval_sec", 0.01);
  this->declare_parameter("filters", "0:0");
  interval_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(interval_sec));

  RCLCPP_INFO(this->get_logger(), "interface: %s", interface_.c_str());
  RCLCPP_INFO(this->get_logger(), "use bus time: %d", use_bus_time_);
  RCLCPP_INFO(this->get_logger(), "can fd enabled: %s", enable_fd_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "interval(s): %f", interval_sec);
  RCLCPP_INFO(
    this->get_logger(), "warn on receive timeout: %s",
    warn_on_receive_timeout_ ? "true" : "false");

  // The node can configure and activate itself, so that no message between another process
  // and this node is needed to start it. Such a message can be lost while the processes
  // are still discovering each other.
  auto_configure_ = this->declare_parameter<bool>("auto_configure", false);
  auto_activate_ = this->declare_parameter<bool>("auto_activate", false);
  RCLCPP_INFO(this->get_logger(), "auto configure: %s", auto_configure_ ? "true" : "false");
  RCLCPP_INFO(this->get_logger(), "auto activate: %s", auto_activate_ ? "true" : "false");
  if (auto_configure_) {
    // A transition cannot run in the constructor, so it runs once the node spins.
    auto_configure_timer_ = this->create_wall_timer(
      std::chrono::seconds(0), std::bind(&SocketCanReceiverNode::auto_configure, this));
  }
}

void SocketCanReceiverNode::auto_configure()
{
  auto_configure_timer_->cancel();
  if (this->get_current_state().id() != State::PRIMARY_STATE_UNCONFIGURED) {
    return;
  }
  if (this->configure().id() != State::PRIMARY_STATE_INACTIVE) {
    RCLCPP_ERROR(this->get_logger(), "auto_configure failed, the node stays unconfigured.");
  }
}

void SocketCanReceiverNode::auto_activate()
{
  auto_activate_timer_->cancel();
  if (this->get_current_state().id() != State::PRIMARY_STATE_INACTIVE) {
    return;
  }
  if (this->activate().id() != State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_ERROR(this->get_logger(), "auto_activate failed, the node stays inactive.");
  }
}

SocketCanReceiverNode::~SocketCanReceiverNode()
{
  stop_receiver_thread();
}

void SocketCanReceiverNode::stop_receiver_thread()
{
  stop_thread_ = true;
  if (receiver_thread_ && receiver_thread_->joinable()) {
    receiver_thread_->join();
  }
  receiver_thread_.reset();
}

LNI::CallbackReturn SocketCanReceiverNode::on_configure(const lc::State & state)
{
  (void)state;

  // Whoever requests this transition, the automatic configure is no longer needed. If it
  // stayed pending, it could configure the node again after a later cleanup.
  if (auto_configure_timer_) {
    auto_configure_timer_->cancel();
  }

  try {
    receiver_ = std::make_unique<SocketCanReceiver>(interface_, enable_fd_);
    // apply CAN filters
    auto filters = get_parameter("filters").as_string();
    receiver_->SetCanFilters(SocketCanReceiver::CanFilterList(filters));
    RCLCPP_INFO(get_logger(), "applied filters: %s", filters.c_str());
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      this->get_logger(), "Error opening CAN receiver: %s - %s",
      interface_.c_str(), ex.what());
    return LNI::CallbackReturn::FAILURE;
  }

  RCLCPP_DEBUG(this->get_logger(), "Receiver successfully configured.");

  if (!enable_fd_) {
    frames_pub_ = this->create_publisher<can_msgs::msg::Frame>("from_can_bus", 500);
  } else {
    fd_frames_pub_ =
      this->create_publisher<ros2_socketcan_msgs::msg::FdFrame>("from_can_bus_fd", 500);
  }

  stop_thread_ = false;

#ifdef USE_AGNOCAST_ENABLED
  const std::string thread_name = "socket_can_receiver:" + interface_ + ":receiver_thread";
  receiver_thread_ = std::make_unique<std::thread>(
    agnocast_cie_thread_configurator::spawn_non_ros2_thread(
    thread_name.c_str(), &SocketCanReceiverNode::receive, this));
#else
  receiver_thread_ = std::make_unique<std::thread>(&SocketCanReceiverNode::receive, this);
#endif
  set_thread_name(*receiver_thread_, "rx:" + interface_);

  if (auto_activate_) {
    // The node is inactive only after this callback returns, so the activation runs next.
    auto_activate_timer_ = this->create_wall_timer(
      std::chrono::seconds(0), std::bind(&SocketCanReceiverNode::auto_activate, this));
  }

  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn SocketCanReceiverNode::on_activate(const lc::State & state)
{
  (void)state;

  // Whoever requests this transition, the automatic activation is no longer needed. If it
  // stayed pending, it could activate the node again after a later deactivate.
  if (auto_activate_timer_) {
    auto_activate_timer_->cancel();
  }

  if (!enable_fd_) {
    frames_pub_->on_activate();
  } else {
    fd_frames_pub_->on_activate();
  }

  RCLCPP_DEBUG(this->get_logger(), "Receiver activated.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn SocketCanReceiverNode::on_deactivate(const lc::State & state)
{
  (void)state;

  if (!enable_fd_) {
    frames_pub_->on_deactivate();
  } else {
    fd_frames_pub_->on_deactivate();
  }

  RCLCPP_DEBUG(this->get_logger(), "Receiver deactivated.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn SocketCanReceiverNode::on_cleanup(const lc::State & state)
{
  (void)state;

  stop_receiver_thread();

  if (!enable_fd_) {
    frames_pub_.reset();
  } else {
    fd_frames_pub_.reset();
  }

  RCLCPP_DEBUG(this->get_logger(), "Receiver cleaned up.");
  return LNI::CallbackReturn::SUCCESS;
}

LNI::CallbackReturn SocketCanReceiverNode::on_shutdown(const lc::State & state)
{
  (void)state;

  stop_receiver_thread();

  RCLCPP_DEBUG(this->get_logger(), "Receiver shutting down.");
  return LNI::CallbackReturn::SUCCESS;
}

void SocketCanReceiverNode::receive()
{
  CanId receive_id{};

  if (!enable_fd_) {
    can_msgs::msg::Frame frame_msg(rosidl_runtime_cpp::MessageInitialization::ZERO);
    frame_msg.header.frame_id = "can";

    while (rclcpp::ok() && !stop_thread_) {
      if (this->get_current_state().id() != State::PRIMARY_STATE_ACTIVE) {
        std::this_thread::sleep_for(100ms);
        continue;
      }

      try {
        receive_id = receiver_->receive(frame_msg.data.data(), interval_ns_);
      } catch (const SocketCanTimeout &) {
        if (warn_on_receive_timeout_) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "No CAN frame received on %s within %.3f s",
            interface_.c_str(), std::chrono::duration<double>(interval_ns_).count());
        }
        continue;
      } catch (const std::exception & ex) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Error receiving CAN message: %s - %s",
          interface_.c_str(), ex.what());
        continue;
      }

      if (use_bus_time_) {
        frame_msg.header.stamp =
          rclcpp::Time(static_cast<int64_t>(receive_id.get_bus_time() * 1000U));
      } else {
        frame_msg.header.stamp = this->now();
      }

      frame_msg.id = receive_id.identifier();
      frame_msg.is_rtr = (receive_id.frame_type() == FrameType::REMOTE);
      frame_msg.is_extended = receive_id.is_extended();
      frame_msg.is_error = (receive_id.frame_type() == FrameType::ERROR);
      frame_msg.dlc = receive_id.length();
      frames_pub_->publish(std::move(frame_msg));
    }
  } else {
    ros2_socketcan_msgs::msg::FdFrame fd_frame_msg(rosidl_runtime_cpp::MessageInitialization::ZERO);
    fd_frame_msg.header.frame_id = "can";

    while (rclcpp::ok() && !stop_thread_) {
      if (this->get_current_state().id() != State::PRIMARY_STATE_ACTIVE) {
        std::this_thread::sleep_for(100ms);
        continue;
      }

      fd_frame_msg.data.resize(64);

      try {
        receive_id = receiver_->receive_fd(fd_frame_msg.data.data<void>(), interval_ns_);
      } catch (const SocketCanTimeout &) {
        if (warn_on_receive_timeout_) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "No CAN FD frame received on %s within %.3f s",
            interface_.c_str(), std::chrono::duration<double>(interval_ns_).count());
        }
        continue;
      } catch (const std::exception & ex) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Error receiving CAN FD message: %s - %s",
          interface_.c_str(), ex.what());
        continue;
      }

      fd_frame_msg.data.resize(receive_id.length());

      if (use_bus_time_) {
        fd_frame_msg.header.stamp =
          rclcpp::Time(static_cast<int64_t>(receive_id.get_bus_time() * 1000U));
      } else {
        fd_frame_msg.header.stamp = this->now();
      }

      fd_frame_msg.id = receive_id.identifier();
      fd_frame_msg.is_extended = receive_id.is_extended();
      fd_frame_msg.is_error = (receive_id.frame_type() == FrameType::ERROR);
      fd_frame_msg.len = receive_id.length();
      fd_frames_pub_->publish(std::move(fd_frame_msg));
    }
  }
}

}  // namespace socketcan
}  // namespace drivers

RCLCPP_COMPONENTS_REGISTER_NODE(drivers::socketcan::SocketCanReceiverNode)
