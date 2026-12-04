// Copyright 2025 KUKA Hungaria Kft.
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

#include "kuka/external-control-sdk/kss/mxa/client.h"

#include <algorithm>
#include <cstring>

AXIS_GROUP_REF KRC_AXISGROUPREFARR[6];

using kuka::external::control::ControlMode;

namespace kuka::external::control::kss::mxa
{

std::atomic<bool> Client::instance_active_{false};

Client::Client(const std::string & controller_ip, int client_port)
{
  // The write block sets single bits only, and the KRC reads the bits it leaves alone
  std::memset(read_buffer_, 0, sizeof(read_buffer_));
  std::memset(write_buffer_, 0, sizeof(write_buffer_));
  udp_publisher_ = std::make_unique<os::core::udp::communication::Publisher>(
    os::core::udp::communication::SocketAddress(controller_ip, kMXAServerPort),
    os::core::udp::communication::SocketAddress(kMXAClientSendPort), false);

  udp_subscriber_ = std::make_unique<os::core::udp::communication::Subscriber>(
    os::core::udp::communication::SocketAddress(client_port),
    os::core::udp::communication::SocketAddress(), false);

  event_handler_ = std::make_unique<EventHandler>();
}

Client::~Client()
{
  // Request the cancel and wait, bounded, since the link may never come up
  if (rsi_started_)
  {
    RequestRsiCancel();
    std::unique_lock<std::mutex> cancel_lock(cancel_finished_mutex_);
    cancel_finished_cv_.wait_for(
      cancel_lock, kCancelTimeout, [this] { return cancelled_.load(); });
  }

  // Joined regardless of the cancel outcome; the receive timeout bounds the join
  stop_requested_ = true;

  if (keep_alive_thread_.joinable())
  {
    keep_alive_thread_.join();
  }
  if (owns_instance_)
  {
    instance_active_ = false;
  }
}

Status Client::Setup()
{
  if (keep_alive_thread_.joinable())
  {
    return {ReturnCode::ERROR, "MXA client already set up"};
  }
  brake_test_status_.store({});
  if (!owns_instance_)
  {
    bool expected = false;
    if (!instance_active_.compare_exchange_strong(expected, true))
    {
      return {ReturnCode::ERROR, "Another MXA client is set up in this process"};
    }
    owns_instance_ = true;
  }

  auto pub_setup_ret = udp_publisher_->Setup();
  if (pub_setup_ret != os::core::udp::communication::Publisher::ErrorCode::kSuccess)
  {
    const auto message =
      "UDP publisher setup failed with code " + std::to_string(static_cast<int>(pub_setup_ret));
    return {ReturnCode::ERROR, message.c_str()};
  }

  auto sub_setup_ret = udp_subscriber_->Setup();
  if (sub_setup_ret != os::core::udp::communication::Publisher::ErrorCode::kSuccess)
  {
    const auto message =
      "UDP subscriber setup failed with code " + std::to_string(static_cast<int>(sub_setup_ret));
    return {ReturnCode::ERROR, message.c_str()};
  }

  // Reset link state while preserving the process-wide order id counters.
  for (auto & group : KRC_AXISGROUPREFARR)
  {
    const auto last_order_id = group.LASTORDERID;
    group = AXIS_GROUP_REF{};
    group.LASTORDERID = last_order_id;
  }
  // The KRC may hold a halted program from the last link, which this client cannot see
  reset_before_start_ = true;
  StartKeepAliveThread();

  return {ReturnCode::OK, "MXA client setup succeeded"};
}

Status Client::RegisterEventHandler(std::unique_ptr<EventHandler> && event_handler)
{
  if (event_handler == nullptr)
  {
    return {ReturnCode::ERROR, "Event handler cannot be null"};
  }

  std::lock_guard<std::mutex> lck(event_handler_mutex_);

  event_handler_ = std::move(event_handler);
  event_handler_set_ = true;

  return {ReturnCode::OK, "Event handler registered successfully"};
};

Status Client::StartRSI(ControlMode control_mode, CycleTime cycle_time)
{
  std::lock_guard<std::mutex> lock(brake_test_mutex_);
  if (IsPending(brake_test_status_.load().state))
  {
    return {ReturnCode::ERROR, "Cannot start RSI while a brake test is pending or running"};
  }
  if (cancel_requested_)
  {
    return {ReturnCode::ERROR, "Cannot start RSI while program cancellation is pending"};
  }

  control_mode_ = control_mode;
  cycle_time_ = cycle_time;
  rsi_started_notification_sent_ = false;
  stop_message_cycles_ = 0;
  stop_message_reset_used_ = false;
  cancelled_ = false;
  rsi_started_ = true;

  // Start CMD dispatcher on first start
  start_cmd_dispatcher_ = true;
  start_rsi_ = true;

  return event_handler_set_
           ? Status{ReturnCode::OK, "RSI program start requested"}
           : Status{ReturnCode::WARN, "RSI program start requested, but no event handler set"};
}

Status Client::CancelRSI()
{
  RequestRsiCancel();

  std::unique_lock<std::mutex> cancel_lock(cancel_finished_mutex_);
  if (
    !cancel_finished_cv_.wait_for(cancel_lock, kCancelTimeout, [this] { return cancelled_.load(); }))
  {
    return {ReturnCode::TIMEOUT, "RSI program cancel timed out"};
  }
  return {ReturnCode::OK, "RSI program cancelled"};
}

Status Client::RequestRsiCancel()
{
  std::lock_guard<std::mutex> cancel_lock(cancel_finished_mutex_);
  if (cancel_requested_)
  {
    return {ReturnCode::OK, "RSI program cancel already requested"};
  }
  // No new start edge from now on, the keep-alive thread does the rest
  start_rsi_ = false;
  cancelled_ = false;
  rsi_cancel_hold_cycles_ = kRsiCancelHoldCycles;
  cancel_requested_ = true;
  return {ReturnCode::OK, "RSI program cancel requested"};
}

bool Client::IsRsiCancelled() const { return cancelled_; }

void Client::HandleRsiCancel()
{
  if (!cancel_requested_)
  {
    return;
  }

  // Cancel only works once the program is stopped, by MOVE_ENABLE = false
  // after the RSI program has ended
  if (rsi_cancel_hold_cycles_ > 0)
  {
    rsi_cancel_hold_cycles_--;
    return;
  }
  mxa_wrapper_.moveDisable();

  if (mxa_wrapper_.cancelProgram().block_state == BLOCKSTATE::DONE)
  {
    // Reset before reporting, so a start may follow at once
    mxa_wrapper_.stopAutoStart();
    ResetRSI();
    SetToCancelled();
  }
}

void Client::SetToCancelled()
{
  {
    std::lock_guard<std::mutex> cancel_lock(cancel_finished_mutex_);
    cancelled_ = true;
    cancel_requested_ = false;
  }
  cancel_finished_cv_.notify_one();
}

void Client::ResetRSI()
{
  rsi_started_ = false;
  start_cmd_dispatcher_ = false;
  start_rsi_ = false;
  pre_start_phase_ = PreStartPhase::NONE;
}

void Client::TurnOnDrives() { mxa_wrapper_.drivesOn(); }

void Client::TurnOffDrives() { mxa_wrapper_.drivesOff(); }

Status Client::RequestBrakeTest()
{
  std::lock_guard<std::mutex> lock(brake_test_mutex_);
  if (cancel_requested_)
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while cancellation is pending"};
  }
  if (rsi_started_ || start_rsi_)
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while RSI is running"};
  }

  auto current_status = brake_test_status_.load();
  if (
    current_status.state == BrakeTestState::REQUESTED ||
    current_status.state == BrakeTestState::PREPARING ||
    current_status.state == BrakeTestState::RUNNING)
  {
    return {ReturnCode::WARN, "Brake test already pending or running"};
  }

  brake_test_status_.store({BrakeTestState::REQUESTED, 0});
  start_cmd_dispatcher_ = true;
  return {ReturnCode::OK, "Brake test requested"};
}

BrakeTestStatus Client::GetBrakeTestStatus() const
{
  return brake_test_status_.load();
}

void Client::ResetBrakeTestStatus()
{
  auto status = brake_test_status_.load();
  if (IsFinished(status.state))
  {
    brake_test_status_.compare_exchange_strong(status, BrakeTestStatus{});
  }
}

Status Client::RegisterEventHandlerExtension(std::unique_ptr<IEventHandlerExtension> && extension)
{
  if (extension == nullptr)
  {
    return {ReturnCode::ERROR, "Event handler extension cannot be null"};
  }

  event_handler_extension_ = std::move(extension);
  return {ReturnCode::OK, "Registered event handler extension"};
}

Status Client::RegisterStatusUpdateHandler(std::unique_ptr<IStatusUpdateHandler> && handler)
{
  if (handler == nullptr)
  {
    return {ReturnCode::ERROR, "Status update handler cannot be null"};
  }

  status_update_handler_ = std::move(handler);
  return {ReturnCode::OK, "Registered status update handler"};
}

std::optional<int> Client::CheckRosRuntimeVersion(mxAWrapper::VersionResult & version_result)
{
  if (!mxa_wrapper_.isInitialized())
  {
    ros_runtime_version_checked_ = false;
    return std::nullopt;
  }

  if (ros_runtime_version_checked_)
  {
    return std::nullopt;
  }

  version_result = mxa_wrapper_.readRosRuntimeVersion();
  if (version_result.status.block_state == BLOCKSTATE::DONE)
  {
    ros_runtime_version_checked_ = true;
    if (version_result.version.major != kRosRuntimeVersionMajor)
    {
      return -1;
    }

    return std::nullopt;
  }

  if (version_result.status.block_state == BLOCKSTATE::ERROR)
  {
    ros_runtime_version_checked_ = true;
    return version_result.status.error_code;
  }

  return std::nullopt;
}

void Client::StartKeepAliveThread()
{
  keep_alive_thread_ = std::thread(
    [this]
    {
      int tick = 1;
      bool connected = false;
      std::string error_msg;
      StatusUpdate status_update{};
      StatusUpdate prev_status_update{};
      status_update.Reset();
      prev_status_update.Reset();
      bool status_dispatched = false;
      mxAWrapper::VersionResult version_result;

      while (!stop_requested_)
      {
        if (
          udp_subscriber_->WaitForAndReceive(kUDPTimeoutMs) ==
          os::core::udp::communication::Subscriber::ErrorCode::kSuccess)
        {
          std::memcpy(
            read_buffer_, udp_subscriber_->GetMessage().first,
            udp_subscriber_->GetMessage().second);

          connected = true;
          if (status_update_handler_ != nullptr)
          {
            status_update_handler_->OnTelegramReceived();
          }
        }
        else if (tick > kInitTimeoutTicks && connected)
        {
          // Mark MXA UDP timeout as an error except in the first ticks, since
          // that always occurs
          connected = false;
          // A cancel in flight is lost with the link, and RSI stops with a $CORRECTION stop
          reset_before_start_ = true;
          event_handler_->OnError("Keep-alive thread: UDP subscriber receive timed out");
        }
        if (connected)
        {
          // ----------------------------------------------------------------------------
          // Read
          mxa_wrapper_.getmxAOutput(read_buffer_);

          // Initialize & handle errors
          int error_code = mxa_wrapper_.mxACycle();
          if (
            mxa_wrapper_.isInitialized() && event_handler_extension_ &&
            !connected_notification_sent_)
          {
            event_handler_extension_->OnConnected(
              InitializationData(mxa_wrapper_.getNumAxes(), mxa_wrapper_.getNumExtAxes()));
            connected_notification_sent_ = true;
          }
          else if (!mxa_wrapper_.isInitialized())
          {
            connected_notification_sent_ = false;
          }

          // Read ROS runtime version from KRC, once after initialization
          if (const auto version_error_code = CheckRosRuntimeVersion(version_result);
              version_error_code.has_value())
          {
            error_code = *version_error_code;
          }

          switch (error_code)
          {
            case 0:
              break;
            // do not trigger error for a previous UDP timeout
            case 83:
              error_code = 0;
              break;
            case 801:
              error_msg = "STOPMESS active";
              break;
            case 523:
              error_msg = "Robot not in Ext operation mode";
              break;
            case 525:
              error_msg = "ESTOP is active";
              break;
            case -1:
              error_msg = "ROS runtime major version mismatch between client: " +
                          std::to_string(kRosRuntimeVersionMajor) +
                          " and KRC: " + std::to_string(version_result.version.major);
              break;
            default:
              error_msg = "Keep-alive thread error occurred with ID: " + std::to_string(error_code);
              break;
          }

          // Only trigger errors if server has started
          if (error_code != 0 && active_error_code_ != error_code)
          {
            event_handler_->OnError(error_msg);
          }

          active_error_code_ = error_code;

          // Reset initial error messages
          if (tick <= kInitTimeoutTicks + 1)
          {
            mxa_wrapper_.resetErrors();
          }

          // ----------------------------------------------------------------------------
          HandleRsiStart();
          HandleRsiCancel();
          // ----------------------------------------------------------------------------

          const auto previous_brake_test_status = brake_test_status_.load();
          auto brake_test_status = previous_brake_test_status;

          switch (brake_test_status.state)
          {
            case BrakeTestState::REQUESTED:
              brake_test_status.state = BrakeTestState::PREPARING;
              break;

            case BrakeTestState::PREPARING:
              if (!mxa_wrapper_.isServerActive())
              {
                break;
              }

              {
                const auto prepare_result = mxa_wrapper_.prepareBrakeTest();
                if (prepare_result.block_state == BLOCKSTATE::ERROR)
                {
                  brake_test_status.state = BrakeTestState::ERROR;
                  brake_test_status.error_code = prepare_result.error_code;
                }
                else if (prepare_result.block_state == BLOCKSTATE::DONE)
                {
                  brake_test_status.state = BrakeTestState::RUNNING;
                }
              }
              break;

            case BrakeTestState::RUNNING:
              brake_test_status = mxa_wrapper_.processBrakeTest();
              break;

            default:
              break;
          }

          if (
            !IsFinished(previous_brake_test_status.state) &&
            IsFinished(brake_test_status.state))
          {
            mxa_wrapper_.moveDisable();
            {
              std::lock_guard<std::mutex> cancel_lock(cancel_finished_mutex_);
              cancelled_ = false;
              rsi_cancel_hold_cycles_ = 0;
              cancel_requested_ = true;
            }
            mxa_wrapper_.drivesOff();
          }

          auto expected_brake_test_status = previous_brake_test_status;
          brake_test_status_.compare_exchange_strong(
            expected_brake_test_status, brake_test_status);

          // Before writing the output buffer, send status update
          if (status_update_handler_ != nullptr)
          {
            status_update.control_mode_ = control_mode_;
            status_update.cycle_time_ = cycle_time_;
            status_update.drives_powered_ = mxa_wrapper_.drivesPowered();
            status_update.emergency_stop_ = mxa_wrapper_.emergencyStop();
            status_update.guard_stop_ = mxa_wrapper_.guardStop();
            status_update.in_motion_ = mxa_wrapper_.inMotion();
            status_update.motion_possible_ = mxa_wrapper_.motionPossible();
            status_update.operation_mode_ = static_cast<OperationMode>(mxa_wrapper_.getOpMode());
            status_update.robot_stopped_ = mxa_wrapper_.robotStopped();
            status_update.brake_test_requested_ = mxa_wrapper_.brakeTestRequested();
            status_update.brake_test_warning_ = mxa_wrapper_.brakeTestWarning();
            status_update.stop_message_active_ = mxa_wrapper_.stopMessageActive();
            status_update.move_enable_sent_ = mxa_wrapper_.moveEnableSent();
            if (!status_dispatched || status_update != prev_status_update)
            {
              status_update_handler_->OnStatusUpdateReceived(status_update);
              prev_status_update = status_update;
              status_dispatched = true;
            }
          }

          // ----------------------------------------------------------------------------
          // Write
          mxa_wrapper_.setmxAInput(write_buffer_);
        }
        // Send command
        udp_publisher_->Send(write_buffer_, kMXABufferSize);

        // Count ticks until needed
        if (tick <= kInitTimeoutTicks + 1)
        {
          tick++;
        }
      }
    });
}

void Client::HandleRsiStart()
{
  // The cancel owns MOVE_ENABLE and the dispatcher until it is done
  if (cancel_requested_)
  {
    return;
  }

  // AutoStart - sets existing signals of AutomaticExternal in the correct
  // sequence - used to activate AutExt block easier...
  if (start_cmd_dispatcher_)
  {
    if (!ResetProgramBeforeStart())
    {
      return;
    }
    auto result = mxa_wrapper_.startMxAServer();
    if (result.block_state != BLOCKSTATE::DONE)
    {
      if (!mxa_wrapper_.autoStartConfirmingStopMessage())
      {
        stop_message_cycles_ = 0;
      }
      else if (++stop_message_cycles_ >= kStopMessageConfirmCycles && !stop_message_reset_used_)
      {
        stop_message_reset_used_ = true;
        reset_before_start_ = true;
      }
      return;
    }
    start_cmd_dispatcher_ = false;
    // New rising edge for the start command, the flag may be left set by a cancel
    mxa_wrapper_.resetRSI();
  }

  // Call program starting RSI, once the dispatcher is up
  if (!mxa_wrapper_.isServerActive() || !start_rsi_)
  {
    return;
  }

  auto process_rsi_res =
    mxa_wrapper_.processRSI(static_cast<int>(control_mode_), static_cast<int>(cycle_time_));
  if (process_rsi_res.block_state == BLOCKSTATE::ACTIVE && !rsi_started_notification_sent_)
  {
    rsi_started_notification_sent_ = true;
    event_handler_->OnSampling();
  }
  if (process_rsi_res.block_state == BLOCKSTATE::DONE)
  {
    start_rsi_ = false;
  }
}

bool Client::ResetProgramBeforeStart()
{
  if (pre_start_phase_ == PreStartPhase::NONE)
  {
    if (!reset_before_start_)
    {
      return true;
    }
    if (!mxa_wrapper_.isInitialized())
    {
      return false;
    }
    reset_before_start_ = false;
    mxa_wrapper_.stopAutoStart();
    pre_start_cycles_ = 0;
    pre_start_phase_ = PreStartPhase::CANCEL;
  }

  if (pre_start_phase_ == PreStartPhase::CANCEL)
  {
    mxa_wrapper_.moveDisable();
    const auto result = mxa_wrapper_.cancelProgram();
    // An error ends the cancel too: the start below still gets its chance
    if (result.block_state == BLOCKSTATE::ACTIVE)
    {
      if (++pre_start_cycles_ < kPreStartCancelTimeoutCycles)
      {
        return false;
      }
      mxa_wrapper_.stopCancel();
    }
    pre_start_cycles_ = 0;
    pre_start_phase_ = PreStartPhase::WAIT_DISPATCHER_FREE;
    return false;
  }

  // startMxAServer takes a running dispatcher as started, so wait until the cancelled one is gone
  if (mxa_wrapper_.isServerActive() && ++pre_start_cycles_ < kDispatcherFreeTimeoutCycles)
  {
    return false;
  }
  stop_message_cycles_ = 0;
  pre_start_phase_ = PreStartPhase::NONE;
  return true;
}

}  // namespace kuka::external::control::kss::mxa
