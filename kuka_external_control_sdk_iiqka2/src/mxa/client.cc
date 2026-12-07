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
  bool rsi_started;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    rsi_started = rsi_state_ != RsiState::IDLE;
  }
  if (rsi_started)
  {
    RequestRsiCancel();
    std::unique_lock<std::mutex> cancel_lock(state_mutex_);
    cancel_finished_cv_.wait_for(
      cancel_lock, kCancelTimeout, [this] { return cancel_state_ == CancelState::COMPLETE; });
  }

  // Joined regardless of the cancel outcome; the receive timeout bounds the join
  stop_requested_ = true;

  if (keep_alive_thread_.joinable())
  {
    keep_alive_thread_.join();
  }
}

Status Client::Setup()
{
  if (keep_alive_thread_.joinable())
  {
    return {ReturnCode::ERROR, "MXA client already set up"};
  }
  brake_test_status_.store({});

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
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (IsPending(brake_test_status_.load().state))
  {
    return {ReturnCode::ERROR, "Cannot start RSI while a brake test is pending or running"};
  }
  if (cancel_state_ == CancelState::HOLDING || cancel_state_ == CancelState::CANCELLING)
  {
    return {ReturnCode::ERROR, "RSI program cancel still in progress"};
  }
  if (cancel_state_ == CancelState::FAILED)
  {
    return {ReturnCode::ERROR, "Previous RSI program cancellation failed; retry or reset first"};
  }

  control_mode_ = control_mode;
  cycle_time_ = cycle_time;
  stop_message_cycles_ = 0;
  stop_message_reset_used_ = false;
  cancel_state_ = CancelState::IDLE;
  rsi_state_ = RsiState::STARTING;

  // Start CMD dispatcher on first start
  if (dispatcher_state_ == DispatcherState::IDLE)
  {
    dispatcher_state_ = DispatcherState::REQUESTED;
  }

  return event_handler_set_
           ? Status{ReturnCode::OK, "RSI program start requested"}
           : Status{ReturnCode::WARN, "RSI program start requested, but no event handler set"};
}

Status Client::CancelRSI()
{
  std::shared_ptr<CancelOperation> operation;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto request_status = RequestRsiCancelHelper(operation);
    if (request_status.return_code != ReturnCode::OK)
    {
      return request_status;
    }
  }

  std::unique_lock<std::mutex> cancel_lock(state_mutex_);
  if (
    !cancel_finished_cv_.wait_for(
      cancel_lock, kCancelTimeout, [&operation] { return operation->finished; }))
  {
    return {ReturnCode::TIMEOUT, "RSI program cancel timed out"};
  }
  if (!operation->succeeded)
  {
    const auto message =
      "RSI program cancel failed with error ID: " + std::to_string(operation->error_code);
    return {ReturnCode::ERROR, message.c_str()};
  }
  return {ReturnCode::OK, "RSI program cancelled"};
}

Status Client::RequestRsiCancel()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  std::shared_ptr<CancelOperation> operation;
  return RequestRsiCancelHelper(operation);
}

Status Client::RequestRsiCancelHelper(std::shared_ptr<CancelOperation> & operation)
{
  if (IsPending(brake_test_status_.load().state))
  {
    return {ReturnCode::ERROR, "Cannot cancel RSI while a brake test is pending or running"};
  }
  if (
    cancel_state_ == CancelState::HOLDING || cancel_state_ == CancelState::CANCELLING ||
    cancel_state_ == CancelState::COMPLETE)
  {
    operation = cancel_operation_;
    if (operation != nullptr)
    {
      return {ReturnCode::OK, "RSI program cancel already requested"};
    }
  }

  // No new start edge from now on, the keep-alive thread does the rest
  if (rsi_state_ != RsiState::IDLE)
  {
    rsi_state_ = RsiState::STOPPING;
  }
  rsi_cancel_hold_cycles_ = kRsiCancelHoldCycles;
  cancel_state_ = CancelState::HOLDING;
  operation = std::make_shared<CancelOperation>();
  cancel_operation_ = operation;
  return {ReturnCode::OK, "RSI program cancel requested"};
}

bool Client::IsRsiCancelled() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return cancel_state_ == CancelState::COMPLETE;
}

void Client::HandleRsiCancel()
{
  bool cancel_failed = false;
  int cancel_error_code = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (cancel_state_ != CancelState::HOLDING && cancel_state_ != CancelState::CANCELLING)
    {
      return;
    }

    // Cancel only works once the program is stopped, by MOVE_ENABLE = false
    // after the RSI program has ended
    if (cancel_state_ == CancelState::HOLDING && rsi_cancel_hold_cycles_ > 0)
    {
      rsi_cancel_hold_cycles_--;
      return;
    }
    cancel_state_ = CancelState::CANCELLING;
    mxa_wrapper_.moveDisable();

    const auto result = mxa_wrapper_.cancelProgram();
    if (result.block_state == BLOCKSTATE::ACTIVE)
    {
      return;
    }
    if (result.block_state == BLOCKSTATE::DONE)
    {
      // Reset before reporting, so a start may follow at once
      mxa_wrapper_.stopAutoStart();
      ResetRsiState();
      cancel_state_ = CancelState::COMPLETE;
    }
    else
    {
      cancel_state_ = CancelState::FAILED;
      cancel_failed = true;
      cancel_error_code = result.error_code;
    }
    if (cancel_operation_ == nullptr)
    {
      cancel_operation_ = std::make_shared<CancelOperation>();
    }
    cancel_operation_->finished = true;
    cancel_operation_->succeeded = !cancel_failed;
    cancel_operation_->error_code = cancel_error_code;
  }
  cancel_finished_cv_.notify_all();
  if (cancel_failed)
  {
    event_handler_->OnError(
      "RSI program cancel failed with error ID: " + std::to_string(cancel_error_code));
  }
}

void Client::ResetRSI()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  ResetRsiState();
  if (cancel_state_ == CancelState::COMPLETE || cancel_state_ == CancelState::FAILED)
  {
    cancel_state_ = CancelState::IDLE;
  }
}

void Client::ResetRsiState()
{
  rsi_state_ = RsiState::IDLE;
  dispatcher_state_ = DispatcherState::IDLE;
}

void Client::TurnOnDrives() { mxa_wrapper_.drivesOn(); }

void Client::TurnOffDrives() { mxa_wrapper_.drivesOff(); }

Status Client::RequestBrakeTest()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (cancel_state_ == CancelState::HOLDING || cancel_state_ == CancelState::CANCELLING)
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while cancellation is pending"};
  }
  if (rsi_state_ != RsiState::IDLE)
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
  if (dispatcher_state_ == DispatcherState::IDLE)
  {
    dispatcher_state_ = DispatcherState::REQUESTED;
  }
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
      StatusUpdate prev_status_update{};
      prev_status_update.Reset();
      bool status_dispatched = false;
      mxAWrapper::VersionResult version_result;

      while (!stop_requested_)
      {
        connected = ReceiveTelegram(tick, connected);
        if (connected)
        {
          mxa_wrapper_.getmxAOutput(read_buffer_);
          ProcessMxaCycle(version_result);

          // Reset initial error messages
          if (tick <= kInitTimeoutTicks + 1)
          {
            mxa_wrapper_.resetErrors();
          }

          HandleRsiStart();
          HandleRsiCancel();
          HandleBrakeTest();
          DispatchStatusUpdate(prev_status_update, status_dispatched);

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

bool Client::ReceiveTelegram(int tick, bool connected)
{
  if (
    udp_subscriber_->WaitForAndReceive(kUDPTimeoutMs) ==
    os::core::udp::communication::Subscriber::ErrorCode::kSuccess)
  {
    std::memcpy(
      read_buffer_, udp_subscriber_->GetMessage().first,
      udp_subscriber_->GetMessage().second);

    if (status_update_handler_ != nullptr)
    {
      status_update_handler_->OnTelegramReceived();
    }
    return true;
  }
  if (tick > kInitTimeoutTicks && connected)
  {
    // Ignore timeouts during the first ticks, when they are expected.
    reset_before_start_ = true;
    event_handler_->OnError("Keep-alive thread: UDP subscriber receive timed out");
    return false;
  }
  return connected;
}

void Client::ProcessMxaCycle(mxAWrapper::VersionResult & version_result)
{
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

  if (const auto version_error_code = CheckRosRuntimeVersion(version_result);
      version_error_code.has_value())
  {
    error_code = *version_error_code;
  }
  ReportMxaError(error_code, version_result.version.major);
}

void Client::ReportMxaError(int error_code, int runtime_major_version)
{
  std::string error_msg;
  switch (error_code)
  {
    case 0:
      break;
    // Do not trigger an error for a previous UDP timeout.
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
                  " and KRC: " + std::to_string(runtime_major_version);
      break;
    default:
      error_msg = "Keep-alive thread error occurred with ID: " + std::to_string(error_code);
      break;
  }

  if (error_code != 0 && active_error_code_ != error_code)
  {
    event_handler_->OnError(error_msg);
  }
  active_error_code_ = error_code;
}

void Client::HandleBrakeTest()
{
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

  if (!IsFinished(previous_brake_test_status.state) && IsFinished(brake_test_status.state))
  {
    mxa_wrapper_.moveDisable();
    {
      std::lock_guard<std::mutex> cancel_lock(state_mutex_);
      rsi_cancel_hold_cycles_ = 0;
      cancel_state_ = CancelState::CANCELLING;
      cancel_operation_ = std::make_shared<CancelOperation>();
    }
    mxa_wrapper_.drivesOff();
  }

  auto expected_brake_test_status = previous_brake_test_status;
  brake_test_status_.compare_exchange_strong(expected_brake_test_status, brake_test_status);
}

void Client::DispatchStatusUpdate(StatusUpdate & previous_status, bool & status_dispatched)
{
  if (status_update_handler_ == nullptr)
  {
    return;
  }

  StatusUpdate status_update{};
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    status_update.control_mode_ = control_mode_;
    status_update.cycle_time_ = cycle_time_;
  }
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
  if (!status_dispatched || status_update != previous_status)
  {
    status_update_handler_->OnStatusUpdateReceived(status_update);
    previous_status = status_update;
    status_dispatched = true;
  }
}

void Client::HandleRsiStart()
{
  bool sampling_started = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    // The cancel owns MOVE_ENABLE and the dispatcher until it is done
    if (cancel_state_ == CancelState::HOLDING || cancel_state_ == CancelState::CANCELLING)
    {
      return;
    }

    // AutoStart - sets existing signals of AutomaticExternal in the correct
    // sequence - used to activate AutExt block easier...
    if (dispatcher_state_ != DispatcherState::IDLE)
    {
      if (!ResetProgramBeforeStart())
      {
        return;
      }
      auto result = mxa_wrapper_.startMxAServer();
      if (result.block_state != BLOCKSTATE::DONE)
      {
        if (result.block_state == BLOCKSTATE::ERROR)
        {
          auto previous_status = brake_test_status_.load();
          while (IsPending(previous_status.state))
          {
            const BrakeTestStatus failed_status{BrakeTestState::ERROR, result.error_code};
            if (brake_test_status_.compare_exchange_weak(previous_status, failed_status))
            {
              break;
            }
          }
        }
        // A stalled stop-message confirm may need one program reset to clear a latched stop.
        if (!mxa_wrapper_.autoStartConfirmingStopMessage())
        {
          stop_message_cycles_ = 0;
        }
        else if (++stop_message_cycles_ >= kStopMessageConfirmCycles && !stop_message_reset_used_)
        {
          stop_message_reset_used_ = true;
          reset_before_start_ = true;
          dispatcher_state_ = DispatcherState::REQUESTED;
        }
        return;
      }
      dispatcher_state_ = DispatcherState::IDLE;
      // New rising edge for the start command, the flag may be left set by a cancel
      mxa_wrapper_.resetRSI();
    }

    // Call program starting RSI, once the dispatcher is up
    if (
      !mxa_wrapper_.isServerActive() ||
      (rsi_state_ != RsiState::STARTING && rsi_state_ != RsiState::SAMPLING))
    {
      return;
    }

    auto process_rsi_res =
      mxa_wrapper_.processRSI(static_cast<int>(control_mode_), static_cast<int>(cycle_time_));
    if (process_rsi_res.block_state == BLOCKSTATE::ACTIVE && rsi_state_ == RsiState::STARTING)
    {
      rsi_state_ = RsiState::SAMPLING;
      sampling_started = true;
    }
    else if (process_rsi_res.block_state == BLOCKSTATE::DONE)
    {
      rsi_state_ = RsiState::COMPLETE;
    }
  }
  if (sampling_started)
  {
    event_handler_->OnSampling();
  }
}

bool Client::ResetProgramBeforeStart()
{
  if (
    (dispatcher_state_ == DispatcherState::STARTING ||
     dispatcher_state_ == DispatcherState::WAITING_FOR_DISPATCHER) &&
    reset_before_start_)
  {
    dispatcher_state_ = DispatcherState::REQUESTED;
  }
  if (dispatcher_state_ == DispatcherState::REQUESTED)
  {
    if (!reset_before_start_)
    {
      dispatcher_state_ = DispatcherState::STARTING;
      return true;
    }
    if (!mxa_wrapper_.isInitialized())
    {
      return false;
    }
    reset_before_start_ = false;
    mxa_wrapper_.stopAutoStart();
    pre_start_cycles_ = 0;
    dispatcher_state_ = DispatcherState::RESETTING_PROGRAM;
  }

  if (dispatcher_state_ == DispatcherState::RESETTING_PROGRAM)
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
    dispatcher_state_ = DispatcherState::WAITING_FOR_DISPATCHER;
    return false;
  }

  if (dispatcher_state_ == DispatcherState::WAITING_FOR_DISPATCHER)
  {
    // startMxAServer takes a running dispatcher as started, so wait until the cancelled one is gone
    if (mxa_wrapper_.isServerActive())
    {
      ++pre_start_cycles_;
      if (pre_start_cycles_ < kDispatcherFreeTimeoutCycles)
      {
        return false;
      }
    }
    stop_message_cycles_ = 0;
    dispatcher_state_ = DispatcherState::STARTING;
  }
  return true;
}

}  // namespace kuka::external::control::kss::mxa
