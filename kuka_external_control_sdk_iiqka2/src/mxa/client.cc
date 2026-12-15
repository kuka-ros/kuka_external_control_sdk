// Copyright 2026 KUKA Hungaria Kft.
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
#include <array>
#include <cstdio>
#include <cstring>
#include <exception>
#include <new>
#include <system_error>
#include <type_traits>

AXIS_GROUP_REF KRC_AXISGROUPREFARR[6];

using kuka::external::control::ControlMode;

namespace kuka::external::control::kss::mxa
{
namespace
{
constexpr int kCancellationTimeoutError = -3;
std::mutex axis_group_mutex;
std::array<bool, 6> axis_group_in_use{};

std::string CancelFailureMessage(const BLOCKRESULT & result)
{
  if (result.block_state == BLOCKSTATE::ERROR && result.error_code == kCancellationTimeoutError)
  {
    return "RSI program cancel timed out";
  }
  if (result.block_state == BLOCKSTATE::ABORTED)
  {
    return "Controller aborted RSI program cancellation";
  }
  return "RSI program cancel failed with error ID: " + std::to_string(result.error_code);
}
}  // namespace

AxisGroupReservation::AxisGroupReservation(int id) : id_(id)
{
  std::lock_guard<std::mutex> lock(axis_group_mutex);
  if (id > 0 && id < static_cast<int>(axis_group_in_use.size()) && !axis_group_in_use[id])
  {
    axis_group_in_use[id] = true;
    reserved_ = true;
  }
}

AxisGroupReservation::~AxisGroupReservation()
{
  if (reserved_)
  {
    std::lock_guard<std::mutex> lock(axis_group_mutex);
    axis_group_in_use[id_] = false;
  }
}

bool AxisGroupReservation::TryAttach()
{
  bool expected = false;
  return reserved_ && attached_.compare_exchange_strong(expected, true);
}

void AxisGroupReservation::Detach() { attached_ = false; }

Client::Client(const std::string & controller_ip, int client_port)
: Client(controller_ip, client_port, nullptr)
{
}

Client::Client(
  const std::string & controller_ip, int client_port,
  std::shared_ptr<AxisGroupReservation> axis_group)
: Client(
    controller_ip, client_port, std::move(axis_group), Configuration::kDefaultMxaClientSendPort)
{
}

Client::Client(
  const std::string & controller_ip, int client_port,
  std::shared_ptr<AxisGroupReservation> axis_group, uint16_t client_send_port)
: axis_group_(axis_group ? std::move(axis_group) : std::make_shared<AxisGroupReservation>(1)),
  mxa_wrapper_(axis_group_->Id())
{
  // The write block sets single bits only, and the KRC reads the bits it leaves alone
  std::memset(read_buffer_, 0, sizeof(read_buffer_));
  std::memset(write_buffer_, 0, sizeof(write_buffer_));
  udp_publisher_ = std::make_unique<os::core::udp::communication::Publisher>(
    os::core::udp::communication::SocketAddress(controller_ip, kMXAServerPort),
    os::core::udp::communication::SocketAddress(client_send_port), false);

  udp_subscriber_ = std::make_unique<os::core::udp::communication::Subscriber>(
    os::core::udp::communication::SocketAddress(client_port),
    os::core::udp::communication::SocketAddress(), false);

  event_handler_ = std::make_unique<EventHandler>();
  axis_group_attached_ = axis_group_->TryAttach();
}

Client::~Client()
{
  if (!keep_alive_thread_.joinable())
  {
    if (axis_group_attached_)
    {
      axis_group_->Detach();
    }
    return;
  }

  // Request the cancel and wait, bounded, since the link may never come up
  try
  {
    std::unique_lock<std::mutex> lock(state_mutex_);
    if (
      !BrakeTestActive() && !std::holds_alternative<ApplyingImpedance>(operation_) &&
      !std::holds_alternative<Idle>(operation_) &&
      !std::holds_alternative<RecoveryRequired>(operation_))
    {
      std::shared_ptr<CancelOperation> cancel;
      RequestRsiCancelHelper(cancel);
      operation_finished_cv_.wait_for(
        lock, kCancelTimeout, [&cancel] { return cancel->result.has_value(); });
    }
  }
  catch (const std::bad_alloc &)
  {
    std::fputs("MXA client shutdown: could not allocate a cancellation request\n", stderr);
  }
  catch (const std::system_error & error)
  {
    std::fprintf(
      stderr, "MXA client shutdown: cancellation synchronization failed: %s\n", error.what());
  }

  // Joined regardless of the cancel outcome; the receive timeout bounds the join
  stop_requested_ = true;
  try
  {
    keep_alive_thread_.join();
  }
  catch (const std::system_error & error)
  {
    std::fprintf(
      stderr, "MXA client shutdown: failed to join the keep-alive thread: %s\n", error.what());
    // The worker uses this client; destroying it without joining is unsafe.
    std::terminate();
  }
  if (axis_group_attached_)
  {
    axis_group_->Detach();
  }
}

Status Client::Setup()
{
  if (keep_alive_thread_.joinable())
  {
    return {ReturnCode::ERROR, "MXA client already set up"};
  }
  if (!axis_group_->IsValid())
  {
    return {ReturnCode::ERROR, "Invalid or already reserved mxA axis group"};
  }
  if (!axis_group_attached_)
  {
    if (!axis_group_->TryAttach())
    {
      return {ReturnCode::ERROR, "mxA axis group already has a client"};
    }
    axis_group_attached_ = true;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_brake_test_result_ = {};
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

  // Reset only this client's link state, retaining its order id counter.
  auto & group = KRC_AXISGROUPREFARR[axis_group_->Id()];
  const auto last_order_id = group.LASTORDERID;
  group = AXIS_GROUP_REF{};
  group.LASTORDERID = last_order_id;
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
  if (BrakeTestActive())
  {
    return {ReturnCode::ERROR, "Cannot start RSI while a brake test is pending or running"};
  }
  if (std::holds_alternative<ApplyingImpedance>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot start RSI while impedance setup is in progress"};
  }
  if (std::holds_alternative<Cancelling>(operation_))
  {
    return {ReturnCode::ERROR, "RSI program cancel still in progress"};
  }
  if (std::holds_alternative<RecoveryRequired>(operation_))
  {
    return {ReturnCode::ERROR, "MXA recovery required; retry cancellation first"};
  }
  if (std::holds_alternative<DispatcherStartup>(operation_))
  {
    return {ReturnCode::ERROR, "RSI program start already in progress"};
  }
  if (const auto * program = std::get_if<RsiProgram>(&operation_);
      program && program->phase != RsiProgram::Phase::COMPLETE)
  {
    return {ReturnCode::ERROR, "RSI program already active"};
  }

  operation_ = DispatcherStartup{RsiSettings{control_mode, cycle_time}};
  rsi_stop_required_ = true;

  return event_handler_set_
           ? Status{ReturnCode::OK, "RSI program start requested"}
           : Status{ReturnCode::WARN, "RSI program start requested, but no event handler set"};
}

Status Client::CancelRSI()
{
  std::shared_ptr<CancelOperation> operation;
  std::unique_lock<std::mutex> lock(state_mutex_);
  const auto request_status = RequestRsiCancelHelper(operation);
  if (request_status.return_code != ReturnCode::OK)
  {
    return request_status;
  }

  if (!operation_finished_cv_.wait_for(
        lock, kCancelTimeout, [&operation] { return operation->result.has_value(); }))
  {
    return {ReturnCode::TIMEOUT, "RSI program cancel timed out"};
  }
  if (operation->result->block_state != BLOCKSTATE::DONE)
  {
    const auto message = CancelFailureMessage(*operation->result);
    const auto code = operation->result->block_state == BLOCKSTATE::ERROR &&
                          operation->result->error_code == kCancellationTimeoutError
                        ? ReturnCode::TIMEOUT
                        : ReturnCode::ERROR;
    return {code, message.c_str()};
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
  if (BrakeTestActive())
  {
    return {ReturnCode::ERROR, "Cannot cancel RSI while a brake test is pending or running"};
  }
  if (std::holds_alternative<ApplyingImpedance>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot cancel RSI while impedance setup is in progress"};
  }
  if (const auto * cancelling = std::get_if<Cancelling>(&operation_))
  {
    operation = cancelling->operation;
    return {ReturnCode::OK, "RSI program cancel already requested"};
  }
  if (const auto * idle = std::get_if<Idle>(&operation_); idle && idle->completed_cancel)
  {
    operation = idle->completed_cancel;
    return {ReturnCode::OK, "RSI program cancel already requested"};
  }

  const auto * recovery = std::get_if<RecoveryRequired>(&operation_);
  BeginProgramCancellation(recovery && recovery->cancel_order_pending ? 0 : kRsiCancelHoldCycles);
  operation = std::get<Cancelling>(operation_).operation;
  return {ReturnCode::OK, "RSI program cancel requested"};
}

void Client::BeginProgramCancellation(int hold_cycles)
{
  auto cancel = std::make_shared<CancelOperation>();
  AbandonDispatcherStartup();
  operation_.emplace<Cancelling>(
    Cancelling{std::move(cancel), hold_cycles, std::chrono::steady_clock::now() + kCancelTimeout});
}

void Client::AbandonDispatcherStartup()
{
  if (const auto * startup = std::get_if<DispatcherStartup>(&operation_))
  {
    using Phase = DispatcherStartup::Phase;
    if (
      startup->phase == Phase::RESETTING_PROGRAM || startup->phase == Phase::WAITING_FOR_DISPATCHER)
    {
      reset_before_start_ = true;
    }
    abandon_dispatcher_start_ = true;
  }
}

bool Client::IsRsiCancelled() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto * idle = std::get_if<Idle>(&operation_);
  return idle && idle->completed_cancel;
}

bool Client::RsiStopRequired() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return rsi_stop_required_;
}

std::optional<BLOCKRESULT> Client::AdvanceCancellation(Cancelling & cancelling, bool connected)
{
  BLOCKRESULT result;
  bool cancel_order_pending = false;
  if (std::chrono::steady_clock::now() >= cancelling.deadline)
  {
    cancel_order_pending = mxa_wrapper_.cancelCommandPending();
    if (!cancel_order_pending)
    {
      mxa_wrapper_.stopCancel();
    }
    reset_before_start_ = true;
    result = BLOCKRESULT(kCancellationTimeoutError);
  }
  else
  {
    if (!connected)
    {
      return std::nullopt;
    }
    if (cancelling.hold_cycles > 0)
    {
      --cancelling.hold_cycles;
      return std::nullopt;
    }
    // The controller can cancel only after the RSI program has stopped.
    mxa_wrapper_.moveDisable();
    result = mxa_wrapper_.cancelProgram();
  }

  if (result.block_state == BLOCKSTATE::ACTIVE)
  {
    return std::nullopt;
  }

  auto cancel = cancelling.operation;
  cancel->result = result;
  if (result.block_state == BLOCKSTATE::DONE)
  {
    rsi_stop_required_ = false;
    operation_ = Idle{std::move(cancel)};
  }
  else
  {
    operation_ = RecoveryRequired{cancel_order_pending};
  }
  return result;
}

Status Client::SetImpedance(
  const std::vector<double> & stiffness, const std::vector<double> & damping)
{
  if (stiffness.size() != damping.size() || stiffness.empty() || stiffness.size() > 6)
  {
    return {ReturnCode::ERROR, "Stiffness and damping must have equal size (one to six axes)"};
  }

  std::unique_lock<std::mutex> lock(state_mutex_);
  if (std::holds_alternative<ApplyingImpedance>(operation_))
  {
    return {ReturnCode::ERROR, "Another impedance request is in progress"};
  }
  if (!std::holds_alternative<Idle>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot set impedance while the mxA client is not idle"};
  }
  if (!link_connected_ || stop_requested_)
  {
    return {ReturnCode::ERROR, "Cannot set impedance while mxA is disconnected"};
  }

  auto & request = operation_.emplace<ApplyingImpedance>(ApplyingImpedance{
    {stiffness.begin(), stiffness.end()}, {damping.begin(), damping.end()}, std::nullopt});
  // Keep the operation reserved until the caller consumes the result or the worker withdraws it.
  if (!operation_finished_cv_.wait_for(
        lock, kImpedanceTimeout, [&request] { return request.result.has_value(); }))
  {
    request.withdrawn = true;
    return {ReturnCode::TIMEOUT, "Timed out waiting for mxA impedance acknowledgement"};
  }
  const auto result = *request.result;
  operation_ = Idle{};
  return result;
}

bool Client::BrakeTestActive() const
{
  const auto * startup = std::get_if<DispatcherStartup>(&operation_);
  return std::holds_alternative<BrakeTesting>(operation_) ||
         (startup && startup->purpose == DispatcherStartup::Purpose::BRAKE_TEST);
}

void Client::TurnOnDrives() { drive_request_ = DriveRequest::ON; }

void Client::TurnOffDrives() { drive_request_ = DriveRequest::OFF; }

void Client::ApplyDriveRequest()
{
  switch (drive_request_.exchange(DriveRequest::NONE))
  {
    case DriveRequest::ON:
      mxa_wrapper_.drivesOn();
      break;
    case DriveRequest::OFF:
      mxa_wrapper_.drivesOff();
      break;
    case DriveRequest::NONE:
      break;
  }
}

Status Client::RequestBrakeTest()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (std::holds_alternative<ApplyingImpedance>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while impedance setup is in progress"};
  }
  if (std::holds_alternative<Cancelling>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while cancellation is pending"};
  }
  if (std::holds_alternative<RecoveryRequired>(operation_))
  {
    return {ReturnCode::ERROR, "MXA recovery required; retry cancellation first"};
  }
  if (BrakeTestActive())
  {
    return {ReturnCode::WARN, "Brake test already pending or running"};
  }
  if (!std::holds_alternative<Idle>(operation_))
  {
    return {ReturnCode::ERROR, "Cannot request a brake test while RSI is running"};
  }

  last_brake_test_result_ = {};
  operation_ = DispatcherStartup{};
  return {ReturnCode::OK, "Brake test requested"};
}

BrakeTestStatus Client::GetBrakeTestStatus() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (const auto * startup = std::get_if<DispatcherStartup>(&operation_);
      startup && startup->purpose == DispatcherStartup::Purpose::BRAKE_TEST)
  {
    return {startup->advanced ? BrakeTestState::PREPARING : BrakeTestState::REQUESTED, 0};
  }
  if (const auto * test = std::get_if<BrakeTesting>(&operation_))
  {
    return test->status;
  }
  return last_brake_test_result_;
}

void Client::ResetBrakeTestStatus()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  last_brake_test_result_ = {};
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
    ros_runtime_version_compatible_ = false;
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

    ros_runtime_version_compatible_ = true;
    return std::nullopt;
  }

  if (version_result.status.block_state == BLOCKSTATE::ERROR)
  {
    ros_runtime_version_checked_ = true;
    return version_result.status.error_code;
  }

  return std::nullopt;
}

void Client::AdvanceImpedance(ApplyingImpedance & impedance, bool connected)
{
  if (!connected || impedance.withdrawn)
  {
    if (mxa_wrapper_.resetImpedanceCommand() && !connected)
    {
      // The disconnected path would otherwise resend the last buffered command.
      mxa_wrapper_.setmxAInput(write_buffer_);
    }
    if (impedance.withdrawn)
    {
      operation_ = Idle{};
      return;
    }
    if (!impedance.result)
    {
      impedance.result.emplace(ReturnCode::TIMEOUT, "Lost mxA connection while setting impedance");
      operation_finished_cv_.notify_all();
    }
    return;
  }

  if (impedance.result)
  {
    return;
  }
  const auto result = mxa_wrapper_.setImpedance(
    impedance.stiffness.data(), impedance.damping.data(),
    static_cast<int>(impedance.stiffness.size()));
  if (result.block_state == BLOCKSTATE::DONE)
  {
    impedance.result.emplace(ReturnCode::OK, "Impedance set");
  }
  else if (result.block_state == BLOCKSTATE::ERROR)
  {
    const auto message =
      "mxA impedance TechFunction 4 failed with ID: " + std::to_string(result.error_code);
    impedance.result.emplace(ReturnCode::ERROR, message.c_str());
  }
  if (impedance.result)
  {
    operation_finished_cv_.notify_all();
  }
}

void Client::StartKeepAliveThread()
{
  keep_alive_thread_ = std::thread(
    [this]
    {
      int tick = 1;
      bool connected = false;
      std::optional<StatusUpdate> last_dispatched_status;
      while (!stop_requested_)
      {
        if (ReceiveTelegram(tick, connected))
        {
          mxa_wrapper_.getmxAOutput(read_buffer_);
          ApplyDriveRequest();
          ProcessMxaCycle();

          // Reset initial error messages
          if (tick <= kInitTimeoutTicks + 1)
          {
            mxa_wrapper_.resetErrors();
          }

          AdvanceOperation();
          DispatchStatusUpdate(last_dispatched_status);

          mxa_wrapper_.setmxAInput(write_buffer_);
        }
        else if (!connected)
        {
          last_dispatched_status.reset();
          AdvanceOperation(false);
        }
        SendTelegram();

        // Count ticks until needed
        if (tick <= kInitTimeoutTicks + 1)
        {
          tick++;
        }
      }

      AdvanceOperation(false);
    });
}

bool Client::ReceiveTelegram(int tick, bool & connected)
{
  using Clock = std::chrono::steady_clock;
  using Subscriber = os::core::udp::communication::Subscriber;
  const auto deadline = Clock::now() + kUDPTimeoutMs;
  auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(kUDPTimeoutMs);
  while (remaining.count() > 0 &&
         udp_subscriber_->WaitForAndReceive(remaining) == Subscriber::ErrorCode::kSuccess)
  {
    const auto [data, size] = udp_subscriber_->GetMessage();
    if (size >= kMXAMinTelegramSize && size <= sizeof(read_buffer_))
    {
      std::memset(read_buffer_, 0, sizeof(read_buffer_));
      std::memcpy(read_buffer_, data, size);
      if (status_update_handler_ != nullptr)
      {
        status_update_handler_->OnTelegramReceived();
      }
      connected = true;
      return true;
    }
    remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now());
  }
  if (tick > kInitTimeoutTicks && connected)
  {
    // Ignore timeouts during the first ticks, when they are expected.
    reset_before_start_ = true;
    connected = false;
    ros_runtime_version_checked_ = false;
    ros_runtime_version_compatible_ = false;
    if (connected_notification_sent_.exchange(false) && event_handler_extension_)
    {
      event_handler_extension_->OnDisconnected();
    }
    event_handler_->OnError("Keep-alive thread: timed out waiting for a valid mxA telegram");
  }
  return false;
}

void Client::SendTelegram()
{
  using Publisher = os::core::udp::communication::Publisher;
  if (udp_publisher_->Send(write_buffer_, kMXABufferSize) != Publisher::ErrorCode::kSuccess)
  {
    event_handler_->OnError("Keep-alive thread: failed to send mxA telegram");
  }
}

void Client::ProcessMxaCycle()
{
  int error_code = mxa_wrapper_.mxACycle();
  mxAWrapper::VersionResult version_result;
  if (const auto version_error_code = CheckRosRuntimeVersion(version_result);
      version_error_code.has_value())
  {
    error_code = *version_error_code;
  }

  if (ros_runtime_version_compatible_ && event_handler_extension_ && !connected_notification_sent_)
  {
    event_handler_extension_->OnConnected(
      InitializationData(mxa_wrapper_.getNumAxes(), mxa_wrapper_.getNumExtAxes()));
    connected_notification_sent_ = true;
  }
  else if (!mxa_wrapper_.isInitialized())
  {
    connected_notification_sent_ = false;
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

void Client::AdvanceBrakeTest(BrakeTesting & test)
{
  if (test.status.state == BrakeTestState::PREPARING)
  {
    if (!mxa_wrapper_.isServerActive())
    {
      if (++test.inactive_dispatcher_cycles >= kDispatcherFreeTimeoutCycles)
      {
        FinishBrakeTest({BrakeTestState::ERROR, kBrakeTestDispatcherInactiveError});
      }
      return;
    }
    test.inactive_dispatcher_cycles = 0;
    const auto result = mxa_wrapper_.prepareBrakeTest();
    if (result.block_state == BLOCKSTATE::ERROR)
    {
      FinishBrakeTest({BrakeTestState::ERROR, result.error_code});
    }
    else if (result.block_state == BLOCKSTATE::DONE)
    {
      test.status.state = BrakeTestState::RUNNING;
    }
    return;
  }

  const auto result = mxa_wrapper_.processBrakeTest();
  if (IsFinished(result.state))
  {
    FinishBrakeTest(result);
  }
  else
  {
    test.status = result;
  }
}

void Client::FinishBrakeTest(BrakeTestStatus status)
{
  mxa_wrapper_.moveDisableAndDrivesOff();
  // The keep-alive loop sends the disabled outputs before the next operation cycle.
  BeginProgramCancellation(0);
  last_brake_test_result_ = status;
}

void Client::DispatchStatusUpdate(std::optional<StatusUpdate> & last_dispatched_status)
{
  if (status_update_handler_ == nullptr)
  {
    return;
  }

  StatusUpdate status_update{};
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    RsiSettings settings;
    if (const auto * startup = std::get_if<DispatcherStartup>(&operation_);
        startup && startup->rsi_settings)
    {
      settings = *startup->rsi_settings;
    }
    else if (const auto * program = std::get_if<RsiProgram>(&operation_))
    {
      settings = program->settings;
    }
    status_update.control_mode_ = settings.control_mode;
    status_update.cycle_time_ = settings.cycle_time;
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
  if (!last_dispatched_status || status_update != *last_dispatched_status)
  {
    status_update_handler_->OnStatusUpdateReceived(status_update);
    last_dispatched_status = status_update;
  }
}

void Client::AdvanceOperation(bool connected)
{
  OperationUpdate update;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    link_connected_ = connected;
    if (connected && abandon_dispatcher_start_)
    {
      mxa_wrapper_.stopAutoStart();
      if (!mxa_wrapper_.cancelOwnsCommandSlot())
      {
        mxa_wrapper_.stopCancel();
      }
      abandon_dispatcher_start_ = false;
    }

    update = std::visit(
      [this, connected](auto & state) -> OperationUpdate
      {
        using State = std::decay_t<decltype(state)>;
        OperationUpdate result;
        if constexpr (std::is_same_v<State, Cancelling>)
        {
          result.cancel_result = AdvanceCancellation(state, connected);
        }
        else if constexpr (std::is_same_v<State, ApplyingImpedance>)
        {
          AdvanceImpedance(state, connected);
        }
        else if (!connected)
        {
          return result;
        }
        else if constexpr (std::is_same_v<State, DispatcherStartup>)
        {
          return AdvanceStartupOperation(state);
        }
        else if constexpr (std::is_same_v<State, RsiProgram>)
        {
          return AdvanceRsiProgram(state);
        }
        else if constexpr (std::is_same_v<State, BrakeTesting>)
        {
          AdvanceBrakeTest(state);
        }
        return result;
      },
      operation_);
  }
  if (update.cancel_result)
  {
    operation_finished_cv_.notify_all();
    if (update.cancel_result->block_state != BLOCKSTATE::DONE)
    {
      event_handler_->OnError(CancelFailureMessage(*update.cancel_result));
    }
  }
  if (update.startup_error)
  {
    event_handler_->OnError(update.startup_error);
  }
  if (update.sampling_started)
  {
    event_handler_->OnSampling();
  }
  if (!update.rsi_error.empty())
  {
    event_handler_->OnError(update.rsi_error);
  }
  else if (update.rsi_stopped)
  {
    event_handler_->OnStopped("RSI program stopped");
  }
}

Client::OperationUpdate Client::AdvanceStartupOperation(DispatcherStartup & startup)
{
  OperationUpdate update;
  const auto settings = startup.rsi_settings;
  const bool brake_test = startup.purpose == DispatcherStartup::Purpose::BRAKE_TEST;
  const auto result = AdvanceDispatcherStartup(startup);
  if (brake_test && result.block_state == BLOCKSTATE::ERROR)
  {
    FinishBrakeTest({BrakeTestState::ERROR, result.error_code});
    return update;
  }
  if (
    result.block_state == BLOCKSTATE::ERROR && (result.error_code == kDispatcherStillActiveError ||
                                                result.error_code == kCommandSlotOccupiedError))
  {
    operation_ = RecoveryRequired{mxa_wrapper_.cancelCommandPending()};
    update.startup_error = result.error_code == kCommandSlotOccupiedError
                             ? "MXA startup timed out waiting for the command slot to clear"
                             : "MXA startup timed out waiting for the old dispatcher to stop";
    return update;
  }

  const bool first_brake_cycle = brake_test && !startup.advanced;
  startup.advanced = true;
  if (result.block_state != BLOCKSTATE::DONE)
  {
    return update;
  }

  // New rising edge for the start command, the flag may be left set by a cancel.
  if (!brake_test)
  {
    mxa_wrapper_.resetRSI();
    auto & program = operation_.emplace<RsiProgram>(RsiProgram{settings.value()});
    return AdvanceRsiProgram(program);
  }

  auto & test = operation_.emplace<BrakeTesting>();
  if (!first_brake_cycle)
  {
    AdvanceBrakeTest(test);
  }
  return update;
}

Client::OperationUpdate Client::AdvanceRsiProgram(RsiProgram & program)
{
  using Phase = RsiProgram::Phase;
  OperationUpdate update;
  if (!mxa_wrapper_.isServerActive() || program.phase == Phase::COMPLETE)
  {
    return update;
  }
  const auto control_mode = static_cast<int>(program.settings.control_mode);
  const auto cycle_time = static_cast<int>(program.settings.cycle_time);
  const auto result = mxa_wrapper_.processRSI(control_mode, cycle_time);
  if (result.block_state == BLOCKSTATE::ACTIVE && program.phase == Phase::STARTING)
  {
    program.phase = Phase::SAMPLING;
    update.sampling_started = true;
  }
  else if (
    result.block_state == BLOCKSTATE::DONE || result.block_state == BLOCKSTATE::ABORTED ||
    result.block_state == BLOCKSTATE::ERROR)
  {
    program.phase = Phase::COMPLETE;
    update.rsi_stopped = result.block_state == BLOCKSTATE::ABORTED;
    if (result.block_state == BLOCKSTATE::ERROR)
    {
      update.rsi_error =
        "mxA RSI TechFunction 2 failed with ID: " + std::to_string(result.error_code) +
        " (Int1=" + std::to_string(control_mode) + ", Int2=" + std::to_string(cycle_time) + ")";
    }
  }
  return update;
}

BLOCKRESULT Client::AdvanceDispatcherStartup(DispatcherStartup & startup)
{
  const auto reset = ResetProgramBeforeStart(startup);
  if (reset.block_state != BLOCKSTATE::DONE)
  {
    return reset;
  }
  const auto result = mxa_wrapper_.startMxAServer();
  if (result.block_state != BLOCKSTATE::DONE)
  {
    // A stalled stop-message confirm may need one program reset to clear a latched stop.
    if (!mxa_wrapper_.autoStartConfirmingStopMessage())
    {
      startup.stop_message_cycles = 0;
    }
    else if (
      ++startup.stop_message_cycles >= kStopMessageConfirmCycles &&
      !startup.stop_message_reset_used)
    {
      startup.stop_message_reset_used = true;
      reset_before_start_ = true;
      startup.phase = DispatcherStartup::Phase::REQUESTED;
    }
  }
  return result;
}

BLOCKRESULT Client::ResetProgramBeforeStart(DispatcherStartup & startup)
{
  using Phase = DispatcherStartup::Phase;
  if (
    (startup.phase == Phase::STARTING || startup.phase == Phase::WAITING_FOR_DISPATCHER) &&
    reset_before_start_)
  {
    startup.phase = Phase::REQUESTED;
  }
  if (startup.phase == Phase::REQUESTED)
  {
    if (!reset_before_start_)
    {
      startup.phase = Phase::STARTING;
      return BLOCKRESULT(BLOCKSTATE::DONE);
    }
    if (!mxa_wrapper_.isInitialized())
    {
      return {};
    }
    reset_before_start_ = false;
    mxa_wrapper_.stopAutoStart();
    startup.pre_start_cycles = 0;
    startup.phase = Phase::RESETTING_PROGRAM;
  }

  if (startup.phase == Phase::RESETTING_PROGRAM)
  {
    mxa_wrapper_.moveDisable();
    const auto result = mxa_wrapper_.cancelProgram();
    const bool cancel_active = result.block_state == BLOCKSTATE::ACTIVE;
    startup.pre_start_cycles += cancel_active ? 1 : 0;
    // An error ends the cancel too: the start below still gets its chance
    if (cancel_active && startup.pre_start_cycles < kPreStartCancelTimeoutCycles)
    {
      return {};
    }
    if (cancel_active && !mxa_wrapper_.cancelOwnsCommandSlot())
    {
      mxa_wrapper_.stopCancel();
    }
    startup.pre_start_cycles = 0;
    startup.phase = Phase::WAITING_FOR_DISPATCHER;
    return {};
  }

  if (startup.phase == Phase::WAITING_FOR_DISPATCHER)
  {
    if (mxa_wrapper_.cancelCommandPending())
    {
      // Consume a late echo without publishing again if the slot was already released.
      if (mxa_wrapper_.cancelOwnsCommandSlot())
      {
        mxa_wrapper_.cancelProgram();
      }
      else
      {
        mxa_wrapper_.stopCancel();
      }
    }
    // Wait for the old dispatcher to stop and for the controller to release its command slot.
    const bool server_active = mxa_wrapper_.isServerActive();
    const bool command_pending = mxa_wrapper_.commandSlotOccupied();
    const bool dispatcher_busy = server_active || command_pending;
    if (dispatcher_busy)
    {
      ++startup.pre_start_cycles;
      if (startup.pre_start_cycles < kDispatcherFreeTimeoutCycles)
      {
        return {};
      }
    }
    if (dispatcher_busy)
    {
      reset_before_start_ = true;
      return BLOCKRESULT(command_pending ? kCommandSlotOccupiedError : kDispatcherStillActiveError);
    }
    startup.stop_message_cycles = 0;
    startup.phase = Phase::STARTING;
  }
  return BLOCKRESULT(BLOCKSTATE::DONE);
}
}  // namespace kuka::external::control::kss::mxa
