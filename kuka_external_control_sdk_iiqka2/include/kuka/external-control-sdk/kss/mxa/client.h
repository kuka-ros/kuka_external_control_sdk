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

#ifndef KUKA__EXTERNAL_CONTROL_SDK__KSS__MXA__CLIENT_H_
#define KUKA__EXTERNAL_CONTROL_SDK__KSS__MXA__CLIENT_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "kuka/external-control-sdk/common/irobot.h"
#include "kuka/external-control-sdk/kss/configuration.h"
#include "kuka/external-control-sdk/kss/initialization_data.h"
#include "kuka/external-control-sdk/kss/mxa/mxa_wrapper.h"
#include "kuka/external-control-sdk/kss/status_update.h"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/publisher.h"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/subscriber.h"

namespace kuka::external::control::kss::mxa
{

// Class for communicating with the KRC via MXA. The mxA blocks keep their link
// state in one process-wide axis group array, so only one Client may be set up
// in a process at a time; Setup refuses a second one
class Client
{
public:
  Client(const std::string & controller_ip, int client_port);

  ~Client();

  // Initiates MXA connection and starts keep-alive thread
  Status Setup();

  // Starts RSI unless a brake test or its cleanup cancellation is pending.
  Status StartRSI(ControlMode control_mode, CycleTime cycle_time);

  // Waits up to one second; returns ERROR if the controller rejects cancellation.
  Status CancelRSI();

  // Starts cancellation on the keep-alive thread and returns at once. Poll
  // IsRsiCancelled; terminal errors are reported through EventHandler::OnError.
  // Retry cancellation or call ResetRSI after handling an error.
  Status RequestRsiCancel();

  // True once the requested cancel is done and the client is reset
  bool IsRsiCancelled() const;

  // Reset class to be able to start RSI again
  void ResetRSI();

  // Turn on drives
  void TurnOnDrives();

  // Turn off drives
  void TurnOffDrives();

  // Registers an event handler
  Status RegisterEventHandler(std::unique_ptr<EventHandler> && event_handler);

  Status RegisterEventHandlerExtension(std::unique_ptr<IEventHandlerExtension> && extension);

  Status RegisterStatusUpdateHandler(std::unique_ptr<IStatusUpdateHandler> && handler);

  // Dispatcher startup failures end the attempt with ERROR and its error code.
  // Startup is not retried automatically; no new start is accepted while cleanup is pending.
  Status RequestBrakeTest();

  // Clear a finished brake-test status, including a startup error.
  void ResetBrakeTestStatus();

  BrakeTestStatus GetBrakeTestStatus() const;

private:
  struct CancelOperation
  {
    bool finished = false;
    bool succeeded = false;
    int error_code = 0;
  };

  // Start keep-alive thread
  void StartKeepAliveThread();

  bool ReceiveTelegram(int tick, bool connected);

  void ProcessMxaCycle(mxAWrapper::VersionResult & version_result);

  void ReportMxaError(int error_code, int runtime_major_version);

  void HandleBrakeTest();

  void DispatchStatusUpdate(StatusUpdate & previous_status, bool & status_dispatched);

  // One keep-alive cycle of the dispatcher start and the RSI start command
  void HandleRsiStart();

  // Cancels the robot program before a dispatcher start when one is due.
  // Returns true once the dispatcher start may run
  bool ResetProgramBeforeStart();

  // One keep-alive cycle of a requested cancel
  void HandleRsiCancel();

  Status RequestRsiCancelHelper(std::shared_ptr<CancelOperation> & operation);

  // These state transitions require state_mutex_.
  void RequestDispatcherStart();
  void AbandonDispatcherStart();
  void BeginRsiCancel(int hold_cycles);
  void FinishBrakeTest(BrakeTestStatus status);

  std::optional<int> CheckRosRuntimeVersion(mxAWrapper::VersionResult & version_result);

  // UDP communication
  std::unique_ptr<os::core::udp::communication::Publisher> udp_publisher_;
  std::unique_ptr<os::core::udp::communication::Subscriber> udp_subscriber_;
  static constexpr int kMXAServerPort =
    1336;  // Port on which the controller listens for MXA messages
  static constexpr int kMXAClientSendPort = 1335;  // Port from which the client sends MXA messages
  static constexpr int kInitTimeoutTicks = 4;
  static constexpr std::chrono::milliseconds kUDPTimeoutMs{100};

  // ROS runtime version compatibility check
  static constexpr int kRosRuntimeVersionMajor = 1;
  static constexpr int kRosRuntimeVersionMinor = 0;
  static constexpr int kRosRuntimeVersionRevision = 0;
  bool ros_runtime_version_checked_ = false;

  // Event handling
  std::mutex event_handler_mutex_;
  std::unique_ptr<EventHandler> event_handler_;
  bool event_handler_set_ = false;

  // Keep-alive thread
  std::thread keep_alive_thread_;
  std::atomic<bool> stop_requested_{false};

  // MXA communication
  //------------------------------

  // Byte arrays for the communication
  static constexpr int kMXABufferSize = 256;
  PLCIEC::BYTE read_buffer_[kMXABufferSize];
  PLCIEC::BYTE write_buffer_[kMXABufferSize];

  mxAWrapper mxa_wrapper_;

  // A $CORRECTION stop is cleared only by a program reset, so the dispatcher
  // start cancels the program first after a new or a lost link
  std::atomic<bool> reset_before_start_{false};
  enum class DispatcherState
  {
    IDLE,
    REQUESTED,
    RESETTING_PROGRAM,
    WAITING_FOR_DISPATCHER,
    STARTING
  };
  enum class RsiState
  {
    IDLE,
    STARTING,
    SAMPLING,
    COMPLETE,
    STOPPING
  };
  enum class CancelState
  {
    IDLE,
    HOLDING,
    CANCELLING,
    COMPLETE,
    FAILED
  };
  // These states and their counters are shared by API callers and the keep-alive thread.
  mutable std::mutex state_mutex_;
  DispatcherState dispatcher_state_ = DispatcherState::IDLE;
  RsiState rsi_state_ = RsiState::IDLE;
  CancelState cancel_state_ = CancelState::IDLE;
  BrakeTestStatus brake_test_status_{};
  int pre_start_cycles_ = 0;
  // Above the longest cancel seen on hardware
  static constexpr int kPreStartCancelTimeoutCycles = 125;
  static constexpr int kDispatcherFreeTimeoutCycles = 125;
  // Above a healthy confirm; a needless reset still fits the driver's first-read bound
  static constexpr int kStopMessageConfirmCycles = 125;
  int stop_message_cycles_ = 0;
  bool stop_message_reset_used_ = false;
  std::atomic<bool> connected_notification_sent_{false};

  // Let the RSI program end before the interpreter is stopped, about 50 ms
  static constexpr int kRsiCancelHoldCycles = 12;
  int rsi_cancel_hold_cycles_ = 0;
  std::condition_variable cancel_finished_cv_;
  std::shared_ptr<CancelOperation> cancel_operation_;
  // Upper bound on the destructor's cancel wait, so a down mxA link cannot
  // block destruction forever
  static constexpr std::chrono::milliseconds kCancelTimeout{1000};

  std::unique_ptr<IEventHandlerExtension> event_handler_extension_;

  std::unique_ptr<IStatusUpdateHandler> status_update_handler_;

  CycleTime cycle_time_ = CycleTime::UNSPECIFIED;
  ControlMode control_mode_ = ControlMode::UNSPECIFIED;

  int active_error_code_ = 0;

  static constexpr std::size_t kMxaTechFunctionParamSize = 41;
};

}  // namespace kuka::external::control::kss::mxa

#endif  // KUKA__EXTERNAL_CONTROL_SDK__KSS__MXA__CLIENT_H_
