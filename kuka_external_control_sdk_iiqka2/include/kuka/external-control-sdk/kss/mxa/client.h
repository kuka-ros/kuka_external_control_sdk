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
#include <variant>
#include <vector>

#include "kuka/external-control-sdk/common/irobot.h"
#include "kuka/external-control-sdk/kss/configuration.h"
#include "kuka/external-control-sdk/kss/initialization_data.h"
#include "kuka/external-control-sdk/kss/mxa/mxa_wrapper.h"
#include "kuka/external-control-sdk/kss/status_update.h"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/publisher.h"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/subscriber.h"

namespace kuka::external::control::kss::mxa
{

class AxisGroupReservation
{
public:
  explicit AxisGroupReservation(int id);
  ~AxisGroupReservation();
  AxisGroupReservation(const AxisGroupReservation &) = delete;
  AxisGroupReservation & operator=(const AxisGroupReservation &) = delete;

  bool IsValid() const { return reserved_; }
  int Id() const { return id_; }
  // Only a client that successfully attached may detach, after its worker has stopped.
  [[nodiscard]] bool TryAttach();
  void Detach();

private:
  int id_;
  bool reserved_ = false;
  std::atomic<bool> attached_{false};
};

// Class for communicating with the KRC via MXA.
class Client
{
public:
  Client(const std::string & controller_ip, int client_port);
  Client(
    const std::string & controller_ip, int client_port,
    std::shared_ptr<AxisGroupReservation> axis_group);
  Client(
    const std::string & controller_ip, int client_port,
    std::shared_ptr<AxisGroupReservation> axis_group, uint16_t client_send_port);

  ~Client();

  // Initiates MXA connection and starts keep-alive thread
  Status Setup();

  // Starts RSI unless another start, active RSI program, or conflicting operation is pending.
  Status StartRSI(ControlMode control_mode, CycleTime cycle_time);

  // Waits up to one second; returns ERROR if the controller rejects cancellation.
  Status CancelRSI();

  // Starts cancellation on the keep-alive thread and returns at once. Poll
  // IsRsiCancelled; terminal errors are reported through EventHandler::OnError.
  // Retry cancellation after handling an error.
  Status RequestRsiCancel();

  // True once the requested cancel is done and the client is reset
  bool IsRsiCancelled() const;

  // True if the robot interface still needs to send an RSI stop and cancel.
  bool RsiStopRequired() const;

  // Sends per-axis impedance to the KRC while the mxA client is connected and idle.
  Status SetImpedance(const std::vector<double> & stiffness, const std::vector<double> & damping);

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
    std::optional<BLOCKRESULT> result;
  };

  struct Idle
  {
    std::shared_ptr<CancelOperation> completed_cancel;
  };
  struct RsiSettings
  {
    ControlMode control_mode = ControlMode::UNSPECIFIED;
    CycleTime cycle_time = CycleTime::UNSPECIFIED;
  };
  struct DispatcherStartup
  {
    enum class Purpose
    {
      RSI,
      BRAKE_TEST
    };

    enum class Phase
    {
      REQUESTED,
      RESETTING_PROGRAM,
      WAITING_FOR_DISPATCHER,
      STARTING
    };

    DispatcherStartup() : purpose(Purpose::BRAKE_TEST) {}
    explicit DispatcherStartup(RsiSettings settings) : purpose(Purpose::RSI), rsi_settings(settings)
    {
    }

    Purpose purpose = Purpose::BRAKE_TEST;
    std::optional<RsiSettings> rsi_settings;
    Phase phase = Phase::REQUESTED;
    int pre_start_cycles = 0;
    int stop_message_cycles = 0;
    bool stop_message_reset_used = false;
    bool advanced = false;
  };
  struct RsiProgram
  {
    enum class Phase
    {
      STARTING,
      SAMPLING,
      COMPLETE
    };
    RsiSettings settings;
    Phase phase = Phase::STARTING;
  };
  struct ApplyingImpedance
  {
    std::vector<float> stiffness;
    std::vector<float> damping;
    std::optional<Status> result;
    bool withdrawn = false;
  };
  struct BrakeTesting
  {
    BrakeTestStatus status{BrakeTestState::PREPARING, 0};
    int inactive_dispatcher_cycles = 0;
  };
  struct Cancelling
  {
    std::shared_ptr<CancelOperation> operation;
    int hold_cycles;
    std::chrono::steady_clock::time_point deadline;
  };
  // A distinct variant alternative for operations that failed and require explicit recovery.
  struct RecoveryRequired
  {
    bool cancel_order_pending = false;
  };
  using Operation = std::variant<
    Idle, ApplyingImpedance, DispatcherStartup, RsiProgram, BrakeTesting, Cancelling,
    RecoveryRequired>;

  struct OperationUpdate
  {
    bool sampling_started = false;
    const char * startup_error = nullptr;
    bool rsi_stopped = false;
    std::string rsi_error;
    std::optional<BLOCKRESULT> cancel_result;
  };

  // Start keep-alive thread
  void StartKeepAliveThread();

  bool ReceiveTelegram(int tick, bool & connected);
  void SendTelegram();
  void ApplyDriveRequest();

  void ProcessMxaCycle();

  void ReportMxaError(int error_code, int runtime_major_version);

  void DispatchStatusUpdate(std::optional<StatusUpdate> & last_dispatched_status);

  void AdvanceOperation(bool connected = true);

  // These state transitions require state_mutex_.
  OperationUpdate AdvanceStartupOperation(DispatcherStartup & startup);
  BLOCKRESULT AdvanceDispatcherStartup(DispatcherStartup & startup);
  BLOCKRESULT ResetProgramBeforeStart(DispatcherStartup & startup);
  void AbandonDispatcherStartup();
  void AdvanceImpedance(ApplyingImpedance & impedance, bool connected);
  OperationUpdate AdvanceRsiProgram(RsiProgram & program);
  void AdvanceBrakeTest(BrakeTesting & test);
  std::optional<BLOCKRESULT> AdvanceCancellation(Cancelling & cancelling, bool connected);
  void FinishBrakeTest(BrakeTestStatus status);
  void BeginProgramCancellation(int hold_cycles);
  Status RequestRsiCancelHelper(std::shared_ptr<CancelOperation> & operation);
  bool BrakeTestActive() const;

  std::optional<int> CheckRosRuntimeVersion(mxAWrapper::VersionResult & version_result);

  // UDP communication
  std::unique_ptr<os::core::udp::communication::Publisher> udp_publisher_;
  std::unique_ptr<os::core::udp::communication::Subscriber> udp_subscriber_;
  static constexpr int kMXAServerPort =
    1336;  // Port on which the controller listens for MXA messages
  static constexpr int kInitTimeoutTicks = 4;
  static constexpr std::chrono::milliseconds kUDPTimeoutMs{100};

  // ROS runtime version compatibility check
  static constexpr int kRosRuntimeVersionMajor = 1;
  static constexpr int kRosRuntimeVersionMinor = 0;
  static constexpr int kRosRuntimeVersionRevision = 0;
  bool ros_runtime_version_checked_ = false;
  bool ros_runtime_version_compatible_ = false;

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
  // Controller telegrams contain 254 bytes; some peers pad them to 256.
  static constexpr int kMXAMinTelegramSize = 254;
  static constexpr int kMXABufferSize = 256;
  PLCIEC::BYTE read_buffer_[kMXABufferSize];
  PLCIEC::BYTE write_buffer_[kMXABufferSize];

  std::shared_ptr<AxisGroupReservation> axis_group_;
  mxAWrapper mxa_wrapper_;
  bool axis_group_attached_ = false;
  enum class DriveRequest
  {
    NONE,
    ON,
    OFF
  };
  std::atomic<DriveRequest> drive_request_{DriveRequest::NONE};

  // A $CORRECTION stop is cleared only by a program reset, so the dispatcher
  // start cancels the program first after a new or a lost link
  std::atomic<bool> reset_before_start_{false};
  // Shared by API callers and the keep-alive thread.
  mutable std::mutex state_mutex_;
  Operation operation_{Idle{}};
  bool rsi_stop_required_ = false;
  bool link_connected_ = false;
  BrakeTestStatus last_brake_test_result_{};
  bool abandon_dispatcher_start_ = false;
  // Above the longest cancel seen on hardware
  static constexpr int kPreStartCancelTimeoutCycles = 125;
  static constexpr int kDispatcherFreeTimeoutCycles = 125;
  static constexpr int kDispatcherStillActiveError = -1;
  static constexpr int kCommandSlotOccupiedError = -2;
  static constexpr int kBrakeTestDispatcherInactiveError = -4;
  // Above a healthy confirm; a needless reset still fits the driver's first-read bound
  static constexpr int kStopMessageConfirmCycles = 125;
  std::atomic<bool> connected_notification_sent_{false};

  // Let the RSI program end before the interpreter is stopped, about 50 ms
  static constexpr int kRsiCancelHoldCycles = 12;
  // Bounds blocking operations and wakes their callers.
  std::condition_variable operation_finished_cv_;
  static constexpr std::chrono::milliseconds kCancelTimeout{1000};

  static constexpr std::chrono::seconds kImpedanceTimeout{2};

  std::unique_ptr<IEventHandlerExtension> event_handler_extension_;

  std::unique_ptr<IStatusUpdateHandler> status_update_handler_;

  int active_error_code_ = 0;

  static constexpr std::size_t kMxaTechFunctionParamSize = 41;
};

}  // namespace kuka::external::control::kss::mxa

#endif  // KUKA__EXTERNAL_CONTROL_SDK__KSS__MXA__CLIENT_H_
