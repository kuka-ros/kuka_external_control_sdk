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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#define private public
#include "kuka/external-control-sdk/kss/mxa/client.h"
#undef private
#include "kuka/external-control-sdk/kss/rsi/endpoint.h"
#include "kuka/external-control-sdk/kss/rsi/robot_interface.h"

using kuka::external::control::ControlMode;
using kuka::external::control::EventHandler;
using kuka::external::control::ReturnCode;
using kuka::external::control::kss::BrakeTestState;
using kuka::external::control::kss::CycleTime;
using kuka::external::control::kss::mxa::BLOCKSTATE;
using kuka::external::control::kss::mxa::Client;
using kuka::external::control::kss::mxa::mxAWrapper;

namespace
{

// Binds an ephemeral UDP port and hands it back, so parallel test binaries
// cannot collide on a fixed port
int GetEphemeralUdpPort()
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = 0;
  bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  socklen_t len = sizeof(addr);
  getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
  int port = ntohs(addr.sin_port);
  close(fd);
  return port;
}

class RecordingEventHandler : public EventHandler
{
public:
  void OnSampling() override { sampling_count++; }
  void OnStopped(const std::string &) override { stopped_count++; }
  void OnError(const std::string & reason) override { errors.push_back(reason); }

  int sampling_count = 0;
  int stopped_count = 0;
  std::vector<std::string> errors;
};

class RecordingStatusHandler : public kuka::external::control::kss::IStatusUpdateHandler
{
public:
  void OnStatusUpdateReceived(const kuka::external::control::kss::StatusUpdate & update) override
  {
    updates.push_back(update);
  }

  std::vector<kuka::external::control::kss::StatusUpdate> updates;
};

// Drives the mxA function blocks through the shared axis group state, the way
// the controller would, without a KRC
class MxaRsiStart : public ::testing::Test
{
protected:
  static constexpr int kAxisGroup = 1;
  static constexpr int kTechFunctionCmdId = 35;
  static constexpr int kTechFunctionStart = 2;
  static constexpr int kTechFunctionCancel = 3;
  static constexpr int kTechFunctionImpedance = 4;
  static constexpr int kOrderStateDone = 6;
  static constexpr int kOrderStateAborted = 8;

  void SetUp() override
  {
    auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
    group = AXIS_GROUP_REF{};
    group.INITIALIZED = true;
    group.ONLINE = true;
    group.READDONE = true;
    group.READAXISGROUPINIT = true;
    group.AUTEXTSTATE.EXT = true;
    group.AUTEXTSTATE.ALARM_STOP = true;
    group.AUTEXTSTATE.USER_SAFE = true;
    group.AUTEXTSTATE.PERI_RDY = true;
    group.AUTEXTSTATE.PRO_ACT = true;

    auto handler = std::make_unique<RecordingEventHandler>();
    handler_ = handler.get();
    client_.RegisterEventHandler(std::move(handler));
  }

  void StartRsi() { client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS); }

  bool CancelPending()
  {
    std::lock_guard<std::mutex> lock(client_.state_mutex_);
    return std::holds_alternative<Client::Cancelling>(client_.operation_);
  }

  std::future<kuka::external::control::Status> RequestImpedance()
  {
    return std::async(std::launch::async, [this] { return client_.SetImpedance({20.0}, {0.5}); });
  }

  bool WaitForImpedanceRequest()
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    do
    {
      {
        std::lock_guard<std::mutex> lock(client_.state_mutex_);
        if (std::holds_alternative<Client::ApplyingImpedance>(client_.operation_))
        {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  // One keep-alive cycle, with the KRC echoing every new command
  void Cycle()
  {
    auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
    if (group.COMMAND.ORDERID == group.CMDSTATE.ORDERIDRET)
    {
      group.COMMAND.ORDERID = 0;
      group.COMMAND.COMMANDID = 0;
    }
    client_.mxa_wrapper_.mxa_aut_ext_.OnCycle();
    client_.AdvanceOperation();

    if (group.COMMAND.ORDERID != 0 && group.COMMAND.ORDERID != last_seen_order_)
    {
      EXPECT_EQ(group.COMMAND.COMMANDID, kTechFunctionCmdId);
      if (group.COMMAND.CMDPARINT[41] == kTechFunctionCancel)
      {
        cancels_.push_back(group.COMMAND.ORDERID);
      }
      else if (group.COMMAND.CMDPARINT[41] == kTechFunctionImpedance)
      {
        impedance_orders_.push_back(group.COMMAND.ORDERID);
      }
      else
      {
        EXPECT_EQ(group.COMMAND.CMDPARINT[41], kTechFunctionStart);
        issued_.push_back(group.COMMAND.ORDERID);
      }
      last_seen_order_ = group.COMMAND.ORDERID;
    }
    if (acknowledge_commands_ && group.COMMAND.ORDERID != 0)
    {
      group.CMDSTATE.ORDERIDRET = group.COMMAND.ORDERID;
      group.CMDSTATE.CMDIDRET = group.COMMAND.COMMANDID;
    }
  }

  void Cycles(int count)
  {
    for (int i = 0; i < count; i++)
    {
      Cycle();
    }
  }

  bool AdvanceToDispatcherWait()
  {
    for (int i = 0; i < Client::kPreStartCancelTimeoutCycles; ++i)
    {
      Cycle();
      const auto * startup = std::get_if<Client::DispatcherStartup>(&client_.operation_);
      if (startup && startup->phase == Client::DispatcherStartup::Phase::WAITING_FOR_DISPATCHER)
      {
        return true;
      }
    }
    return false;
  }

  void ReportOrderState(int order_id, int state)
  {
    auto & state_return = KRC_AXISGROUPREFARR[kAxisGroup].CMDSTATE.STATERETURN[1];
    state_return.SR_ORDERID = order_id;
    state_return.SR_STATE = state;
  }

  const int client_port_ = GetEphemeralUdpPort();
  Client client_{"127.0.0.1", client_port_};
  RecordingEventHandler * handler_ = nullptr;
  std::vector<int> issued_;
  std::vector<int> cancels_;
  std::vector<int> impedance_orders_;
  int last_seen_order_ = 0;
  bool acknowledge_commands_ = true;
};

TEST_F(MxaRsiStart, StatusReportsSettingsOnlyForTheCurrentRsiOperation)
{
  auto handler = std::make_unique<RecordingStatusHandler>();
  auto * records = handler.get();
  ASSERT_EQ(client_.RegisterStatusUpdateHandler(std::move(handler)).return_code, ReturnCode::OK);
  std::optional<kuka::external::control::kss::StatusUpdate> last_status;

  client_.DispatchStatusUpdate(last_status);
  ASSERT_EQ(records->updates.size(), 1u);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::UNSPECIFIED);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::UNSPECIFIED);

  ASSERT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::OK);
  client_.DispatchStatusUpdate(last_status);
  ASSERT_EQ(records->updates.size(), 2u);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::JOINT_POSITION_CONTROL);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::RSI_4MS);

  Cycles(5);
  ASSERT_TRUE(std::holds_alternative<Client::RsiProgram>(client_.operation_));
  client_.DispatchStatusUpdate(last_status);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::JOINT_POSITION_CONTROL);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::RSI_4MS);

  const auto updates_before_cancel = records->updates.size();
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  client_.DispatchStatusUpdate(last_status);
  ASSERT_GT(records->updates.size(), updates_before_cancel);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::UNSPECIFIED);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::UNSPECIFIED);

  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  last_status.reset();
  client_.DispatchStatusUpdate(last_status);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::UNSPECIFIED);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::UNSPECIFIED);

  ASSERT_EQ(client_.RequestBrakeTest().return_code, ReturnCode::OK);
  last_status.reset();
  client_.DispatchStatusUpdate(last_status);
  EXPECT_EQ(records->updates.back().control_mode_, ControlMode::UNSPECIFIED);
  EXPECT_EQ(records->updates.back().cycle_time_, CycleTime::UNSPECIFIED);
}

TEST_F(MxaRsiStart, RunningDispatcherGetsOneStartCommand)
{
  StartRsi();
  Cycles(50);

  EXPECT_EQ(issued_.size(), 1u);
  EXPECT_EQ(
    std::get<Client::RsiProgram>(client_.operation_).phase, Client::RsiProgram::Phase::SAMPLING);
  EXPECT_EQ(handler_->sampling_count, 1);
  EXPECT_TRUE(handler_->errors.empty());
}

TEST_F(MxaRsiStart, RejectsSecondStartWhileDispatcherStartupIsPending)
{
  ASSERT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::OK);
  auto & startup = std::get<Client::DispatcherStartup>(client_.operation_);
  startup.stop_message_cycles = 42;
  startup.stop_message_reset_used = true;

  const auto status = client_.StartRSI(ControlMode::JOINT_IMPEDANCE_CONTROL, CycleTime::RSI_12MS);

  EXPECT_EQ(status.return_code, ReturnCode::ERROR);
  const auto * retained = std::get_if<Client::DispatcherStartup>(&client_.operation_);
  ASSERT_NE(retained, nullptr);
  ASSERT_TRUE(retained->rsi_settings);
  EXPECT_EQ(retained->rsi_settings->control_mode, ControlMode::JOINT_POSITION_CONTROL);
  EXPECT_EQ(retained->rsi_settings->cycle_time, CycleTime::RSI_4MS);
  EXPECT_EQ(retained->stop_message_cycles, 42);
  EXPECT_TRUE(retained->stop_message_reset_used);
}

TEST_F(MxaRsiStart, RejectsSecondStartWhileRsiProgramIsActive)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);
  ASSERT_EQ(
    std::get<Client::RsiProgram>(client_.operation_).phase, Client::RsiProgram::Phase::SAMPLING);

  const auto status = client_.StartRSI(ControlMode::JOINT_IMPEDANCE_CONTROL, CycleTime::RSI_12MS);

  EXPECT_EQ(status.return_code, ReturnCode::ERROR);
  ASSERT_TRUE(std::holds_alternative<Client::RsiProgram>(client_.operation_));
  EXPECT_EQ(
    std::get<Client::RsiProgram>(client_.operation_).settings.control_mode,
    ControlMode::JOINT_POSITION_CONTROL);
  EXPECT_EQ(
    std::get<Client::RsiProgram>(client_.operation_).settings.cycle_time, CycleTime::RSI_4MS);
  Cycles(5);
  EXPECT_EQ(issued_.size(), 1u);
}

TEST_F(MxaRsiStart, AppliesImpedanceBeforeStartingRsiWithRequestedSettings)
{
  Cycle();
  auto request = RequestImpedance();
  ASSERT_TRUE(WaitForImpedanceRequest());
  EXPECT_EQ(
    client_.StartRSI(ControlMode::JOINT_IMPEDANCE_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::ERROR);
  EXPECT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::ERROR);
  EXPECT_EQ(client_.RequestBrakeTest().return_code, ReturnCode::ERROR);
  EXPECT_EQ(client_.SetImpedance({30.0}, {0.6}).return_code, ReturnCode::ERROR);

  Cycle();
  ASSERT_EQ(impedance_orders_.size(), 1u);
  const auto & command = KRC_AXISGROUPREFARR[kAxisGroup].COMMAND;
  EXPECT_FLOAT_EQ(command.CMDPARREAL[1], 20.0f);
  EXPECT_FLOAT_EQ(command.CMDPARREAL[2], 0.5f);
  ReportOrderState(impedance_orders_.front(), kOrderStateDone);
  Cycles(5);
  ASSERT_EQ(request.wait_for(std::chrono::milliseconds(500)), std::future_status::ready);
  ASSERT_EQ(request.get().return_code, ReturnCode::OK);

  ASSERT_EQ(
    client_.StartRSI(ControlMode::JOINT_IMPEDANCE_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::OK);
  EXPECT_EQ(client_.SetImpedance({30.0}, {0.6}).return_code, ReturnCode::ERROR);
  Cycle();
  ASSERT_EQ(issued_.size(), 1u);
  EXPECT_EQ(command.CMDPARINT[1], static_cast<int>(ControlMode::JOINT_IMPEDANCE_CONTROL));
  EXPECT_EQ(command.CMDPARINT[2], static_cast<int>(CycleTime::RSI_4MS));
}

TEST_F(MxaRsiStart, DisconnectWithdrawsPendingImpedanceCommand)
{
  EXPECT_EQ(client_.SetImpedance({20.0}, {0.5}).return_code, ReturnCode::ERROR);
  Cycle();
  acknowledge_commands_ = false;
  auto request = RequestImpedance();
  ASSERT_TRUE(WaitForImpedanceRequest());
  Cycle();
  ASSERT_EQ(impedance_orders_.size(), 1u);

  client_.AdvanceOperation(false);
  ASSERT_EQ(request.wait_for(std::chrono::milliseconds(500)), std::future_status::ready);
  const auto result = request.get();
  EXPECT_EQ(result.return_code, ReturnCode::TIMEOUT);
  EXPECT_STREQ(result.message, "Lost mxA connection while setting impedance");

  Cycles(5);
  EXPECT_EQ(impedance_orders_.size(), 1u);
  EXPECT_EQ(KRC_AXISGROUPREFARR[kAxisGroup].COMMAND.COMMANDID, 0);
}

TEST_F(MxaRsiStart, ImpedanceAcknowledgementTimeoutWithdrawsPendingCommand)
{
  Cycle();
  acknowledge_commands_ = false;
  auto request = RequestImpedance();
  ASSERT_TRUE(WaitForImpedanceRequest());
  Cycle();
  ASSERT_EQ(impedance_orders_.size(), 1u);

  const auto result = request.get();
  EXPECT_EQ(result.return_code, ReturnCode::TIMEOUT);
  EXPECT_STREQ(result.message, "Timed out waiting for mxA impedance acknowledgement");
  EXPECT_EQ(client_.RequestBrakeTest().return_code, ReturnCode::ERROR);

  Cycle();
  EXPECT_EQ(KRC_AXISGROUPREFARR[kAxisGroup].COMMAND.COMMANDID, 0);
  EXPECT_EQ(client_.RequestBrakeTest().return_code, ReturnCode::OK);
}

TEST_F(MxaRsiStart, SecondStartAfterCancelGetsANewCommand)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());

  StartRsi();
  Cycles(5);

  ASSERT_EQ(issued_.size(), 2u);
  EXPECT_GT(issued_[1], issued_[0]);
}

TEST_F(MxaRsiStart, UnacknowledgedStartIsNotRetried)
{
  acknowledge_commands_ = false;
  StartRsi();
  Cycles(2000);

  EXPECT_EQ(issued_.size(), 1u);
}

TEST_F(MxaRsiStart, AbortedStartIsNotRetried)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);
  ReportOrderState(issued_[0], kOrderStateAborted);
  Cycles(2000);

  EXPECT_EQ(issued_.size(), 1u);
  EXPECT_EQ(handler_->stopped_count, 1);
}

TEST(MxaRsiSession, DiscardsBothThePendingRequestAndQueuedDatagrams)
{
  using os::core::udp::communication::SocketAddress;
  const auto port = GetEphemeralUdpPort();
  const SocketAddress address("127.0.0.1", port);
  kuka::external::control::kss::rsi::Endpoint endpoint;
  ASSERT_TRUE(endpoint.Setup("127.0.0.1", port));
  os::core::udp::communication::Socket sender;
  ASSERT_GE(sender.Map(0), 0);

  uint8_t packet = '1';
  ASSERT_EQ(sender.SendTo(address, &packet, sizeof(packet)), 1);
  ASSERT_EQ(sender.SendTo(address, &packet, sizeof(packet)), 1);
  ASSERT_TRUE(endpoint.ReceiveOrTimeout(std::chrono::milliseconds(100)));
  EXPECT_FALSE(endpoint.DiscardRequestsUntil(std::chrono::steady_clock::now()));
  EXPECT_TRUE(endpoint.IsRequestActive());
  ASSERT_TRUE(endpoint.DiscardRequestsUntil(
    std::chrono::steady_clock::now() + std::chrono::milliseconds(100)));

  packet = '2';
  ASSERT_EQ(sender.SendTo(address, &packet, sizeof(packet)), 1);
  ASSERT_TRUE(endpoint.ReceiveOrTimeout(std::chrono::milliseconds(100)));
  EXPECT_EQ(endpoint.GetReceivedMessage(), "2");
}

TEST(MxaRsiSession, RejectsDrainBeforeSetup)
{
  kuka::external::control::kss::rsi::Endpoint endpoint;
  EXPECT_FALSE(endpoint.DiscardRequestsUntil(
    std::chrono::steady_clock::now() + std::chrono::milliseconds(100)));
}

TEST(MxaRsiSession, ExpiredPreparationPreservesInitialPositions)
{
  struct TestRobot : kuka::external::control::kss::rsi::Robot
  {
    using Robot::control_signal_;
    using Robot::initial_motion_state_;
    using Robot::Robot;
  };
  using kuka::external::control::kss::Configuration;
  using kuka::external::control::kss::JointConfiguration;
  Configuration config;
  config.dof = 1;
  config.joint_configs.emplace_back("A1", JointConfiguration::Type::REVOLUTE, false);
  TestRobot robot(config);
  robot.control_signal_.SetInitialPositions(robot.initial_motion_state_);
  ASSERT_TRUE(robot.control_signal_.InitialPositionsSet());

  EXPECT_EQ(
    robot.PrepareRsiSession(std::chrono::steady_clock::now()).return_code,
    kuka::external::control::ReturnCode::TIMEOUT);
  EXPECT_TRUE(robot.control_signal_.InitialPositionsSet());
}

TEST_F(MxaRsiStart, ReceiveTimeoutOnlyDisconnectsAnAnnouncedConnection)
{
  struct ConnectionEvents : kuka::external::control::kss::IEventHandlerExtension
  {
    void OnConnected(const kuka::external::control::kss::InitializationData &) override
    {
      ++connects;
    }
    void OnDisconnected() override { ++disconnects; }
    int connects = 0;
    int disconnects = 0;
  };
  auto extension = std::make_unique<ConnectionEvents>();
  auto * events = extension.get();
  client_.RegisterEventHandlerExtension(std::move(extension));
  using os::core::udp::communication::Subscriber;
  ASSERT_EQ(client_.udp_subscriber_->Setup(), Subscriber::ErrorCode::kSuccess);
  const auto grace_tick = Client::kInitTimeoutTicks;

  bool connected = true;
  EXPECT_FALSE(client_.ReceiveTelegram(grace_tick + 1, connected));
  EXPECT_EQ(events->disconnects, 0);

  using os::core::udp::communication::Socket;
  using os::core::udp::communication::SocketAddress;
  Socket sender;
  ASSERT_GE(sender.Map(0), 0);
  const SocketAddress address("127.0.0.1", client_port_);
  uint8_t invalid = 0;
  ASSERT_EQ(sender.SendTo(address, &invalid, sizeof(invalid)), 1);

  connected = true;
  client_.connected_notification_sent_ = true;
  client_.ros_runtime_version_checked_ = true;
  client_.ros_runtime_version_compatible_ = true;
  client_.reset_before_start_ = false;
  EXPECT_FALSE(client_.ReceiveTelegram(grace_tick, connected));
  EXPECT_TRUE(connected);
  EXPECT_EQ(events->disconnects, 0);
  EXPECT_FALSE(client_.reset_before_start_);
  EXPECT_FALSE(client_.ReceiveTelegram(grace_tick + 1, connected));
  EXPECT_FALSE(connected);
  EXPECT_EQ(events->disconnects, 1);
  EXPECT_FALSE(client_.connected_notification_sent_);
  EXPECT_FALSE(client_.ros_runtime_version_checked_);
  EXPECT_FALSE(client_.ros_runtime_version_compatible_);
  EXPECT_TRUE(client_.reset_before_start_);

  uint8_t valid[Client::kMXABufferSize] = {};
  ASSERT_EQ(sender.SendTo(address, &invalid, sizeof(invalid)), 1);
  ASSERT_EQ(sender.SendTo(address, valid, sizeof(valid)), sizeof(valid));
  EXPECT_TRUE(client_.ReceiveTelegram(grace_tick + 2, connected));
  EXPECT_TRUE(connected);
  client_.mxa_wrapper_.mxACycle();
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  ASSERT_NE(group.COMMAND.ORDERID, 0);
  group.CMDSTATE.ORDERIDRET = group.COMMAND.ORDERID;
  group.CMDSTATE.CMDIDRET = group.COMMAND.COMMANDID;
  client_.ProcessMxaCycle();
  EXPECT_EQ(events->connects, 0);
}

TEST_F(MxaRsiStart, ConnectionIsAnnouncedOnlyAfterCompatibleRuntimeVersion)
{
  struct ConnectionEvents : kuka::external::control::kss::IEventHandlerExtension
  {
    void OnConnected(const kuka::external::control::kss::InitializationData &) override
    {
      ++connects;
    }
    int connects = 0;
  };
  auto extension = std::make_unique<ConnectionEvents>();
  auto * events = extension.get();
  ASSERT_EQ(
    client_.RegisterEventHandlerExtension(std::move(extension)).return_code, ReturnCode::OK);

  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  bool version_requested = false;
  for (int i = 0; i < 100 && !client_.ros_runtime_version_checked_; ++i)
  {
    client_.ProcessMxaCycle();
    if (!client_.ros_runtime_version_checked_)
    {
      EXPECT_EQ(events->connects, 0);
    }
    if (group.COMMAND.ORDERID != 0)
    {
      version_requested = version_requested || group.COMMAND.COMMANDID == 27;
      group.CMDSTATE.ORDERIDRET = group.COMMAND.ORDERID;
      group.CMDSTATE.CMDIDRET = group.COMMAND.COMMANDID;
      group.CMDSTATE.STATERETURN[1].SR_ORDERID = group.COMMAND.ORDERID;
      group.CMDSTATE.STATERETURN[1].SR_STATE = kOrderStateDone;
      group.CMDSTATE.CMDDATARETURN[1] = 1;
    }
  }
  EXPECT_TRUE(version_requested);
  EXPECT_TRUE(client_.ros_runtime_version_checked_);
  EXPECT_TRUE(client_.ros_runtime_version_compatible_);
  EXPECT_EQ(events->connects, 1);
}

TEST_F(MxaRsiStart, IncompatibleRuntimeVersionNeverAnnouncesConnection)
{
  struct ConnectionEvents : kuka::external::control::kss::IEventHandlerExtension
  {
    void OnConnected(const kuka::external::control::kss::InitializationData &) override
    {
      ++connects;
    }
    int connects = 0;
  };
  auto extension = std::make_unique<ConnectionEvents>();
  auto * events = extension.get();
  ASSERT_EQ(
    client_.RegisterEventHandlerExtension(std::move(extension)).return_code, ReturnCode::OK);

  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  for (int i = 0; i < 100 && !client_.ros_runtime_version_checked_; ++i)
  {
    client_.ProcessMxaCycle();
    if (group.COMMAND.ORDERID != 0)
    {
      group.CMDSTATE.ORDERIDRET = group.COMMAND.ORDERID;
      group.CMDSTATE.CMDIDRET = group.COMMAND.COMMANDID;
      group.CMDSTATE.STATERETURN[1].SR_ORDERID = group.COMMAND.ORDERID;
      group.CMDSTATE.STATERETURN[1].SR_STATE = kOrderStateDone;
      group.CMDSTATE.CMDDATARETURN[1] = 2;
    }
  }
  ASSERT_TRUE(client_.ros_runtime_version_checked_);
  EXPECT_FALSE(client_.ros_runtime_version_compatible_);
  for (int i = 0; i < 5; ++i)
  {
    client_.ProcessMxaCycle();
  }
  EXPECT_EQ(events->connects, 0);
  EXPECT_NE(
    std::find(
      handler_->errors.begin(), handler_->errors.end(),
      "ROS runtime major version mismatch between client: 1 and KRC: 2"),
    handler_->errors.end());
}

TEST_F(MxaRsiStart, FailedRuntimeVersionReadDoesNotAnnounceConnection)
{
  struct ConnectionEvents : kuka::external::control::kss::IEventHandlerExtension
  {
    void OnConnected(const kuka::external::control::kss::InitializationData &) override
    {
      ++connects;
    }
    int connects = 0;
  };
  auto extension = std::make_unique<ConnectionEvents>();
  auto * events = extension.get();
  ASSERT_EQ(
    client_.RegisterEventHandlerExtension(std::move(extension)).return_code, ReturnCode::OK);
  client_.mxa_wrapper_.mxa_read_sys_var_.AXISGROUPIDX = 0;

  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  for (int i = 0; i < 100 && !client_.ros_runtime_version_checked_; ++i)
  {
    client_.ProcessMxaCycle();
    if (group.COMMAND.ORDERID != 0)
    {
      group.CMDSTATE.ORDERIDRET = group.COMMAND.ORDERID;
      group.CMDSTATE.CMDIDRET = group.COMMAND.COMMANDID;
      group.CMDSTATE.STATERETURN[1].SR_ORDERID = group.COMMAND.ORDERID;
      group.CMDSTATE.STATERETURN[1].SR_STATE = kOrderStateDone;
    }
  }
  ASSERT_TRUE(client_.ros_runtime_version_checked_);
  EXPECT_FALSE(client_.ros_runtime_version_compatible_);
  EXPECT_EQ(events->connects, 0);
  EXPECT_NE(
    std::find(
      handler_->errors.begin(), handler_->errors.end(),
      "Keep-alive thread error occurred with ID: 506"),
    handler_->errors.end());
}

TEST_F(MxaRsiStart, AcceptsControllerTelegramAndClearsUnusedPadding)
{
  using os::core::udp::communication::Socket;
  using os::core::udp::communication::SocketAddress;
  using os::core::udp::communication::Subscriber;
  ASSERT_EQ(client_.udp_subscriber_->Setup(), Subscriber::ErrorCode::kSuccess);
  Socket sender;
  ASSERT_GE(sender.Map(0), 0);
  const SocketAddress address("127.0.0.1", client_port_);

  uint8_t telegram[Client::kMXABufferSize] = {};
  telegram[253] = 42;
  telegram[254] = 43;
  telegram[255] = 44;
  bool connected = false;
  ASSERT_EQ(sender.SendTo(address, telegram, sizeof(telegram)), sizeof(telegram));
  ASSERT_TRUE(client_.ReceiveTelegram(1, connected));
  EXPECT_EQ(client_.read_buffer_[255], 44);

  ASSERT_EQ(sender.SendTo(address, telegram, 254), 254);
  ASSERT_TRUE(client_.ReceiveTelegram(1, connected));
  EXPECT_EQ(client_.read_buffer_[253], 42);
  EXPECT_EQ(client_.read_buffer_[254], 0);
  EXPECT_EQ(client_.read_buffer_[255], 0);

  ASSERT_EQ(sender.SendTo(address, telegram, 255), 255);
  ASSERT_TRUE(client_.ReceiveTelegram(1, connected));
  EXPECT_EQ(client_.read_buffer_[254], 43);
  EXPECT_EQ(client_.read_buffer_[255], 0);
}

TEST_F(MxaRsiStart, AbortedCancelEndsWithRecoveryRequired)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(client_.RequestRsiCancel().return_code, kuka::external::control::ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 1);
  ASSERT_EQ(cancels_.size(), 1u);
  ReportOrderState(cancels_.front(), kOrderStateAborted);
  Cycles(5);

  EXPECT_FALSE(client_.mxa_wrapper_.mxa_tech_function_s_.EXECUTECMD);
  EXPECT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(client_.RsiStopRequired());
  ASSERT_EQ(handler_->errors.size(), 1u);
  EXPECT_NE(handler_->errors.front().find("aborted"), std::string::npos);
}

TEST_F(MxaRsiStart, StartupTimeoutPreservesPublishedCancelForRecovery)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  acknowledge_commands_ = false;
  StartRsi();
  ASSERT_TRUE(AdvanceToDispatcherWait());
  ASSERT_EQ(cancels_.size(), 1u);
  ASSERT_EQ(group.COMMAND.ORDERID, cancels_.front());

  Cycles(Client::kDispatcherFreeTimeoutCycles);

  EXPECT_TRUE(issued_.empty());
  EXPECT_FALSE(group.KRCCONTROL.RESET);
  EXPECT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  ASSERT_EQ(handler_->errors.size(), 1u);
  EXPECT_NE(handler_->errors.front().find("command slot"), std::string::npos);

  const auto published_order = cancels_.front();
  EXPECT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::ERROR);
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 2);
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_EQ(group.LASTORDERID, published_order);
  EXPECT_EQ(group.COMMAND.ORDERID, published_order);

  group.CMDSTATE.ORDERIDRET = published_order;
  group.CMDSTATE.CMDIDRET = kTechFunctionCmdId;
  Cycle();
  EXPECT_TRUE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, CancelStopsAPendingStart)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);

  client_.RequestRsiCancel();
  Cycles(Client::kRsiCancelHoldCycles + 10);

  EXPECT_EQ(issued_.size(), 1u) << "re-issued after the cancel";
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, SamplingCallbackCanRequestCancellation)
{
  class CancelOnSampling : public EventHandler
  {
  public:
    explicit CancelOnSampling(Client & client) : client_(client) {}
    void OnSampling() override { client_.RequestRsiCancel(); }
    void OnError(const std::string &) override {}

  private:
    Client & client_;
  };

  client_.RegisterEventHandler(std::make_unique<CancelOnSampling>(client_));
  StartRsi();
  Cycles(5);

  EXPECT_EQ(issued_.size(), 1u);
  EXPECT_TRUE(CancelPending());
}

TEST_F(MxaRsiStart, CancelRequestReturnsImmediately)
{
  // No link: the client was never set up, so no keep-alive thread runs
  StartRsi();

  const auto before = std::chrono::steady_clock::now();
  const auto status = client_.RequestRsiCancel();
  const auto elapsed = std::chrono::steady_clock::now() - before;

  EXPECT_EQ(status.return_code, kuka::external::control::ReturnCode::OK);
  EXPECT_LT(elapsed, std::chrono::milliseconds(1));
  EXPECT_TRUE(CancelPending());
  EXPECT_FALSE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, CancelIsFinishedByTheKeepAliveThread)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);

  client_.RequestRsiCancel();
  EXPECT_TRUE(client_.RsiStopRequired());
  Cycles(Client::kRsiCancelHoldCycles - 1);
  EXPECT_TRUE(cancels_.empty()) << "cancelled inside the hold";
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(client_.RsiStopRequired());
  Cycles(5);

  ASSERT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_FALSE(client_.RsiStopRequired());
  EXPECT_FALSE(CancelPending());
  EXPECT_TRUE(std::holds_alternative<Client::Idle>(client_.operation_));
  EXPECT_FALSE(KRC_AXISGROUPREFARR[kAxisGroup].AUTEXTCONTROL.MOVE_ENABLE);

  Cycles(50);
  EXPECT_EQ(cancels_.size(), 1u) << "cancel re-issued after it was done";
}

TEST_F(MxaRsiStart, CompletedCancelIsIdempotentUntilTheNextStart)
{
  StartRsi();
  Cycles(5);
  client_.RequestRsiCancel();
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  ASSERT_EQ(cancels_.size(), 1u);

  EXPECT_EQ(client_.RequestRsiCancel().return_code, kuka::external::control::ReturnCode::OK);
  EXPECT_TRUE(client_.IsRsiCancelled());
  Cycles(5);
  EXPECT_EQ(cancels_.size(), 1u);

  EXPECT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    kuka::external::control::ReturnCode::OK);
  EXPECT_FALSE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, BrakeTestRequestInvalidatesCompletedCancellation)
{
  client_.RequestRsiCancel();
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  const auto completed = std::get<Client::Idle>(client_.operation_).completed_cancel;

  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);

  EXPECT_FALSE(client_.IsRsiCancelled());
  ASSERT_TRUE(completed->result);
  EXPECT_EQ(completed->result->block_state, BLOCKSTATE::DONE);
}

TEST_F(MxaRsiStart, CancelErrorIsTerminalAndCanBeRetried)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);

  client_.mxa_wrapper_.mxa_tech_function_s_.AXISGROUPIDX = 0;
  std::atomic<int> cancel_return_code{
    static_cast<int>(kuka::external::control::ReturnCode::UNSPECIFIED)};
  std::thread cancel([this, &cancel_return_code]
                     { cancel_return_code = static_cast<int>(client_.CancelRSI().return_code); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!CancelPending() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(CancelPending());
  Cycles(Client::kRsiCancelHoldCycles + 5);
  cancel.join();

  EXPECT_EQ(cancel_return_code, static_cast<int>(kuka::external::control::ReturnCode::ERROR));
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  ASSERT_FALSE(handler_->errors.empty());

  client_.mxa_wrapper_.mxa_tech_function_s_.AXISGROUPIDX = kAxisGroup;
  EXPECT_EQ(client_.RequestRsiCancel().return_code, kuka::external::control::ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 5);
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(cancels_.size(), 1u);
}

TEST_F(MxaRsiStart, StartDuringACancelIsRefused)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);
  client_.RequestRsiCancel();

  const auto refused = client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS);
  EXPECT_EQ(refused.return_code, kuka::external::control::ReturnCode::ERROR);
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(issued_.size(), 1u);

  const auto accepted = client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS);
  EXPECT_EQ(accepted.return_code, kuka::external::control::ReturnCode::OK);
  EXPECT_FALSE(client_.IsRsiCancelled());
  Cycles(5);
  EXPECT_EQ(issued_.size(), 2u);
}

TEST_F(MxaRsiStart, RepeatedCancelDoesNotRestartTheHold)
{
  StartRsi();
  Cycles(5);
  client_.RequestRsiCancel();
  Cycles(Client::kRsiCancelHoldCycles - 1);
  client_.RequestRsiCancel();
  Cycles(5);
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(cancels_.size(), 1u);
}

TEST_F(MxaRsiStart, BrakeTestIsRefusedDuringCancellation)
{
  client_.RequestRsiCancel();
  EXPECT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::ERROR);
}

TEST_F(MxaRsiStart, CancelIsRejectedWithoutDiscardingBrakeTestStartup)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);

  EXPECT_EQ(client_.RequestRsiCancel().return_code, kuka::external::control::ReturnCode::ERROR);
  EXPECT_FALSE(std::get<Client::DispatcherStartup>(client_.operation_).rsi_settings);
  EXPECT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::REQUESTED);

  Cycle();
  EXPECT_TRUE(std::holds_alternative<Client::DispatcherStartup>(client_.operation_));
  EXPECT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::PREPARING);
}

TEST_F(MxaRsiStart, BrakeTestPreparationTimesOutWhenDispatcherStaysInactive)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  client_.mxa_wrapper_.mxa_aut_ext_.OnCycle();
  client_.operation_ = Client::BrakeTesting{};

  Cycles(Client::kDispatcherFreeTimeoutCycles - 1);
  EXPECT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::PREPARING);

  Cycle();

  const auto status = client_.GetBrakeTestStatus();
  EXPECT_EQ(status.state, BrakeTestState::ERROR);
  EXPECT_EQ(status.error_code, Client::kBrakeTestDispatcherInactiveError);
  EXPECT_TRUE(CancelPending());
  EXPECT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_FALSE(group.AUTEXTCONTROL.DRIVESON);
}

TEST_F(MxaRsiStart, DispatcherStartupErrorFinishesPendingBrakeTest)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.EXT = false;
  group.AUTEXTSTATE.PRO_ACT = false;
  client_.TurnOnDrives();
  client_.mxa_wrapper_.mxa_auto_start_.EXECUTERESET = true;
  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);

  Cycle();

  const auto brake_test_status = client_.GetBrakeTestStatus();
  EXPECT_EQ(brake_test_status.state, BrakeTestState::ERROR);
  EXPECT_EQ(brake_test_status.error_code, 523);
  EXPECT_TRUE(CancelPending());
  EXPECT_TRUE(cancels_.empty()) << "cancel issued before sending disabled outputs";
  EXPECT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_FALSE(group.AUTEXTCONTROL.DRIVESON);
  EXPECT_FALSE(group.AUTEXTCONTROL.DRIVESOFF);
  EXPECT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::ERROR);
  EXPECT_TRUE(CancelPending());

  group.AUTEXTSTATE.EXT = true;
  group.INTFBERRORID = 0;
  Cycles(Client::kRsiCancelHoldCycles + 10);

  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(client_.GetBrakeTestStatus().error_code, 523);
  EXPECT_FALSE(group.KRCCONTROL.RESET);
  EXPECT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);
  EXPECT_FALSE(client_.IsRsiCancelled());
  Cycle();
  EXPECT_TRUE(group.AUTEXTCONTROL.MOVE_ENABLE);
}

TEST_F(MxaRsiStart, BrakeCleanupStaysPendingAcrossLinkLoss)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  client_.mxa_wrapper_.mxa_auto_start_.AXISGROUPIDX = 0;
  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);
  Cycle();
  ASSERT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  ASSERT_TRUE(CancelPending());

  using Subscriber = os::core::udp::communication::Subscriber;
  ASSERT_EQ(client_.udp_subscriber_->Setup(), Subscriber::ErrorCode::kSuccess);
  bool connected = true;
  EXPECT_FALSE(client_.ReceiveTelegram(Client::kInitTimeoutTicks + 1, connected));
  EXPECT_TRUE(CancelPending());
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(cancels_.empty());

  client_.mxa_wrapper_.mxa_auto_start_.AXISGROUPIDX = kAxisGroup;
  Cycles(10);
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_FALSE(group.KRCCONTROL.RESET);
}

TEST_F(MxaRsiStart, FailedBrakeCleanupRequiresRecoveryBeforeNewWork)
{
  auto & wrapper = client_.mxa_wrapper_;
  wrapper.mxa_auto_start_.AXISGROUPIDX = 0;
  wrapper.mxa_tech_function_s_.AXISGROUPIDX = 0;
  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);
  Cycles(2);
  ASSERT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));

  EXPECT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::ERROR);
  EXPECT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    kuka::external::control::ReturnCode::ERROR);
  wrapper.mxa_tech_function_s_.AXISGROUPIDX = kAxisGroup;
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  EXPECT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);
}

TEST_F(MxaRsiStart, BlockingCancelKeepsItsResultWhenNewWorkStarts)
{
  using kuka::external::control::ReturnCode;
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);

  // CancelRSI waits for the keep-alive thread, which this test stands in for
  auto cancel_result = ReturnCode::UNSPECIFIED;
  std::thread cancel([&] { cancel_result = client_.CancelRSI().return_code; });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!CancelPending() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const bool cancel_requested = CancelPending();
  auto start_result = ReturnCode::UNSPECIFIED;
  if (cancel_requested)
  {
    Cycles(Client::kRsiCancelHoldCycles + 5);
    EXPECT_FALSE(client_.RsiStopRequired());
    start_result =
      client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code;
  }
  cancel.join();

  ASSERT_TRUE(cancel_requested);
  EXPECT_EQ(start_result, ReturnCode::OK);
  EXPECT_EQ(cancel_result, ReturnCode::OK);
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(client_.RsiStopRequired());
}

TEST_F(MxaRsiStart, DoneEndsTheStart)
{
  StartRsi();
  Cycles(5);
  ASSERT_EQ(issued_.size(), 1u);

  ReportOrderState(issued_[0], kOrderStateDone);
  Cycles(50);

  EXPECT_EQ(issued_.size(), 1u);
  EXPECT_EQ(
    std::get<Client::RsiProgram>(client_.operation_).phase, Client::RsiProgram::Phase::COMPLETE);
  EXPECT_TRUE(handler_->errors.empty());
  EXPECT_EQ(
    client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    ReturnCode::OK);
}

// Uses a real Client with the keep-alive thread, pointed at an address that
// never answers, so connected_ never becomes true
TEST(MxaClientDestruction, DestructorDoesNotHangWithTheLinkDown)
{
  auto client = std::make_unique<Client>("127.0.0.1", GetEphemeralUdpPort());
  ASSERT_EQ(client->Setup().return_code, kuka::external::control::ReturnCode::OK);
  client->StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS);

  const auto before = std::chrono::steady_clock::now();
  client.reset();
  const auto elapsed = std::chrono::steady_clock::now() - before;

  // Well under the old behavior (hangs forever); well over the destructor's
  // own 1 s cancel-wait bound plus one keep-alive receive timeout
  EXPECT_LT(elapsed, std::chrono::seconds(3));
}

TEST(MxaClientCancellation, BlockingCancelTimesOutWhenLinkIsDown)
{
  Client client("127.0.0.1", GetEphemeralUdpPort());
  ASSERT_EQ(client.Setup().return_code, kuka::external::control::ReturnCode::OK);

  const auto before = std::chrono::steady_clock::now();
  EXPECT_EQ(client.CancelRSI().return_code, kuka::external::control::ReturnCode::TIMEOUT);
  EXPECT_LT(std::chrono::steady_clock::now() - before, std::chrono::seconds(3));
  EXPECT_FALSE(client.IsRsiCancelled());
  EXPECT_EQ(
    client.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code,
    kuka::external::control::ReturnCode::ERROR);
}

TEST_F(MxaRsiStart, TimedOutCancelRetryKeepsThePublishedOrder)
{
  using kuka::external::control::ReturnCode;
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  acknowledge_commands_ = false;
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 2);
  ASSERT_EQ(cancels_.size(), 1u);
  const auto published_order = cancels_.front();
  auto & pending = std::get<Client::Cancelling>(client_.operation_);
  const auto expired_request = pending.operation;
  pending.deadline = std::chrono::steady_clock::now();

  Cycle();
  ASSERT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  EXPECT_FALSE(client_.IsRsiCancelled());
  EXPECT_TRUE(client_.mxa_wrapper_.mxa_tech_function_s_.EXECUTECMD);
  EXPECT_EQ(client_.mxa_wrapper_.mxa_tech_function_s_.ORDERID, published_order);
  EXPECT_EQ(group.COMMAND.ORDERID, published_order);
  ASSERT_EQ(handler_->errors.size(), 1u);
  EXPECT_NE(handler_->errors.front().find("timed out"), std::string::npos);

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  EXPECT_NE(std::get<Client::Cancelling>(client_.operation_).operation, expired_request);
  EXPECT_EQ(std::get<Client::Cancelling>(client_.operation_).hold_cycles, 0);
  EXPECT_TRUE(std::holds_alternative<Client::Cancelling>(client_.operation_));

  Cycles(5);
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_EQ(group.COMMAND.ORDERID, published_order);

  group.CMDSTATE.ORDERIDRET = published_order;
  group.CMDSTATE.CMDIDRET = kTechFunctionCmdId;
  Cycle();
  EXPECT_TRUE(client_.IsRsiCancelled());
  EXPECT_FALSE(client_.mxa_wrapper_.mxa_tech_function_s_.EXECUTECMD);
}

TEST_F(MxaRsiStart, TimedOutUnpublishedCancelRetriesAfterSlotRelease)
{
  using kuka::external::control::ReturnCode;
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  constexpr int kExistingOrder = 99;
  acknowledge_commands_ = false;
  group.COMMAND.ORDERID = kExistingOrder;
  group.COMMAND.COMMANDID = kTechFunctionCmdId;
  last_seen_order_ = kExistingOrder;

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 2);
  ASSERT_TRUE(client_.mxa_wrapper_.cancelCommandPending());
  const auto unpublished_order = client_.mxa_wrapper_.mxa_tech_function_s_.ORDERID;
  ASSERT_NE(unpublished_order, 0);
  EXPECT_EQ(group.COMMAND.ORDERID, kExistingOrder);
  EXPECT_TRUE(cancels_.empty());

  std::get<Client::Cancelling>(client_.operation_).deadline = std::chrono::steady_clock::now();
  client_.AdvanceOperation(false);
  ASSERT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  EXPECT_TRUE(std::get<Client::RecoveryRequired>(client_.operation_).cancel_order_pending);

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  EXPECT_EQ(std::get<Client::Cancelling>(client_.operation_).hold_cycles, 0);
  group.COMMAND.ORDERID = 0;
  group.COMMAND.COMMANDID = 0;
  Cycle();

  ASSERT_EQ(cancels_.size(), 1u);
  EXPECT_EQ(cancels_.front(), unpublished_order);
  EXPECT_EQ(group.COMMAND.ORDERID, unpublished_order);

  group.CMDSTATE.ORDERIDRET = unpublished_order;
  group.CMDSTATE.CMDIDRET = kTechFunctionCmdId;
  Cycle();
  EXPECT_TRUE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, ReconnectPreservesPreStartCancelAcrossDeferredCleanup)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  acknowledge_commands_ = false;
  StartRsi();
  Cycle();
  ASSERT_EQ(cancels_.size(), 1u);
  const auto order = cancels_.front();

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  std::get<Client::Cancelling>(client_.operation_).deadline = std::chrono::steady_clock::now();
  client_.AdvanceOperation(false);
  ASSERT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));
  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 2);
  EXPECT_EQ(group.COMMAND.ORDERID, order);
  EXPECT_EQ(group.LASTORDERID, order);

  group.CMDSTATE.ORDERIDRET = order;
  group.CMDSTATE.CMDIDRET = kTechFunctionCmdId;
  Cycle();
  EXPECT_TRUE(client_.IsRsiCancelled());
}

TEST_F(MxaRsiStart, KeepAliveAppliesTheLatestDriveRequest)
{
  auto & drives_on = client_.mxa_wrapper_.mxa_aut_ext_.DRIVES_ON;
  client_.TurnOnDrives();
  EXPECT_FALSE(drives_on);
  client_.ApplyDriveRequest();
  EXPECT_TRUE(drives_on);

  client_.TurnOnDrives();
  client_.TurnOffDrives();
  EXPECT_TRUE(drives_on);
  client_.ApplyDriveRequest();
  EXPECT_FALSE(drives_on);
}

TEST_F(MxaRsiStart, DriveOffReachesTelegramAsDrivesBecomeReady)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  auto & wrapper = client_.mxa_wrapper_;
  wrapper.mxa_init_._DONE = true;
  group.AUTEXTSTATE.PERI_RDY = false;
  wrapper.mxACycle();
  ASSERT_FALSE(wrapper.drivesPowered());

  client_.TurnOffDrives();
  group.AUTEXTSTATE.PERI_RDY = true;
  client_.ApplyDriveRequest();
  wrapper.mxACycle();
  wrapper.setmxAInput(client_.write_buffer_);
  EXPECT_TRUE(wrapper.drivesPowered());
  EXPECT_EQ(client_.write_buffer_[1] & (1u << 5), 0);

  group.AUTEXTSTATE.PERI_RDY = false;
  wrapper.mxACycle();
  wrapper.setmxAInput(client_.write_buffer_);
  EXPECT_NE(client_.write_buffer_[1] & (1u << 5), 0);
}

TEST_F(MxaRsiStart, StopMessageIsReadFromTheAutomaticExternalState)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  auto & wrapper = client_.mxa_wrapper_;

  group.AUTEXTSTATE.STOPMESS = true;
  wrapper.mxa_aut_ext_.OnCycle();
  EXPECT_TRUE(wrapper.stopMessageActive());

  group.AUTEXTSTATE.STOPMESS = false;
  wrapper.mxa_aut_ext_.OnCycle();
  EXPECT_FALSE(wrapper.stopMessageActive());
}

TEST_F(MxaRsiStart, LatchedErrorGatesMoveEnableInTelegram)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  auto & wrapper = client_.mxa_wrapper_;
  auto & telegram = client_.write_buffer_;

  wrapper.mxa_aut_ext_.OnCycle();
  wrapper.setmxAInput(telegram);
  ASSERT_TRUE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_EQ(telegram[1] & (1 << 3), 1 << 3);

  // A latched error keeps the bit off while the input stays on
  group.INTFBERRORID = 532;
  group.READDONE = true;
  wrapper.mxa_aut_ext_.OnCycle();
  wrapper.setmxAInput(telegram);
  ASSERT_TRUE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_EQ(telegram[1] & (1 << 3), 0);
}

TEST_F(MxaRsiStart, ReportsTelegramSendFailure)
{
  auto handler = std::make_unique<RecordingEventHandler>();
  auto * events = handler.get();
  ASSERT_EQ(client_.RegisterEventHandler(std::move(handler)).return_code, ReturnCode::OK);

  client_.SendTelegram();

  ASSERT_EQ(events->errors.size(), 1u);
  EXPECT_EQ(events->errors.front(), "Keep-alive thread: failed to send mxA telegram");
}

// As on hardware: a dispatcher start stuck on a stop message, a cancel, a new start
TEST_F(MxaRsiStart, CancelDuringADispatcherStartAbandonsIt)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  group.AUTEXTSTATE.STOPMESS = true;
  StartRsi();
  Cycles(10);
  ASSERT_TRUE(client_.mxa_wrapper_.mxa_auto_start_.BUSY);
  ASSERT_FALSE(group.KRCCONTROL.RESET);

  client_.RequestRsiCancel();
  group.AUTEXTSTATE.STOPMESS = false;
  for (int i = 0; i < Client::kRsiCancelHoldCycles + 10 && !client_.IsRsiCancelled(); i++)
  {
    Cycle();
    ASSERT_FALSE(group.KRCCONTROL.RESET) << "dispatcher started during the cancel, cycle " << i;
  }
  ASSERT_TRUE(client_.IsRsiCancelled());
  EXPECT_FALSE(client_.mxa_wrapper_.mxa_auto_start_.EXECUTERESET);
  EXPECT_FALSE(client_.mxa_wrapper_.mxa_auto_start_.BUSY);
  ASSERT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);

  StartRsi();
  for (int i = 0; i < 20 && !group.KRCCONTROL.RESET; i++)
  {
    Cycle();
    ASSERT_NE(group.INTFBERRORID, 532) << "KRC_AUTOSTART refused MOVE_ENABLE at cycle " << i;
  }
  EXPECT_TRUE(group.KRCCONTROL.RESET);
  EXPECT_TRUE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_FALSE(group.AUTEXTCONTROL.EXT_START);
}

TEST_F(MxaRsiStart, FailedCancelDoesNotResumeDispatcherStart)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  group.AUTEXTSTATE.STOPMESS = true;
  StartRsi();
  Cycles(10);
  ASSERT_TRUE(client_.mxa_wrapper_.autoStartConfirmingStopMessage());

  client_.mxa_wrapper_.mxa_tech_function_s_.AXISGROUPIDX = 0;
  ASSERT_EQ(client_.RequestRsiCancel().return_code, kuka::external::control::ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 1);
  ASSERT_TRUE(std::holds_alternative<Client::RecoveryRequired>(client_.operation_));

  group.AUTEXTCONTROL.CONF_MESS = false;
  Cycle();

  EXPECT_FALSE(group.AUTEXTCONTROL.CONF_MESS);
  EXPECT_FALSE(group.AUTEXTCONTROL.MOVE_ENABLE);
  EXPECT_FALSE(client_.mxa_wrapper_.mxa_auto_start_.BUSY);
}

TEST_F(MxaRsiStart, StoppedDispatcherIsStartedBeforeTheCommand)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;

  StartRsi();
  Cycles(10);
  EXPECT_TRUE(issued_.empty());
  EXPECT_TRUE(std::holds_alternative<Client::DispatcherStartup>(client_.operation_));
  EXPECT_TRUE(group.KRCCONTROL.RESET);

  group.AUTEXTSTATE.PRO_ACT = true;
  Cycles(50);

  EXPECT_EQ(issued_.size(), 1u);
  EXPECT_TRUE(std::holds_alternative<Client::RsiProgram>(client_.operation_));
}

TEST_F(MxaRsiStart, ResetArmedDuringDispatcherStartCancelsTheProgram)
{
  auto & group = KRC_AXISGROUPREFARR[kAxisGroup];
  group.AUTEXTSTATE.PRO_ACT = false;
  group.AUTEXTSTATE.STOPMESS = true;
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  StartRsi();
  Cycles(10);
  ASSERT_EQ(
    std::get<Client::DispatcherStartup>(client_.operation_).phase,
    Client::DispatcherStartup::Phase::STARTING);
  ASSERT_TRUE(cancels_.empty());

  client_.reset_before_start_ = true;
  Cycles(5);

  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(issued_.empty());
}

TEST_F(MxaRsiStart, LinkLossDuringDispatcherWaitResetsBeforeStarting)
{
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  StartRsi();
  auto & startup = std::get<Client::DispatcherStartup>(client_.operation_);
  startup.phase = Client::DispatcherStartup::Phase::WAITING_FOR_DISPATCHER;
  startup.pre_start_cycles = 3;
  client_.reset_before_start_ = true;

  EXPECT_EQ(client_.ResetProgramBeforeStart(startup).block_state, BLOCKSTATE::ACTIVE);
  EXPECT_EQ(startup.phase, Client::DispatcherStartup::Phase::RESETTING_PROGRAM);
  EXPECT_FALSE(client_.reset_before_start_);

  Cycle();
  EXPECT_EQ(cancels_.size(), 1u);
  EXPECT_TRUE(issued_.empty());
}

TEST_F(MxaRsiStart, CancelDuringPreStartCancelKeepsResetArmed)
{
  auto & wrapper = client_.mxa_wrapper_;
  wrapper.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  StartRsi();
  Cycle();
  ASSERT_TRUE(wrapper.mxa_tech_function_s_.EXECUTECMD);

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycle();
  EXPECT_FALSE(wrapper.mxa_tech_function_s_.EXECUTECMD);
  EXPECT_TRUE(client_.reset_before_start_);

  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  StartRsi();
  Cycle();
  EXPECT_TRUE(wrapper.mxa_tech_function_s_.EXECUTECMD);
  EXPECT_TRUE(issued_.empty());
}

TEST_F(MxaRsiStart, CancelDuringDispatcherWaitKeepsResetArmed)
{
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  StartRsi();
  ASSERT_TRUE(AdvanceToDispatcherWait());

  ASSERT_EQ(client_.RequestRsiCancel().return_code, ReturnCode::OK);
  Cycles(Client::kRsiCancelHoldCycles + 5);
  ASSERT_TRUE(client_.IsRsiCancelled());
  StartRsi();
  Cycle();

  EXPECT_TRUE(client_.mxa_wrapper_.mxa_tech_function_s_.EXECUTECMD);
  EXPECT_TRUE(issued_.empty());
}

TEST_F(MxaRsiStart, DispatcherWaitTimeoutRequiresRecovery)
{
  using kuka::external::control::ReturnCode;
  class RetryOnTimeout : public RecordingEventHandler
  {
  public:
    explicit RetryOnTimeout(Client & client) : client_(client) {}

    void OnError(const std::string & reason) override
    {
      RecordingEventHandler::OnError(reason);
      retry_result =
        client_.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS).return_code;
    }

    ReturnCode retry_result = ReturnCode::UNSPECIFIED;

  private:
    Client & client_;
  };

  auto handler = std::make_unique<RetryOnTimeout>(client_);
  auto * retry = handler.get();
  client_.RegisterEventHandler(std::move(handler));
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  StartRsi();
  ASSERT_TRUE(AdvanceToDispatcherWait());
  Cycles(Client::kDispatcherFreeTimeoutCycles - 1);
  EXPECT_TRUE(retry->errors.empty());

  Cycle();

  ASSERT_EQ(retry->errors.size(), 1u);
  EXPECT_NE(retry->errors.front().find("timed out"), std::string::npos);
  EXPECT_EQ(retry->retry_result, ReturnCode::ERROR);
  Cycles(5);
  EXPECT_TRUE(issued_.empty());
  EXPECT_EQ(retry->sampling_count, 0);
}

TEST_F(MxaRsiStart, BrakeTestDispatcherWaitTimeoutStartsCleanup)
{
  client_.mxa_wrapper_.mxa_init_._DONE = true;
  client_.reset_before_start_ = true;
  ASSERT_EQ(client_.RequestBrakeTest().return_code, kuka::external::control::ReturnCode::OK);
  ASSERT_TRUE(AdvanceToDispatcherWait());
  Cycles(Client::kDispatcherFreeTimeoutCycles);

  EXPECT_EQ(client_.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_EQ(client_.GetBrakeTestStatus().error_code, Client::kDispatcherStillActiveError);
  EXPECT_TRUE(CancelPending());
  EXPECT_FALSE(KRC_AXISGROUPREFARR[kAxisGroup].AUTEXTCONTROL.MOVE_ENABLE);
}

}  // namespace
