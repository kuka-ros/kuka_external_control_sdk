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

#include <chrono>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <thread>
#include <vector>

#define private public
#include "kuka/external-control-sdk/kss/mxa/client.h"
#undef private
#include "kuka/external-control-sdk/kss/mxa/robot_interface.h"

using kuka::external::control::ControlMode;
using kuka::external::control::EventHandler;
using kuka::external::control::ReturnCode;
using kuka::external::control::kss::CycleTime;
using kuka::external::control::kss::mxa::AxisGroupReservation;
using kuka::external::control::kss::mxa::Client;
using kuka::external::control::kss::mxa::mxAWrapper;

namespace
{

constexpr int kAxisGroup = 1;
constexpr int kTelegramSize = 256;
constexpr int kTechFunctionCmdId = 35;
constexpr int kTechFunctionStart = 2;
constexpr int kTechFunctionCancel = 3;
// The read block keeps the link offline for its first 100 cycles
constexpr int kCyclesToOnline = 150;
constexpr int kCyclesToStart = 300;
// The driver's first-read bound, 5000 ms, in 4 ms mxA cycles
constexpr int kFirstReadBoundCycles = 1250;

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

class QuietEventHandler : public EventHandler
{
public:
  void OnSampling() override {}
  void OnError(const std::string &) override {}
};

bool Bit(const uint8_t * telegram, int byte, int bit) { return (telegram[byte] >> bit) & 1; }

TEST(MxaSendPort, ConfiguresDistinctPortsForSimultaneousRobots)
{
  using kuka::external::control::kss::Configuration;
  using kuka::external::control::kss::JointConfiguration;
  using kuka::external::control::kss::mxa::Robot;
  using os::core::udp::communication::Socket;
  using os::core::udp::communication::SocketAddress;

  Socket first_controller;
  Socket second_controller;
  ASSERT_GE(first_controller.Map(), 0);
  ASSERT_GE(second_controller.Map(), 0);
  ASSERT_EQ(first_controller.Bind(SocketAddress("127.0.0.2", 1336)), 0);
  ASSERT_EQ(second_controller.Bind(SocketAddress("127.0.0.3", 1336)), 0);

  Configuration first_config;
  first_config.kli_ip_address = "127.0.0.2";
  first_config.client_port = 0;
  first_config.mxa_client_port = 0;
  first_config.dof = 1;
  first_config.joint_configs.emplace_back("A1", JointConfiguration::Type::REVOLUTE, false);
  first_config.mxa_axis_group = std::make_shared<AxisGroupReservation>(1);

  Configuration second_config = first_config;
  second_config.kli_ip_address = "127.0.0.3";
  second_config.mxa_client_send_port = GetEphemeralUdpPort();
  second_config.mxa_axis_group = std::make_shared<AxisGroupReservation>(2);

  Robot first(first_config);
  Robot second(second_config);
  ASSERT_EQ(first.Setup().return_code, ReturnCode::OK);
  ASSERT_EQ(second.Setup().return_code, ReturnCode::OK);

  uint8_t telegram[kTelegramSize + 1] = {};
  SocketAddress sender;
  ASSERT_EQ(
    first_controller.ReceiveFromOrTimeout(
      std::chrono::seconds(2), sender, telegram, sizeof(telegram)),
    kTelegramSize);
  EXPECT_EQ(sender.Port(), 1335);
  ASSERT_EQ(
    second_controller.ReceiveFromOrTimeout(
      std::chrono::seconds(2), sender, telegram, sizeof(telegram)),
    kTelegramSize);
  EXPECT_EQ(sender.Port(), second_config.mxa_client_send_port);
}

TEST(MxaAxisGroup, ClientsUseIndependentStateAndSetupDoesNotResetOtherClients)
{
  auto first_slot = std::make_shared<AxisGroupReservation>(1);
  auto second_slot = std::make_shared<AxisGroupReservation>(2);
  ASSERT_TRUE(first_slot->IsValid());
  ASSERT_TRUE(second_slot->IsValid());
  Client first("127.0.0.1", GetEphemeralUdpPort(), first_slot);
  Client second("127.0.0.1", GetEphemeralUdpPort(), second_slot);

  auto & first_group = KRC_AXISGROUPREFARR[first_slot->Id()];
  auto & second_group = KRC_AXISGROUPREFARR[second_slot->Id()];
  uint8_t first_telegram[kTelegramSize] = {};
  uint8_t second_telegram[kTelegramSize] = {};
  second_telegram[2] = 1 << 6;
  first.mxa_wrapper_.getmxAOutput(first_telegram);
  second.mxa_wrapper_.getmxAOutput(second_telegram);
  second_group.COMMAND.ORDERID = 123;
  EXPECT_FALSE(first.mxa_wrapper_.brakeTestRequested());
  EXPECT_TRUE(second.mxa_wrapper_.brakeTestRequested());

  first_group.AUTEXTCONTROL.DRIVESON = true;
  second_group.AUTEXTCONTROL.DRIVESON = false;
  first.mxa_wrapper_.setmxAInput(first_telegram);
  second.mxa_wrapper_.setmxAInput(second_telegram);
  EXPECT_TRUE(Bit(first_telegram, 1, 6));
  EXPECT_FALSE(Bit(second_telegram, 1, 6));

  ASSERT_EQ(first.Setup().return_code, ReturnCode::OK);
  EXPECT_TRUE(second.mxa_wrapper_.brakeTestRequested());
  EXPECT_EQ(second_group.COMMAND.ORDERID, 123);
}

TEST(MxaAxisGroup, RejectsInvalidAndDuplicateReservations)
{
  EXPECT_FALSE(AxisGroupReservation(0).IsValid());
  EXPECT_FALSE(AxisGroupReservation(6).IsValid());
  auto slot = std::make_shared<AxisGroupReservation>(2);
  ASSERT_TRUE(slot->IsValid());
  auto duplicate = std::make_shared<AxisGroupReservation>(2);
  EXPECT_FALSE(duplicate->IsValid());
  Client first("127.0.0.1", GetEphemeralUdpPort(), slot);
  auto same_slot = std::make_unique<Client>("127.0.0.1", GetEphemeralUdpPort(), slot);
  ASSERT_EQ(same_slot->Setup().return_code, ReturnCode::OK);
  EXPECT_EQ(first.Setup().return_code, ReturnCode::ERROR);
  Client duplicate_slot("127.0.0.1", GetEphemeralUdpPort(), duplicate);
  EXPECT_EQ(duplicate_slot.Setup().return_code, ReturnCode::ERROR);

  same_slot.reset();
  KRC_AXISGROUPREFARR[1].AUTEXTSTATE.BRAKETEST_REQ_INT = false;
  KRC_AXISGROUPREFARR[2].AUTEXTSTATE.BRAKETEST_REQ_INT = true;
  EXPECT_TRUE(first.mxa_wrapper_.brakeTestRequested());
  EXPECT_EQ(first.Setup().return_code, ReturnCode::OK);
}

TEST(MxaAxisGroup, RejectsInvalidIndicesDuringConstruction)
{
  for (const int id : {-1, 0, 6, std::numeric_limits<int>::max()})
  {
    EXPECT_THROW(mxAWrapper wrapper(id), std::out_of_range);
    auto invalid_slot = std::make_shared<AxisGroupReservation>(id);
    EXPECT_THROW(
      Client client("127.0.0.1", GetEphemeralUdpPort(), invalid_slot), std::out_of_range);
  }
}

TEST(MxaAxisGroup, WrapperUsesItsConfiguredGroup)
{
  for (int id = 1; id <= 5; ++id)
  {
    for (int other = 1; other <= 5; ++other)
    {
      KRC_AXISGROUPREFARR[other].AUTEXTSTATE.BRAKETEST_REQ_INT = false;
      KRC_AXISGROUPREFARR[other].COMMAND.ORDERID = 0;
      KRC_AXISGROUPREFARR[other].COMMAND.COMMANDID = 0;
    }

    mxAWrapper wrapper(id);
    auto & group = KRC_AXISGROUPREFARR[id];
    auto & other_group = KRC_AXISGROUPREFARR[id == 5 ? 1 : id + 1];
    group.AUTEXTSTATE.BRAKETEST_REQ_INT = true;
    group.COMMAND.ORDERID = 42;
    EXPECT_TRUE(wrapper.brakeTestRequested());
    EXPECT_TRUE(wrapper.commandSlotOccupied());

    group.AUTEXTSTATE.BRAKETEST_REQ_INT = false;
    group.COMMAND.ORDERID = 0;
    other_group.AUTEXTSTATE.BRAKETEST_REQ_INT = true;
    other_group.COMMAND.ORDERID = 42;
    EXPECT_FALSE(wrapper.brakeTestRequested());
    EXPECT_FALSE(wrapper.commandSlotOccupied());
    EXPECT_NO_THROW(wrapper.mxACycle());
  }
}

TEST(MxaAxisGroup, ReservationAndOrderCounterSurviveClientRecreation)
{
  const int port = GetEphemeralUdpPort();
  auto slot = std::make_shared<AxisGroupReservation>(2);
  ASSERT_TRUE(slot->IsValid());
  {
    Client first("127.0.0.1", port, slot);
    ASSERT_EQ(first.Setup().return_code, ReturnCode::OK);
    first.stop_requested_ = true;
    first.keep_alive_thread_.join();
    KRC_AXISGROUPREFARR[slot->Id()].LASTORDERID = 4321;
  }
  EXPECT_FALSE(AxisGroupReservation(2).IsValid());
  {
    Client reconnected("127.0.0.1", port, slot);
    ASSERT_EQ(reconnected.Setup().return_code, ReturnCode::OK);
    EXPECT_EQ(KRC_AXISGROUPREFARR[slot->Id()].LASTORDERID, 4321);
  }
  {
    Client reconnected_after_shutdown("127.0.0.1", port, slot);
    EXPECT_EQ(reconnected_after_shutdown.Setup().return_code, ReturnCode::OK);
  }
  slot.reset();
  EXPECT_TRUE(AxisGroupReservation(2).IsValid());
}

void SetBit(uint8_t * telegram, int byte, int bit, bool value)
{
  telegram[byte] = value ? (telegram[byte] | (1 << bit)) : (telegram[byte] & ~(1 << bit));
}

void PutDint(uint8_t * telegram, int byte, int32_t value)
{
  std::memcpy(telegram + byte, &value, sizeof(value));
}

struct Command
{
  int order_id;
  int command_id;
  int tech_function;
};

constexpr int kOrderStateActive = 5;
constexpr int kOrderStateDone = 6;
constexpr int kOrderStateAborted = 8;
constexpr int kStateReturnSlots = 10;

// Models the KRC at telegram level, including the "General motion enable" stop message
class FakeKrc
{
public:
  bool dispatcher_active = false;
  bool drives_powered = true;
  bool motion_enable_message = false;
  // A $CORRECTION stop: confirming does not clear it, only a program reset does
  bool correction_stop = false;
  bool rsi_running = false;
  std::vector<Command> commands;
  std::vector<std::vector<uint8_t>> sent;

  struct OrderState
  {
    int order_id;
    int state;
  };
  // Simulated state return table, newest last
  std::vector<OrderState> state_return;

  void ReportOrder(int order_id, int state)
  {
    for (auto & entry : state_return)
    {
      if (entry.order_id == order_id)
      {
        entry.state = state;
        return;
      }
    }
    state_return.push_back({order_id, state});
    if (state_return.size() > kStateReturnSlots)
    {
      state_return.erase(state_return.begin());
    }
  }

  void FillTelegram(uint8_t * in)
  {
    std::memset(in, 0, kTelegramSize);
    heartbeat_ = heartbeat_ % 250 + 1;
    SetBit(in, 0, 0, true);  // RC_RDY1
    SetBit(in, 0, 1, true);  // ALARM_STOP
    SetBit(in, 0, 2, true);  // USER_SAFE
    SetBit(in, 0, 3, drives_powered);
    SetBit(in, 0, 4, true);  // ROB_CAL
    SetBit(in, 0, 6, motion_enable_message || correction_stop);
    SetBit(in, 1, 1, dispatcher_active);
    SetBit(in, 2, 4, true);  // EXT
    in[4] = heartbeat_;
    in[59] = heartbeat_;
    for (std::size_t i = 0; i < state_return.size(); i++)
    {
      PutDint(in, 8 + 4 * static_cast<int>(i), state_return[i].order_id);
      in[48 + i] = static_cast<uint8_t>(state_return[i].state);
    }

    const auto & command = KRC_AXISGROUPREFARR[kAxisGroup].COMMAND;
    if (command.ORDERID == 0)
    {
      return;
    }
    if (command.ORDERID != last_order_id_)
    {
      last_order_id_ = command.ORDERID;
      const int tech_function = command.COMMANDID == kTechFunctionCmdId ? command.CMDPARINT[41] : 0;
      commands.push_back({command.ORDERID, command.COMMANDID, tech_function});
      Execute(command.ORDERID, tech_function);
    }
    PutDint(in, 178, command.ORDERID);
    PutDint(in, 182, command.COMMANDID);
    PutDint(in, 186, command.ORDERID ^ command.COMMANDID);
  }

  void ReadTelegram(const uint8_t * out)
  {
    sent.emplace_back(out, out + kTelegramSize);
    const bool move_enable = Bit(out, 1, 3);
    if (!move_enable)
    {
      motion_enable_message = true;
    }
    else if (Bit(out, 1, 4) && !confirm_last_)
    {
      motion_enable_message = false;
    }
    // The KRC confirms on the rising edge
    confirm_last_ = Bit(out, 1, 4);
    if (Bit(out, 1, 6))
    {
      drives_powered = true;
    }
    if (!Bit(out, 1, 5))
    {
      drives_powered = false;
    }
    if (
      Bit(out, 4, 0) && !motion_enable_message && !correction_stop && drives_powered && move_enable)
    {
      dispatcher_active = true;
    }
  }

  // A link drop stops the robot: the dispatcher is deselected and motion enable is lost
  void DropLink()
  {
    AbortRsi();
    dispatcher_active = false;
    motion_enable_message = true;
  }

  // As on hardware after a link drop during RSI: the dispatcher is halted, not deselected
  void StopByCorrection()
  {
    DropLink();
    correction_stop = true;
  }

private:
  void Execute(int order_id, int tech_function)
  {
    if (tech_function == kTechFunctionCancel)
    {
      AbortRsi();
      dispatcher_active = false;
      correction_stop = false;
      ReportOrder(order_id, kOrderStateDone);
    }
    else if (tech_function == kTechFunctionStart)
    {
      if (dispatcher_active)
      {
        rsi_running = true;
        rsi_order_ = order_id;
        ReportOrder(order_id, kOrderStateActive);
      }
    }
    else
    {
      ReportOrder(order_id, kOrderStateDone);
    }
  }

  void AbortRsi()
  {
    if (rsi_running)
    {
      ReportOrder(rsi_order_, kOrderStateAborted);
    }
    rsi_running = false;
  }

  int rsi_order_ = 0;
  bool confirm_last_ = false;
  int heartbeat_ = 0;
  int last_order_id_ = 0;
};

// The mxA part of one keep-alive cycle, fed by the fake KRC
class Link
{
public:
  Link(Client & client, FakeKrc & krc, int first_tick)
  : client_(client), krc_(krc), tick_(first_tick)
  {
  }

  void Cycle()
  {
    krc_.FillTelegram(in_);
    auto & wrapper = client_.mxa_wrapper_;
    wrapper.getmxAOutput(in_);
    wrapper.mxACycle();
    if (tick_ <= Client::kInitTimeoutTicks + 1)
    {
      wrapper.resetErrors();
      tick_++;
    }
    client_.AdvanceOperation();
    wrapper.setmxAInput(out_);
    krc_.ReadTelegram(out_);
  }

  void Cycles(int count)
  {
    for (int i = 0; i < count; i++)
    {
      Cycle();
    }
  }

private:
  Client & client_;
  FakeKrc & krc_;
  int tick_;
  uint8_t in_[kTelegramSize] = {};
  uint8_t out_[kTelegramSize] = {};
};

std::unique_ptr<Client> MakeClient()
{
  auto client = std::make_unique<Client>("127.0.0.1", GetEphemeralUdpPort());
  client->RegisterEventHandler(std::make_unique<QuietEventHandler>());
  // The keep-alive thread never receives here, so the test runs every cycle
  EXPECT_EQ(client->Setup().return_code, ReturnCode::OK);
  return client;
}

void StartRsi(Client & client)
{
  client.StartRSI(ControlMode::JOINT_POSITION_CONTROL, CycleTime::RSI_4MS);
}

void CancelRsi(Client & client, Link & link)
{
  ASSERT_EQ(client.RequestRsiCancel().return_code, ReturnCode::OK);
  link.Cycles(Client::kRsiCancelHoldCycles + 10);
  ASSERT_TRUE(client.IsRsiCancelled());
}

// As on hardware: RSI running, link drop, cancel once the link is back, a latched error
void RunClientIntoTheStuckState(FakeKrc & krc)
{
  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);
  StartRsi(*client);
  link.Cycles(kCyclesToStart);
  ASSERT_TRUE(krc.dispatcher_active);
  ASSERT_EQ(krc.commands.back().tech_function, kTechFunctionStart);

  krc.DropLink();
  ASSERT_NO_FATAL_FAILURE(CancelRsi(*client, link));
  ASSERT_EQ(krc.commands.back().tech_function, kTechFunctionCancel);

  // As logged on hardware after a failed dispatcher start
  KRC_AXISGROUPREFARR[kAxisGroup].INTFBERRORID = 529;
}

int LastOrderId(const FakeKrc & krc);

// Order ids, the echoed state return ids and the checksum may differ, nothing else
std::vector<uint8_t> WithoutOrderIds(std::vector<uint8_t> telegram)
{
  for (std::size_t byte = 0; byte < telegram.size(); byte++)
  {
    const bool state_return_id = byte >= 12 && byte < 52;
    const bool order_id_or_checksum = byte >= 64 && byte < 74 && byte != 68 && byte != 69;
    if (state_return_id || order_id_or_checksum)
    {
      telegram[byte] = 0;
    }
  }
  return telegram;
}

int FirstOrderId(const FakeKrc & krc)
{
  return krc.commands.empty() ? 0 : krc.commands[0].order_id;
}

}  // namespace

TEST(MxaReconnect, NewClientSendsWhatANewProcessSends)
{
  FakeKrc fresh_krc;
  fresh_krc.DropLink();
  {
    auto client = MakeClient();
    Link(*client, fresh_krc, 1).Cycles(kCyclesToStart);
  }

  FakeKrc stuck_krc;
  RunClientIntoTheStuckState(stuck_krc);
  FakeKrc reconnect_krc;
  reconnect_krc.DropLink();
  {
    auto client = MakeClient();
    Link(*client, reconnect_krc, 1).Cycles(kCyclesToStart);
  }

  ASSERT_EQ(reconnect_krc.sent.size(), fresh_krc.sent.size());
  EXPECT_GT(FirstOrderId(reconnect_krc), LastOrderId(stuck_krc)) << "an order id was reused";
  for (std::size_t i = 0; i < fresh_krc.sent.size(); i++)
  {
    ASSERT_EQ(WithoutOrderIds(reconnect_krc.sent[i]), WithoutOrderIds(fresh_krc.sent[i]))
      << "telegram " << i << " differs";
  }
}

// The early message reset is skipped when the first telegram arrives late
TEST(MxaReconnect, LatchedErrorOfTheLastClientDoesNotHoldMoveEnableOff)
{
  FakeKrc krc;
  RunClientIntoTheStuckState(krc);
  krc.sent.clear();

  auto client = MakeClient();
  Link link(*client, krc, Client::kInitTimeoutTicks + 2);
  link.Cycles(kCyclesToStart);

  ASSERT_TRUE(client->mxa_wrapper_.isInitialized());
  for (std::size_t i = kCyclesToOnline; i < krc.sent.size(); i++)
  {
    ASSERT_TRUE(Bit(krc.sent[i].data(), 1, 3)) << "MOVE_ENABLE off in telegram " << i;
  }
}

TEST(MxaReconnect, StartAfterTheStuckClientRunsTheFullAutoStart)
{
  FakeKrc krc;
  RunClientIntoTheStuckState(krc);
  krc.commands.clear();
  krc.sent.clear();

  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);
  ASSERT_FALSE(krc.dispatcher_active);
  const std::size_t start = krc.sent.size();
  StartRsi(*client);
  link.Cycles(kCyclesToStart);

  int confirm = -1;
  int reset = -1;
  for (std::size_t i = start; i < krc.sent.size(); i++)
  {
    const auto * telegram = krc.sent[i].data();
    EXPECT_FALSE(Bit(telegram, 1, 2)) << "EXT_START in telegram " << i;
    if (confirm < 0 && Bit(telegram, 1, 4) && Bit(telegram, 1, 3))
    {
      confirm = static_cast<int>(i);
    }
    if (reset < 0 && Bit(telegram, 4, 0))
    {
      reset = static_cast<int>(i);
    }
  }
  ASSERT_GE(confirm, 0) << "the stop message was never confirmed with MOVE_ENABLE on";
  ASSERT_GT(reset, confirm);
  EXPECT_TRUE(krc.drives_powered);
  EXPECT_TRUE(krc.dispatcher_active);
  ASSERT_FALSE(krc.commands.empty());
  EXPECT_EQ(krc.commands.back().tech_function, kTechFunctionStart);
  {
    std::lock_guard<std::mutex> lock(client->state_mutex_);
    EXPECT_TRUE(std::holds_alternative<Client::RsiProgram>(client->operation_));
  }
  CancelRsi(*client, link);
}

namespace
{

struct StartResult
{
  int cancel_cycle = -1;
  int start_cycle = -1;
};

// Cycles until the RSI start command reaches the KRC, within the driver's first-read bound
StartResult RunStart(Client & client, Link & link, FakeKrc & krc)
{
  const std::size_t known = krc.commands.size();
  StartResult result;
  StartRsi(client);
  for (int i = 0; i < kFirstReadBoundCycles && result.start_cycle < 0; i++)
  {
    link.Cycle();
    for (std::size_t c = known; c < krc.commands.size(); c++)
    {
      if (krc.commands[c].tech_function == kTechFunctionCancel && result.cancel_cycle < 0)
      {
        result.cancel_cycle = i;
      }
      if (krc.commands[c].tech_function == kTechFunctionStart && krc.rsi_running)
      {
        result.start_cycle = i;
      }
    }
  }
  return result;
}

bool ExtStartSent(const FakeKrc & krc)
{
  for (const auto & telegram : krc.sent)
  {
    if (Bit(telegram.data(), 1, 2))
    {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(MxaCorrectionStop, FirstStartOfANewLinkResetsTheHaltedProgram)
{
  FakeKrc krc;
  krc.StopByCorrection();
  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);

  const auto result = RunStart(*client, link, krc);

  ASSERT_GE(result.start_cycle, 0) << "no start within the bound, KRC_AUTOSTART state "
                                   << client->mxa_wrapper_.mxa_auto_start_.State();
  ASSERT_GE(result.cancel_cycle, 0);
  EXPECT_LT(result.cancel_cycle, result.start_cycle);
  EXPECT_LT(result.start_cycle, Client::kStopMessageConfirmCycles) << "reset only by the fallback";
  EXPECT_TRUE(krc.dispatcher_active);
  EXPECT_FALSE(krc.correction_stop);
  EXPECT_FALSE(ExtStartSent(krc));
  CancelRsi(*client, link);
}

TEST(MxaCorrectionStop, StopMessageThatOutlivesTheConfirmIsResetOnce)
{
  FakeKrc krc;
  krc.DropLink();
  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);
  ASSERT_GE(RunStart(*client, link, krc).start_cycle, 0);
  ASSERT_NO_FATAL_FAILURE(CancelRsi(*client, link));

  // Raised with the link up, so nothing but the stuck confirm reveals it
  krc.StopByCorrection();
  link.Cycles(10);
  const std::size_t known = krc.commands.size();
  const auto result = RunStart(*client, link, krc);

  ASSERT_GE(result.start_cycle, 0) << "no start within the bound, KRC_AUTOSTART state "
                                   << client->mxa_wrapper_.mxa_auto_start_.State();
  ASSERT_GE(result.cancel_cycle, 0);
  int cancels = 0;
  for (std::size_t c = known; c < krc.commands.size(); c++)
  {
    cancels += krc.commands[c].tech_function == kTechFunctionCancel ? 1 : 0;
  }
  EXPECT_EQ(cancels, 1);
  EXPECT_TRUE(krc.dispatcher_active);
  EXPECT_FALSE(ExtStartSent(krc));
  CancelRsi(*client, link);
}

TEST(MxaCorrectionStop, LostLinkArmsAResetBeforeTheNextStart)
{
  const int port = GetEphemeralUdpPort();
  Client client("127.0.0.1", port);
  client.RegisterEventHandler(std::make_unique<QuietEventHandler>());
  ASSERT_EQ(client.Setup().return_code, ReturnCode::OK);
  client.reset_before_start_ = false;

  // One telegram brings the link up; the silence after it is the loss
  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  uint8_t telegram[kTelegramSize] = {};
  sendto(fd, telegram, sizeof(telegram), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  close(fd);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!client.reset_before_start_ && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(client.reset_before_start_);
}

namespace
{

int LastOrderId(const FakeKrc & krc)
{
  return krc.commands.empty() ? 0 : krc.commands.back().order_id;
}

}  // namespace

// As on hardware: the last link's RSI start was aborted by a drop, and a new client starts
TEST(MxaOrderIds, ReconnectInTheSameProcessDoesNotReuseAnAbortedOrder)
{
  FakeKrc krc;
  krc.DropLink();
  {
    auto client = MakeClient();
    Link link(*client, krc, 1);
    link.Cycles(kCyclesToStart);
    ASSERT_GE(RunStart(*client, link, krc).start_cycle, 0);
    krc.StopByCorrection();
    // Simulate the old client disappearing without a graceful cancellation.
    client->stop_requested_ = true;
    client->keep_alive_thread_.join();
  }
  const int aborted = LastOrderId(krc);
  ASSERT_FALSE(krc.rsi_running);

  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);
  const auto result = RunStart(*client, link, krc);

  ASSERT_GE(result.start_cycle, 0) << "the RSI start never ran";
  EXPECT_GT(LastOrderId(krc), aborted);
  CancelRsi(*client, link);
}

TEST(MxaOrderIds, ReturnedStatesDoNotChangeTheClientCounter)
{
  FakeKrc krc;
  krc.ReportOrder(500, kOrderStateDone);
  KRC_AXISGROUPREFARR[kAxisGroup].LASTORDERID = 0;

  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycle();
  EXPECT_EQ(KRC_AXISGROUPREFARR[kAxisGroup].CMDSTATE.STATERETURN[1].SR_ORDERID, 500);
  EXPECT_EQ(KRC_AXISGROUPREFARR[kAxisGroup].LASTORDERID, 0);
}

TEST(MxaOrderIds, PreservedCounterWraps)
{
  FakeKrc krc;
  krc.DropLink();
  KRC_AXISGROUPREFARR[kAxisGroup].LASTORDERID = 2147483645;

  auto client = MakeClient();
  Link link(*client, krc, 1);
  link.Cycles(kCyclesToStart);
  const auto result = RunStart(*client, link, krc);

  ASSERT_GE(result.start_cycle, 0);
  EXPECT_EQ(krc.commands.front().order_id, 2147483646);
  EXPECT_EQ(LastOrderId(krc), static_cast<int>(krc.commands.size()) - 1);
  CancelRsi(*client, link);
}

// Built over dirty memory, as a Client on a reused heap block is
TEST(MxaTelegram, BitsNoBlockWritesAreSentAsZero)
{
  alignas(Client) unsigned char storage[sizeof(Client)];
  std::memset(storage, 0xFF, sizeof(storage));
  auto * client = new (storage) Client("127.0.0.1", GetEphemeralUdpPort());

  for (std::size_t i = 0; i < kTelegramSize; i++)
  {
    ASSERT_EQ(client->write_buffer_[i], 0) << "write byte " << i;
    ASSERT_EQ(client->read_buffer_[i], 0) << "read byte " << i;
  }
  client->mxa_wrapper_.setmxAInput(client->write_buffer_);
  const uint8_t * telegram = client->write_buffer_;
  EXPECT_EQ(telegram[2] & 0x7E, 0) << "byte 2 bits 1-6";
  EXPECT_EQ(telegram[3], 0);
  EXPECT_FALSE(Bit(telegram, 4, 6));
  EXPECT_EQ(telegram[6], 0);
  EXPECT_EQ(telegram[7], 0);
  client->~Client();
}
