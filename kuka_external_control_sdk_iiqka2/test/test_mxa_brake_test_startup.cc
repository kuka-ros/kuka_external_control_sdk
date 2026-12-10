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

#include <gtest/gtest.h>

#include <future>

#define private public
#include "kuka/external-control-sdk/kss/mxa/client.h"
#undef private

using kuka::external::control::ControlMode;
using kuka::external::control::ReturnCode;
using kuka::external::control::kss::BrakeTestState;
using kuka::external::control::kss::CycleTime;
using kuka::external::control::kss::mxa::BLOCKRESULT;
using kuka::external::control::kss::mxa::BLOCKSTATE;
using kuka::external::control::kss::mxa::Client;

class MxaClientSetup : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_GE(occupied_socket_.Map(), 0);
    ASSERT_EQ(occupied_socket_.Bind(os::core::udp::communication::SocketAddress(0)), 0);
    sockaddr_in address{};
    socklen_t size = sizeof(address);
    ASSERT_EQ(
      getsockname(occupied_socket_.GetSocketFd(), reinterpret_cast<sockaddr *>(&address), &size),
      0);
    occupied_port_ = ntohs(address.sin_port);
  }

  os::core::udp::communication::Socket occupied_socket_;
  int occupied_port_ = 0;
};

TEST_F(MxaClientSetup, ReportsPublisherSocketFailure)
{
  using namespace os::core::udp::communication;
  Client client("127.0.0.1", 1);
  client.udp_publisher_ = std::make_unique<Publisher>(
    SocketAddress("127.0.0.1", 1336), SocketAddress(occupied_port_), false);
  const auto status = client.Setup();
  EXPECT_EQ(status.return_code, ReturnCode::ERROR);
  EXPECT_STREQ(status.message, "UDP publisher setup failed with code -1");
}

TEST_F(MxaClientSetup, ReportsSubscriberSocketFailure)
{
  using namespace os::core::udp::communication;
  Client client("127.0.0.1", occupied_port_);
  client.udp_publisher_ =
    std::make_unique<Publisher>(SocketAddress("127.0.0.1", 1336), SocketAddress(0), false);
  const auto status = client.Setup();
  EXPECT_EQ(status.return_code, ReturnCode::ERROR);
  EXPECT_STREQ(status.message, "UDP subscriber setup failed with code -1");
}

class MxaImpedanceRequest : public testing::TestWithParam<bool>
{
};

TEST_P(MxaImpedanceRequest, RejectsOverlapUntilFirstCallerConsumesResult)
{
  const bool first_request_finished = GetParam();
  Client client("127.0.0.1", 1);
  client.set_impedance_requested_ = !first_request_finished;
  client.set_impedance_finished_ = first_request_finished;
  client.impedance_stiffness_ = {10.0f};

  auto second_request =
    std::async(std::launch::async, [&client] { return client.SetImpedance({20.0}, {0.5}); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (second_request.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
  {
    std::lock_guard<std::mutex> lock(client.set_impedance_mutex_);
    if (
      client.impedance_stiffness_.front() == 20.0f || std::chrono::steady_clock::now() >= deadline)
    {
      ADD_FAILURE() << "Overlapping request did not reject promptly";
      client.set_impedance_requested_ = false;
      client.set_impedance_finished_ = true;
      client.set_impedance_result_ = ReturnCode::OK;
      client.set_impedance_finished_cv_.notify_one();
      break;
    }
  }

  const auto result = second_request.get();
  EXPECT_EQ(result.return_code, ReturnCode::ERROR);
  EXPECT_STREQ(result.message, "Another impedance request is in progress");
  EXPECT_EQ(client.impedance_stiffness_, std::vector<float>{10.0f});
}

#ifdef INSTANTIATE_TEST_SUITE_P
INSTANTIATE_TEST_SUITE_P(PendingOrCompleted, MxaImpedanceRequest, testing::Bool());
#else
INSTANTIATE_TEST_CASE_P(PendingOrCompleted, MxaImpedanceRequest, testing::Bool());
#endif

TEST(MxaImpedanceConnection, RejectsRequestsWhileDisconnected)
{
  Client client("127.0.0.1", 1);

  const auto result = client.SetImpedance({20.0}, {0.5});
  EXPECT_EQ(result.return_code, ReturnCode::ERROR);
  EXPECT_STREQ(result.message, "Cannot set impedance while mxA is disconnected");
  EXPECT_FALSE(client.set_impedance_requested_);
}

TEST(MxaImpedanceConnection, FailsPendingRequestOnDisconnect)
{
  Client client("127.0.0.1", 1);
  client.ProcessImpedance(true);
  auto request =
    std::async(std::launch::async, [&client] { return client.SetImpedance({20.0}, {0.5}); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  bool pending = false;
  while (!pending && std::chrono::steady_clock::now() < deadline)
  {
    {
      std::lock_guard<std::mutex> lock(client.set_impedance_mutex_);
      pending = client.set_impedance_requested_;
    }
    if (!pending)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  ASSERT_TRUE(pending);

  auto & block = client.mxa_wrapper_.mxa_tech_function_s_;
  auto & command = KRC_AXISGROUPREFARR[block.AXISGROUPIDX].COMMAND;
  block.TECHFUNCTIONID = 4;
  block.PARAMETERCOUNT = 2;
  block.EXECUTECMD = true;
  command.COMMANDID = 35;
  command.CMDPARINT[41] = 4;
  EXPECT_TRUE(client.ProcessImpedance(false));
  ASSERT_EQ(request.wait_for(std::chrono::milliseconds(500)), std::future_status::ready);
  const auto result = request.get();
  EXPECT_EQ(result.return_code, ReturnCode::TIMEOUT);
  EXPECT_STREQ(result.message, "Lost mxA connection while setting impedance");
  EXPECT_FALSE(client.set_impedance_requested_);
  client.ProcessImpedance(true);
  EXPECT_FALSE(block.EXECUTECMD);
  EXPECT_EQ(command.COMMANDID, 0);
}

TEST(MxaImpedanceConnection, WithdrawsRequestWhenAcknowledgementTimesOut)
{
  Client client("127.0.0.1", 1);
  client.ProcessImpedance(true);

  const auto result = client.SetImpedance({20.0}, {0.5});
  EXPECT_EQ(result.return_code, ReturnCode::TIMEOUT);
  EXPECT_STREQ(result.message, "Timed out waiting for mxA impedance acknowledgement");

  client.ProcessImpedance(true);
  EXPECT_FALSE(client.mxa_wrapper_.mxa_tech_function_s_.EXECUTECMD);
}

TEST(MxaBrakeTestStartup, FailureIsLatchedAndCanBeResetAndRetried)
{
  Client client("127.0.0.1", 1);
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::ACTIVE));
  ASSERT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::PREPARING);
  EXPECT_EQ(client.RequestBrakeTest().return_code, ReturnCode::WARN);
  client.ResetBrakeTestStatus();
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::PREPARING);

  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(527));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_EQ(client.GetBrakeTestStatus().error_code, 527);
  EXPECT_TRUE(client.start_cmd_dispatcher_);
  EXPECT_TRUE(client.cancel_requested_);

  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::DONE));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_EQ(client.GetBrakeTestStatus().error_code, 527);

  client.ResetBrakeTestStatus();
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::IDLE);
  EXPECT_EQ(client.GetBrakeTestStatus().error_code, 0);
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(527));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::IDLE);
  EXPECT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(527));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_EQ(client.GetBrakeTestStatus().error_code, 527);
}

TEST(MxaBrakeTestStartup, WaitsForDoneEvenWhenServerIsActive)
{
  Client client("127.0.0.1", 1);
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  auto & axis_group = KRC_AXISGROUPREFARR[client.mxa_wrapper_.mxa_aut_ext_.AXISGROUPIDX];
  axis_group.AUTEXTSTATE.PRO_ACT = true;
  client.mxa_wrapper_.mxa_aut_ext_.OnCycle();
  ASSERT_TRUE(client.mxa_wrapper_.isServerActive());

  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::ACTIVE));
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::ACTIVE));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::PREPARING);
  EXPECT_EQ(client.mxa_wrapper_.mxa_write_sys_var_.INDEX, 0);

  client.start_cmd_dispatcher_ = false;
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::DONE));
  EXPECT_EQ(client.mxa_wrapper_.mxa_write_sys_var_.INDEX, 4);
  axis_group.AUTEXTSTATE.PRO_ACT = false;
}

TEST(MxaBrakeTestStartup, StaleStartupResultDoesNotOverwriteNewRequest)
{
  Client client("127.0.0.1", 1);
  const auto previous_status = client.GetBrakeTestStatus();
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  client.UpdateBrakeTestStatus(previous_status, BLOCKRESULT(527));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::REQUESTED);
}

TEST(MxaBrakeTestStartup, WaitsForActiveServerAfterStartupCompletes)
{
  Client client("127.0.0.1", 1);
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::ACTIVE));
  client.start_cmd_dispatcher_ = false;
  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(BLOCKSTATE::DONE));
  EXPECT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::PREPARING);
  EXPECT_EQ(client.mxa_wrapper_.mxa_write_sys_var_.INDEX, 0);
}

TEST(MxaBrakeTestStartup, RsiStartWaitsForCleanupEvenAfterStatusReset)
{
  Client client("127.0.0.1", 1);
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  EXPECT_EQ(
    client.StartRSI(ControlMode::UNSPECIFIED, CycleTime::UNSPECIFIED).return_code,
    ReturnCode::ERROR);

  client.UpdateBrakeTestStatus(client.GetBrakeTestStatus(), BLOCKRESULT(527));
  ASSERT_EQ(client.GetBrakeTestStatus().state, BrakeTestState::ERROR);
  EXPECT_EQ(
    client.StartRSI(ControlMode::UNSPECIFIED, CycleTime::UNSPECIFIED).return_code,
    ReturnCode::ERROR);
  client.ResetBrakeTestStatus();
  EXPECT_EQ(
    client.StartRSI(ControlMode::UNSPECIFIED, CycleTime::UNSPECIFIED).return_code,
    ReturnCode::ERROR);
  EXPECT_FALSE(client.start_rsi_);
  EXPECT_FALSE(client.rsi_started_);

  client.SetToCancelled();
  EXPECT_EQ(
    client.StartRSI(ControlMode::UNSPECIFIED, CycleTime::UNSPECIFIED).return_code,
    ReturnCode::WARN);
  EXPECT_TRUE(client.start_rsi_);
  client.ResetRSI();
}

TEST(MxaBrakeTestStartup, StaleBrakeTestResultCannotCancelNewRsiStart)
{
  Client client("127.0.0.1", 1);
  ASSERT_EQ(client.RequestBrakeTest().return_code, ReturnCode::OK);
  const auto pending_status = client.GetBrakeTestStatus();
  client.UpdateBrakeTestStatus(pending_status, BLOCKRESULT(527));
  client.SetToCancelled();
  client.ResetBrakeTestStatus();
  ASSERT_EQ(
    client.StartRSI(ControlMode::UNSPECIFIED, CycleTime::UNSPECIFIED).return_code,
    ReturnCode::WARN);

  client.UpdateBrakeTestStatus(pending_status, BLOCKRESULT(527));
  EXPECT_FALSE(client.cancel_requested_);
  EXPECT_TRUE(client.start_rsi_);
  client.ResetRSI();
}
