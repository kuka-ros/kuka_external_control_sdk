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

#ifndef KUKA__EXTERNAL_CONTROL_SDK__KSS__BRAKE_TEST_H_
#define KUKA__EXTERNAL_CONTROL_SDK__KSS__BRAKE_TEST_H_

#include <cstdint>
#include <string_view>

namespace kuka::external::control::kss
{

enum class BrakeTestState : uint8_t
{
  IDLE,
  REQUESTED,
  PREPARING,
  RUNNING,
  SUCCEEDED,
  WARNING,
  FAILED,
  ABORTED,
  ERROR
};

constexpr std::string_view BrakeTestStateToString(BrakeTestState state)
{
  switch (state)
  {
    case BrakeTestState::IDLE:
      return "idle";
    case BrakeTestState::REQUESTED:
      return "requested";
    case BrakeTestState::PREPARING:
      return "preparing";
    case BrakeTestState::RUNNING:
      return "running";
    case BrakeTestState::SUCCEEDED:
      return "succeeded";
    case BrakeTestState::WARNING:
      return "completed with a warning";
    case BrakeTestState::FAILED:
      return "failed";
    case BrakeTestState::ABORTED:
      return "aborted";
    case BrakeTestState::ERROR:
      return "error";
  }
  return "unknown";
}

constexpr bool IsFinished(BrakeTestState state)
{
  return state == BrakeTestState::SUCCEEDED || state == BrakeTestState::WARNING ||
         state == BrakeTestState::FAILED || state == BrakeTestState::ABORTED ||
         state == BrakeTestState::ERROR;
}

constexpr bool IsPending(BrakeTestState state)
{
  return state == BrakeTestState::REQUESTED || state == BrakeTestState::PREPARING ||
         state == BrakeTestState::RUNNING;
}

struct BrakeTestStatus
{
  BrakeTestState state = BrakeTestState::IDLE;
  int error_code = 0;
};

}  // namespace kuka::external::control::kss

#endif  // KUKA__EXTERNAL_CONTROL_SDK__KSS__BRAKE_TEST_H_
