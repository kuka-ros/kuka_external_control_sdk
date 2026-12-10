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

#include <stdexcept>
#include <string>

#include "kuka/external-control-sdk/kss/robot.h"

namespace kuka::external::control::kss
{

TEST(RobotFactory, LegacyNumericEkiSelectionReportsMigration)
{
  Configuration config;
  config.installed_interface = static_cast<Configuration::InstalledInterface>(2);

  try
  {
    const Robot robot{config};
    FAIL() << "The KUKA factory accepted the legacy EKI interface";
  }
  catch (const std::runtime_error & error)
  {
    EXPECT_NE(
      std::string(error.what()).find("kuka_external_control_sdk_iiqka2_eki_rsi"), std::string::npos);
  }
}

}  // namespace kuka::external::control::kss
