// Copyright 2026 Daniel Glavas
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

// Implements ScanPlanGate (see scan_plan_gate.hpp).

#include "ultrasound_scan_execution/scan_plan_gate.hpp"

namespace ultrasound_scan_execution
{

void ScanPlanGate::on_new_poses()
{
  has_poses_ = true;
  // Remember that a valid plan was dropped, so /scan/execute can say why it is refused.
  if (has_valid_plan_) {
    poses_changed_since_plan_ = true;
  }
  has_valid_plan_ = false;
}

void ScanPlanGate::on_planning_started()
{
  is_planning_ = true;
}

void ScanPlanGate::on_plan_succeeded()
{
  is_planning_ = false;
  has_valid_plan_ = true;
  poses_changed_since_plan_ = false;
}

void ScanPlanGate::on_plan_failed()
{
  is_planning_ = false;
  has_valid_plan_ = false;
  poses_changed_since_plan_ = false;
}

std::string ScanPlanGate::plan_refusal_reason() const
{
  if (is_executing_) {
    return "a motion is running; wait for it to finish or call /scan/abort";
  }
  if (is_planning_) {
    return "a plan is already being made";
  }
  if (!has_poses_) {
    return "no poses received on /scan/path_poses yet";
  }
  return "";
}

std::string ScanPlanGate::execute_refusal_reason() const
{
  if (is_executing_) {
    return "a motion is already running";
  }
  if (is_planning_) {
    return "a plan is being made; wait for /scan/plan to answer";
  }
  if (!has_valid_plan_) {
    if (poses_changed_since_plan_) {
      return "the poses changed since the last plan; call /scan/plan first";
    }
    return "no valid plan; call /scan/plan first";
  }
  return "";
}

void ScanPlanGate::on_execution_started()
{
  is_executing_ = true;
}

void ScanPlanGate::on_execution_finished()
{
  is_executing_ = false;
  // The plan starts at the robot state of planning, which is gone after a motion.
  has_valid_plan_ = false;
  poses_changed_since_plan_ = false;
}

bool ScanPlanGate::is_executing() const
{
  return is_executing_;
}

bool ScanPlanGate::is_planning() const
{
  return is_planning_;
}

}  // namespace ultrasound_scan_execution
