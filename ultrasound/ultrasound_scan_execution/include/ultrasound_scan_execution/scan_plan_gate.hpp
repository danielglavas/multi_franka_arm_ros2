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

// Declares ScanPlanGate: the small state machine that decides when /scan/plan and /scan/execute
// are allowed. It has no ROS and no MoveIt in it, so the safety rules can be unit tested alone.

#ifndef ULTRASOUND_SCAN_EXECUTION__SCAN_PLAN_GATE_HPP_
#define ULTRASOUND_SCAN_EXECUTION__SCAN_PLAN_GATE_HPP_

#include <string>

namespace ultrasound_scan_execution
{

/// Rules that decide when planning and execution are allowed. Not thread-safe by itself; the
/// node guards it with a mutex.
///
/// The rules in short: a plan is only valid for the pose list it was made from, and a plan can be
/// executed once. While a motion runs, neither a new plan nor a second execution is allowed. While
/// a plan is being made, neither a second plan nor an execution is allowed (MoveGroupInterface is
/// not thread-safe, so planning and execution must never overlap).
class ScanPlanGate
{
public:
  /// A new pose list was stored: any stored plan becomes invalid.
  void on_new_poses();

  /// Planning starts. Precondition: plan_refusal_reason() is empty.
  void on_planning_started();

  /// A plan for the current poses passed all checks. Also ends the planning state.
  void on_plan_succeeded();

  /// Planning failed: no valid plan. Also ends the planning state.
  void on_plan_failed();

  /// Empty string if /scan/plan may run now, else the reason (motion running; a plan is already
  /// being made; no poses received).
  std::string plan_refusal_reason() const;

  /// Empty string if /scan/execute may run now, else the reason (motion running; a plan is being
  /// made; no valid plan, with "call /scan/plan first"; poses changed since the plan).
  std::string execute_refusal_reason() const;

  /// A motion starts. Precondition: execute_refusal_reason() is empty.
  void on_execution_started();

  /// The motion ended, with any outcome. The plan is used up (its start state is gone).
  void on_execution_finished();

  /// True while a motion runs (between on_execution_started and on_execution_finished).
  bool is_executing() const;

  /// True while a plan is being made (between on_planning_started and on_plan_succeeded or
  /// on_plan_failed).
  bool is_planning() const;

private:
  bool has_poses_ = false;               ///< at least one valid pose list was stored
  bool has_valid_plan_ = false;          ///< a plan for the current poses can be executed
  bool poses_changed_since_plan_ = false;  ///< new poses dropped a valid plan
  bool is_executing_ = false;            ///< a motion runs now
  bool is_planning_ = false;             ///< a plan is being made now
};

}  // namespace ultrasound_scan_execution

#endif  // ULTRASOUND_SCAN_EXECUTION__SCAN_PLAN_GATE_HPP_
