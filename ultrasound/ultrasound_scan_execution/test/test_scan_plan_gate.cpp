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

// Unit tests for ScanPlanGate, the plan/execute rules of the scan path executor.

#include <gtest/gtest.h>

#include <string>

#include "ultrasound_scan_execution/scan_plan_gate.hpp"

using ultrasound_scan_execution::ScanPlanGate;

TEST(ScanPlanGate, FreshGateRefusesPlanAndExecute)
{
  ScanPlanGate gate;
  EXPECT_NE(gate.plan_refusal_reason().find("no poses"), std::string::npos);
  EXPECT_FALSE(gate.execute_refusal_reason().empty());
  EXPECT_FALSE(gate.is_executing());
}

TEST(ScanPlanGate, PosesAllowPlanButNotExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  EXPECT_TRUE(gate.plan_refusal_reason().empty());
  EXPECT_NE(gate.execute_refusal_reason().find("/scan/plan"), std::string::npos);
}

TEST(ScanPlanGate, SuccessfulPlanAllowsExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  EXPECT_TRUE(gate.execute_refusal_reason().empty());
}

TEST(ScanPlanGate, NewPosesAfterPlanRefuseExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_new_poses();
  const std::string reason = gate.execute_refusal_reason();
  EXPECT_FALSE(reason.empty());
  EXPECT_NE(reason.find("changed"), std::string::npos);
  EXPECT_NE(reason.find("/scan/plan"), std::string::npos);
  // New poses can be planned again.
  EXPECT_TRUE(gate.plan_refusal_reason().empty());
}

TEST(ScanPlanGate, FailedPlanRefusesExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_failed();
  EXPECT_NE(gate.execute_refusal_reason().find("/scan/plan"), std::string::npos);
}

TEST(ScanPlanGate, FailedPlanAfterSuccessfulPlanDropsIt)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_plan_failed();
  EXPECT_FALSE(gate.execute_refusal_reason().empty());
}

TEST(ScanPlanGate, RunningMotionRefusesPlanAndExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_execution_started();
  EXPECT_TRUE(gate.is_executing());
  EXPECT_FALSE(gate.execute_refusal_reason().empty());
  EXPECT_FALSE(gate.plan_refusal_reason().empty());
}

TEST(ScanPlanGate, FinishedMotionUsesUpThePlan)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_execution_started();
  gate.on_execution_finished();
  EXPECT_FALSE(gate.is_executing());
  // The plan is used up: executing again needs a new plan.
  EXPECT_NE(gate.execute_refusal_reason().find("/scan/plan"), std::string::npos);
  // Planning is allowed again with the same poses.
  EXPECT_TRUE(gate.plan_refusal_reason().empty());
}

TEST(ScanPlanGate, PlanningRefusesSecondPlanAndExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();  // an earlier valid plan exists
  EXPECT_TRUE(gate.execute_refusal_reason().empty());
  gate.on_planning_started();
  EXPECT_TRUE(gate.is_planning());
  EXPECT_NE(gate.plan_refusal_reason().find("being made"), std::string::npos);
  // Execution is refused while planning, even with the earlier valid plan.
  EXPECT_NE(gate.execute_refusal_reason().find("being made"), std::string::npos);
}

TEST(ScanPlanGate, PlanningThenSuccessAllowsExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_planning_started();
  gate.on_plan_succeeded();
  EXPECT_FALSE(gate.is_planning());
  EXPECT_TRUE(gate.execute_refusal_reason().empty());
}

TEST(ScanPlanGate, PlanningThenFailureRefusesExecute)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_planning_started();
  gate.on_plan_failed();
  EXPECT_FALSE(gate.is_planning());
  EXPECT_FALSE(gate.execute_refusal_reason().empty());
  // Planning is allowed again.
  EXPECT_TRUE(gate.plan_refusal_reason().empty());
}

TEST(ScanPlanGate, RefusedPlanRequestDuringMotionLeavesGateExecuting)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_execution_started();
  // The node asks the gate and, on a refusal, does not call any on_* function.
  EXPECT_FALSE(gate.plan_refusal_reason().empty());
  EXPECT_TRUE(gate.is_executing());
  EXPECT_FALSE(gate.is_planning());
}

TEST(ScanPlanGate, NewPosesDuringExecutionDoNotStopIt)
{
  ScanPlanGate gate;
  gate.on_new_poses();
  gate.on_plan_succeeded();
  gate.on_execution_started();
  gate.on_new_poses();
  EXPECT_TRUE(gate.is_executing());
  gate.on_execution_finished();
  EXPECT_FALSE(gate.is_executing());
  EXPECT_FALSE(gate.execute_refusal_reason().empty());
}
