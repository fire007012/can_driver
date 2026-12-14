#include <gtest/gtest.h>

#include "can_driver/RefreshScheduler.h"

namespace {

using steady_tp = std::chrono::steady_clock::time_point;

bool planContains(const can_driver::PpRefreshPlan &plan, can_driver::PpRefreshQuery query)
{
    for (std::size_t i = 0; i < plan.count; ++i) {
        if (plan.items[i] == query) {
            return true;
        }
    }
    return false;
}

void noteIssued(steady_tp now,
                can_driver::PpAxisRefreshScheduleState *state,
                const can_driver::PpRefreshPlan &plan)
{
    for (std::size_t i = 0; i < plan.count; ++i) {
        can_driver::NotePpRefreshQueryDue(now, state, plan.items[i]);
        can_driver::NotePpRefreshQueryIssued(now, state, plan.items[i]);
    }
}

TEST(RefreshSchedulerTest, PpHealthyPlanKeepsAllFieldsWithinDeadline)
{
    can_driver::PpAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = true;
    snapshot.enabled = true;
    snapshot.desiredModeValid = true;
    snapshot.feedbackMode = CanProtocol::MotorMode::Position;
    snapshot.desiredMode = CanProtocol::MotorMode::Position;
    snapshot.intent = can_driver::AxisIntent::Run;

    can_driver::PpAxisRefreshScheduleState state;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1);

    const auto plan0 = can_driver::BuildPpRefreshPlan(t0, false, snapshot, &state);
    EXPECT_EQ(plan0.count, can_driver::kPpRefreshQueryCount);
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Velocity));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Enable));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Fault));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Current));
    noteIssued(t0, &state, plan0);

    const auto plan1 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(50), false, snapshot, &state);
    ASSERT_EQ(plan1.count, 1u);
    EXPECT_EQ(plan1.items[0], can_driver::PpRefreshQuery::Position);
    noteIssued(t0 + std::chrono::milliseconds(50), &state, plan1);

    const auto plan2 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(100), false, snapshot, &state);
    ASSERT_EQ(plan2.count, 2u);
    EXPECT_TRUE(planContains(plan2, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan2, can_driver::PpRefreshQuery::Velocity));
    EXPECT_FALSE(planContains(plan2, can_driver::PpRefreshQuery::Mode));
    EXPECT_FALSE(planContains(plan2, can_driver::PpRefreshQuery::Current));
    noteIssued(t0 + std::chrono::milliseconds(100), &state, plan2);

    const auto plan3 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(200), false, snapshot, &state);
    ASSERT_EQ(plan3.count, 5u);
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Velocity));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Enable));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Fault));
    EXPECT_FALSE(planContains(plan3, can_driver::PpRefreshQuery::Current));
    noteIssued(t0 + std::chrono::milliseconds(200), &state, plan3);

    const auto plan4 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(250), false, snapshot, &state);
    ASSERT_EQ(plan4.count, 2u);
    EXPECT_TRUE(planContains(plan4, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan4, can_driver::PpRefreshQuery::Current));
}

TEST(RefreshSchedulerTest, PpPriorityPlanAcceleratesLifecycleQueriesTo50Ms)
{
    can_driver::PpAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = false;
    can_driver::PpAxisRefreshScheduleState state;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1);

    const auto plan0 = can_driver::BuildPpRefreshPlan(t0, false, snapshot, &state);
    ASSERT_EQ(plan0.count, 6u);
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Current));
    noteIssued(t0, &state, plan0);

    const auto plan1 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(50), false, snapshot, &state);
    ASSERT_EQ(plan1.count, 5u);
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Velocity));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Enable));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Fault));
    EXPECT_FALSE(planContains(plan1, can_driver::PpRefreshQuery::Current));
    noteIssued(t0 + std::chrono::milliseconds(50), &state, plan1);
}

TEST(RefreshSchedulerTest, PpPressurePlanKeepsBudgetAndRotatesDeferredFields)
{
    can_driver::PpAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = true;
    snapshot.enabled = true;
    snapshot.desiredModeValid = true;
    snapshot.feedbackMode = CanProtocol::MotorMode::Position;
    snapshot.desiredMode = CanProtocol::MotorMode::Position;
    snapshot.intent = can_driver::AxisIntent::Run;
    can_driver::PpAxisRefreshScheduleState state;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1);

    const auto plan0 = can_driver::BuildPpRefreshPlan(t0, true, snapshot, &state);
    ASSERT_EQ(plan0.count, can_driver::kPpPressureBudgetPerCycle);
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Velocity));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan0, can_driver::PpRefreshQuery::Enable));
    EXPECT_FALSE(planContains(plan0, can_driver::PpRefreshQuery::Fault));
    EXPECT_FALSE(planContains(plan0, can_driver::PpRefreshQuery::Current));
    noteIssued(t0, &state, plan0);

    const auto plan1 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(50), true, snapshot, &state);
    ASSERT_EQ(plan1.count, 3u);
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Fault));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Current));
    EXPECT_TRUE(planContains(plan1, can_driver::PpRefreshQuery::Position));
    noteIssued(t0 + std::chrono::milliseconds(50), &state, plan1);

    const auto plan2 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(100), true, snapshot, &state);
    ASSERT_EQ(plan2.count, 2u);
    EXPECT_TRUE(planContains(plan2, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan2, can_driver::PpRefreshQuery::Velocity));
    EXPECT_FALSE(planContains(plan2, can_driver::PpRefreshQuery::Mode));
    EXPECT_FALSE(planContains(plan2, can_driver::PpRefreshQuery::Current));
    noteIssued(t0 + std::chrono::milliseconds(100), &state, plan2);

    const auto plan3 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(200), true, snapshot, &state);
    ASSERT_EQ(plan3.count, 4u);
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Position));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Velocity));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan3, can_driver::PpRefreshQuery::Enable));
    noteIssued(t0 + std::chrono::milliseconds(200), &state, plan3);

    // Under pressure mode, Current is throttled to 500 ms (2 Hz).
    const auto plan4 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(500), true, snapshot, &state);
    EXPECT_FALSE(planContains(plan4, can_driver::PpRefreshQuery::Current));
    const auto plan5 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(550), true, snapshot, &state);
    EXPECT_TRUE(planContains(plan5, can_driver::PpRefreshQuery::Current));
}

TEST(RefreshSchedulerTest, PpPriorityQueryDetectionCoversRecoverAndModeMismatch)
{
    can_driver::PpAxisRefreshSnapshot recoverSnapshot;
    recoverSnapshot.feedbackSeen = true;
    recoverSnapshot.enabled = true;
    recoverSnapshot.intent = can_driver::AxisIntent::Recover;
    EXPECT_TRUE(can_driver::NeedsPpPriorityLifecycleQueries(recoverSnapshot));

    can_driver::PpAxisRefreshSnapshot mismatchSnapshot;
    mismatchSnapshot.feedbackSeen = true;
    mismatchSnapshot.enabled = true;
    mismatchSnapshot.desiredModeValid = true;
    mismatchSnapshot.feedbackMode = CanProtocol::MotorMode::Velocity;
    mismatchSnapshot.desiredMode = CanProtocol::MotorMode::CSP;
    EXPECT_TRUE(can_driver::NeedsPpPriorityLifecycleQueries(mismatchSnapshot));
}

TEST(RefreshSchedulerTest, PpPressureSchedulingStateStaysIndependentPerAxis)
{
    can_driver::PpAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = true;
    snapshot.enabled = true;
    snapshot.desiredModeValid = true;
    snapshot.feedbackMode = CanProtocol::MotorMode::Position;
    snapshot.desiredMode = CanProtocol::MotorMode::Position;
    snapshot.intent = can_driver::AxisIntent::Run;

    can_driver::PpAxisRefreshScheduleState axisA;
    can_driver::PpAxisRefreshScheduleState axisB;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1);

    const auto planA0 = can_driver::BuildPpRefreshPlan(t0, true, snapshot, &axisA);
    const auto planB0 = can_driver::BuildPpRefreshPlan(t0, true, snapshot, &axisB);
    noteIssued(t0, &axisA, planA0);
    noteIssued(t0, &axisB, planB0);

    const auto planA1 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(50), true, snapshot, &axisA);
    noteIssued(t0 + std::chrono::milliseconds(50), &axisA, planA1);

    const auto planA2 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(200), true, snapshot, &axisA);
    const auto planB2 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(200), true, snapshot, &axisB);

    EXPECT_TRUE(planContains(planA2, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(planA2, can_driver::PpRefreshQuery::Enable));
    EXPECT_FALSE(planContains(planA2, can_driver::PpRefreshQuery::Fault));
    EXPECT_FALSE(planContains(planA2, can_driver::PpRefreshQuery::Current));

    EXPECT_TRUE(planContains(planB2, can_driver::PpRefreshQuery::Fault));
    EXPECT_TRUE(planContains(planB2, can_driver::PpRefreshQuery::Current));
    EXPECT_FALSE(planContains(planB2, can_driver::PpRefreshQuery::Mode));
    EXPECT_FALSE(planContains(planB2, can_driver::PpRefreshQuery::Enable));
}

TEST(RefreshSchedulerTest, PpPhaseStaggerSpreadsMultiAxisNonPositionQueries)
{
    can_driver::PpAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = true;
    snapshot.enabled = true;
    snapshot.desiredModeValid = true;
    snapshot.feedbackMode = CanProtocol::MotorMode::Position;
    snapshot.desiredMode = CanProtocol::MotorMode::Position;
    snapshot.intent = can_driver::AxisIntent::Run;

    can_driver::PpAxisRefreshScheduleState axis0;
    can_driver::PpAxisRefreshScheduleState axis1;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1000);

    noteIssued(t0, &axis0, can_driver::BuildPpRefreshPlan(t0, false, snapshot, &axis0));
    noteIssued(t0, &axis1, can_driver::BuildPpRefreshPlan(t0, false, snapshot, &axis1));
    can_driver::ApplyPpAxisPhaseStagger(0, 2, &axis0);
    can_driver::ApplyPpAxisPhaseStagger(1, 2, &axis1);

    // Axis 1 is staggered 50 ms earlier, so its 200 ms status queries fire at t0 + 150 ms
    // while axis 0 waits until t0 + 200 ms.
    const auto plan0At150 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(150), false, snapshot, &axis0);
    const auto plan1At150 =
        can_driver::BuildPpRefreshPlan(t0 + std::chrono::milliseconds(150), false, snapshot, &axis1);
    EXPECT_FALSE(planContains(plan0At150, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan1At150, can_driver::PpRefreshQuery::Mode));
    EXPECT_TRUE(planContains(plan1At150, can_driver::PpRefreshQuery::Enable));
    EXPECT_TRUE(planContains(plan1At150, can_driver::PpRefreshQuery::Fault));
}

TEST(RefreshSchedulerTest, DmRunIntentSchedulesFastKeepalive)
{
    can_driver::DmAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = true;
    snapshot.enabled = true;
    snapshot.intent = can_driver::AxisIntent::Run;

    can_driver::DmAxisRefreshScheduleState state;
    const auto now = steady_tp {} + std::chrono::milliseconds(1);
    const auto plan = can_driver::BuildDmRefreshPlan(now, snapshot, &state);

    ASSERT_EQ(plan.count, 1u);
    EXPECT_EQ(plan.items[0], can_driver::DmRefreshQuery::Keepalive);
    EXPECT_TRUE(can_driver::NeedsDmKeepalive(snapshot));
    can_driver::NoteDmRefreshQueryIssued(now, &state, plan.items[0]);
    EXPECT_EQ(can_driver::BuildDmRefreshPlan(
                  now + std::chrono::milliseconds(19), snapshot, &state).count,
              0u);
    EXPECT_EQ(can_driver::BuildDmRefreshPlan(
                  now + std::chrono::milliseconds(20), snapshot, &state).count,
              1u);
}

TEST(RefreshSchedulerTest, DmEnableIntentSchedules50MsKeepaliveCadence)
{
    can_driver::DmAxisRefreshSnapshot snapshot;
    snapshot.feedbackSeen = false;
    snapshot.intent = can_driver::AxisIntent::Enable;

    can_driver::DmAxisRefreshScheduleState state;
    const auto t0 = steady_tp {} + std::chrono::milliseconds(1);

    const auto plan0 = can_driver::BuildDmRefreshPlan(t0, snapshot, &state);
    ASSERT_EQ(plan0.count, 1u);
    EXPECT_EQ(plan0.items[0], can_driver::DmRefreshQuery::Keepalive);
    can_driver::NoteDmRefreshQueryIssued(t0, &state, plan0.items[0]);

    const auto plan1 =
        can_driver::BuildDmRefreshPlan(t0 + std::chrono::milliseconds(40), snapshot, &state);
    EXPECT_EQ(plan1.count, 0u);

    const auto plan2 =
        can_driver::BuildDmRefreshPlan(t0 + std::chrono::milliseconds(50), snapshot, &state);
    ASSERT_EQ(plan2.count, 1u);
    EXPECT_EQ(plan2.items[0], can_driver::DmRefreshQuery::Keepalive);
}

TEST(RefreshSchedulerTest, MtPressurePlanKeepsErrorSamplingWhileAlternatingFeedback)
{
    const auto plan0 = can_driver::BuildMtRefreshPlan(0, 0, true);
    ASSERT_EQ(plan0.count, 2u);
    EXPECT_EQ(plan0.items[0], can_driver::MtRefreshQuery::State);
    EXPECT_EQ(plan0.items[1], can_driver::MtRefreshQuery::Error);

    const auto plan1 = can_driver::BuildMtRefreshPlan(1, 0, true);
    ASSERT_EQ(plan1.count, 2u);
    EXPECT_EQ(plan1.items[0], can_driver::MtRefreshQuery::MultiTurnAngle);
    EXPECT_EQ(plan1.items[1], can_driver::MtRefreshQuery::Error);

    const auto steadyPlan = can_driver::BuildMtRefreshPlan(2, 0, false);
    ASSERT_EQ(steadyPlan.count, 3u);
    EXPECT_EQ(steadyPlan.items[0], can_driver::MtRefreshQuery::State);
    EXPECT_EQ(steadyPlan.items[1], can_driver::MtRefreshQuery::MultiTurnAngle);
    EXPECT_EQ(steadyPlan.items[2], can_driver::MtRefreshQuery::Error);
}

} // namespace
