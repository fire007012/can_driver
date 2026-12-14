#ifndef CAN_DRIVER_REFRESH_SCHEDULER_H
#define CAN_DRIVER_REFRESH_SCHEDULER_H

#include "can_driver/CanProtocol.h"
#include "can_driver/SharedDriverState.h"

#include <chrono>
#include <array>
#include <cstddef>
#include <cstdint>

namespace can_driver {

enum class PpRefreshQuery : std::uint8_t {
    Position,
    Velocity,
    Mode,
    Enable,
    Fault,
    Current,
};

enum class MtRefreshQuery : std::uint8_t {
    State,
    MultiTurnAngle,
    Error,
};

enum class DmRefreshQuery : std::uint8_t {
    Keepalive,
};

template <typename Query, std::size_t Capacity>
struct RefreshPlan {
    std::array<Query, Capacity> items{};
    std::size_t count{0};

    void push(Query query)
    {
        if (count < Capacity) {
            items[count++] = query;
        }
    }
};

using PpRefreshPlan = RefreshPlan<PpRefreshQuery, 6>;
using MtRefreshPlan = RefreshPlan<MtRefreshQuery, 3>;
using DmRefreshPlan = RefreshPlan<DmRefreshQuery, 1>;

constexpr std::size_t kPpRefreshQueryCount = 6;

struct PpAxisRefreshSnapshot {
    bool feedbackSeen{false};
    bool enabled{false};
    bool fault{false};
    bool degraded{false};
    bool desiredModeValid{false};
    CanProtocol::MotorMode feedbackMode{CanProtocol::MotorMode::Position};
    CanProtocol::MotorMode desiredMode{CanProtocol::MotorMode::Position};
    AxisIntent intent{AxisIntent::None};
};

struct PpAxisRefreshScheduleState {
    std::array<std::chrono::steady_clock::time_point, kPpRefreshQueryCount> lastDue {};
    std::array<std::chrono::steady_clock::time_point, kPpRefreshQueryCount> lastIssued {};
    std::size_t pressureCursor{0};
    bool phaseStaggerApplied{false};
};

struct DmAxisRefreshSnapshot {
    bool feedbackSeen{false};
    bool enabled{false};
    bool fault{false};
    AxisIntent intent{AxisIntent::None};
};

struct DmAxisRefreshScheduleState {
    std::chrono::steady_clock::time_point lastIssued {};
};

constexpr std::size_t kPpPressureBudgetPerCycle = 4;

inline bool NeedsPpPriorityLifecycleQueries(const PpAxisRefreshSnapshot &snapshot)
{
    if (!snapshot.feedbackSeen || snapshot.degraded || snapshot.fault || !snapshot.enabled) {
        return true;
    }
    if (snapshot.intent == AxisIntent::Enable || snapshot.intent == AxisIntent::Recover) {
        return true;
    }
    if (snapshot.desiredModeValid && snapshot.feedbackMode != snapshot.desiredMode) {
        return true;
    }
    return false;
}

inline constexpr std::array<PpRefreshQuery, kPpRefreshQueryCount> PpRefreshQueryOrder()
{
    return {PpRefreshQuery::Position,
            PpRefreshQuery::Velocity,
            PpRefreshQuery::Mode,
            PpRefreshQuery::Enable,
            PpRefreshQuery::Fault,
            PpRefreshQuery::Current};
}

inline constexpr std::size_t PpRefreshQueryIndex(PpRefreshQuery query)
{
    switch (query) {
    case PpRefreshQuery::Position:
        return 0;
    case PpRefreshQuery::Velocity:
        return 1;
    case PpRefreshQuery::Mode:
        return 2;
    case PpRefreshQuery::Enable:
        return 3;
    case PpRefreshQuery::Fault:
        return 4;
    case PpRefreshQuery::Current:
        return 5;
    }
    return 0;
}

inline std::chrono::milliseconds PpRefreshPeriod(PpRefreshQuery query,
                                                 bool queryPressureActive,
                                                 const PpAxisRefreshSnapshot &snapshot)
{
    const bool priority = NeedsPpPriorityLifecycleQueries(snapshot);
    switch (query) {
    case PpRefreshQuery::Position:
        return std::chrono::milliseconds(50);
    case PpRefreshQuery::Velocity:
        return priority ? std::chrono::milliseconds(50) : std::chrono::milliseconds(100);
    case PpRefreshQuery::Mode:
    case PpRefreshQuery::Enable:
    case PpRefreshQuery::Fault:
        // Steady-state 5 Hz (200 ms) stays safely under CanDriverSystem's 250 ms
        // feedback_warn_ms while cutting non-motion status polling by 50%.
        return priority ? std::chrono::milliseconds(50) : std::chrono::milliseconds(200);
    case PpRefreshQuery::Current:
        // Current is telemetry-only (not in safety fieldLimits[0..4]); throttle
        // to 4 Hz normally and 2 Hz under bus pressure (>50% load / backpressure).
        return queryPressureActive ? std::chrono::milliseconds(500)
                                   : std::chrono::milliseconds(250);
    }
    return std::chrono::milliseconds(200);
}

inline void ApplyPpAxisPhaseStagger(std::size_t axisIndex,
                                    std::size_t axisCount,
                                    PpAxisRefreshScheduleState *state)
{
    if (!state || state->phaseStaggerApplied || axisCount <= 1u) {
        return;
    }
    state->phaseStaggerApplied = true;
    if (axisIndex == 0u) {
        return;
    }
    // Shift non-position queries slightly earlier on the first staggered cycle so
    // multiple PP axes on the same bus never violate freshness deadlines yet stay
    // permanently phase-staggered across a 100 ms window.
    const auto staggerMs = std::chrono::milliseconds((axisIndex * 100u) / axisCount);
    constexpr std::array<PpRefreshQuery, 4> kStaggeredQueries = {
        PpRefreshQuery::Mode,
        PpRefreshQuery::Enable,
        PpRefreshQuery::Fault,
        PpRefreshQuery::Current,
    };
    for (const auto query : kStaggeredQueries) {
        const auto index = PpRefreshQueryIndex(query);
        if (state->lastIssued[index] != std::chrono::steady_clock::time_point {}) {
            state->lastIssued[index] -= staggerMs;
        }
    }
}

inline PpRefreshPlan BuildPpRefreshPlan(std::chrono::steady_clock::time_point now,
                                        bool queryPressureActive,
                                        const PpAxisRefreshSnapshot &snapshot,
                                        PpAxisRefreshScheduleState *state)
{
    PpRefreshPlan plan;
    std::array<bool, kPpRefreshQueryCount> due {};
    for (const auto query : PpRefreshQueryOrder()) {
        const auto period = PpRefreshPeriod(query, queryPressureActive, snapshot);
        if (period <= std::chrono::milliseconds::zero()) {
            continue;
        }
        const auto index = PpRefreshQueryIndex(query);
        const auto lastIssued =
            state ? state->lastIssued[index] : std::chrono::steady_clock::time_point {};
        if (lastIssued != std::chrono::steady_clock::time_point {} &&
            now >= lastIssued &&
            (now - lastIssued) < period) {
            continue;
        }
        due[index] = true;
    }

    const auto order = PpRefreshQueryOrder();
    const std::size_t budget =
        queryPressureActive ? std::min(kPpPressureBudgetPerCycle, kPpRefreshQueryCount)
                            : kPpRefreshQueryCount;
    const std::size_t start =
        (queryPressureActive && state) ? (state->pressureCursor % kPpRefreshQueryCount) : 0u;

    std::size_t lastSelected = start;
    for (std::size_t offset = 0; offset < kPpRefreshQueryCount; ++offset) {
        const std::size_t index = queryPressureActive ? ((start + offset) % kPpRefreshQueryCount)
                                                      : offset;
        if (!due[index]) {
            continue;
        }
        plan.push(order[index]);
        lastSelected = index;
        if (plan.count >= budget) {
            break;
        }
    }

    if (queryPressureActive && state && plan.count > 0) {
        state->pressureCursor = (lastSelected + 1) % kPpRefreshQueryCount;
    }
    return plan;
}

inline void NotePpRefreshQueryDue(std::chrono::steady_clock::time_point now,
                                  PpAxisRefreshScheduleState *state,
                                  PpRefreshQuery query)
{
    if (!state) {
        return;
    }
    state->lastDue[PpRefreshQueryIndex(query)] = now;
}

inline void NotePpRefreshQueryIssued(std::chrono::steady_clock::time_point now,
                                     PpAxisRefreshScheduleState *state,
                                     PpRefreshQuery query)
{
    if (!state) {
        return;
    }
    state->lastIssued[PpRefreshQueryIndex(query)] = now;
}

inline MtRefreshPlan BuildMtRefreshPlan(std::uint64_t cycle,
                                        std::size_t motorIndex,
                                        bool queryPressureActive)
{
    MtRefreshPlan plan;
    if (queryPressureActive) {
        if (((cycle + motorIndex) % 2) == 0) {
            plan.push(MtRefreshQuery::State);
        } else {
            plan.push(MtRefreshQuery::MultiTurnAngle);
        }
        plan.push(MtRefreshQuery::Error);
        return plan;
    }

    plan.push(MtRefreshQuery::State);
    plan.push(MtRefreshQuery::MultiTurnAngle);
    plan.push(MtRefreshQuery::Error);
    return plan;
}

inline bool NeedsDmKeepalive(const DmAxisRefreshSnapshot &snapshot)
{
    // A DM drive may have a communication-loss timeout configured in its
    // non-volatile parameters. Keep sending the last velocity command while
    // the axis is running so a missed controller cycle cannot make the drive
    // disable itself while the software session is still active.
    return snapshot.intent != AxisIntent::None;
}

inline std::chrono::milliseconds DmRefreshPeriod(const DmAxisRefreshSnapshot &snapshot)
{
    if (!NeedsDmKeepalive(snapshot)) {
        return std::chrono::milliseconds::zero();
    }
    if (!snapshot.feedbackSeen ||
        snapshot.intent == AxisIntent::Enable ||
        snapshot.intent == AxisIntent::Recover) {
        return std::chrono::milliseconds(50);
    }
    if (snapshot.intent == AxisIntent::Run) {
        // Stay below the shortest field-configured communication timeout while
        // remaining independent of the controller update rate.
        return std::chrono::milliseconds(20);
    }
    return std::chrono::milliseconds(100);
}

inline DmRefreshPlan BuildDmRefreshPlan(std::chrono::steady_clock::time_point now,
                                        const DmAxisRefreshSnapshot &snapshot,
                                        DmAxisRefreshScheduleState *state)
{
    DmRefreshPlan plan;
    const auto period = DmRefreshPeriod(snapshot);
    if (period <= std::chrono::milliseconds::zero()) {
        return plan;
    }

    const auto lastIssued =
        state ? state->lastIssued : std::chrono::steady_clock::time_point {};
    if (lastIssued != std::chrono::steady_clock::time_point {} &&
        now >= lastIssued &&
        (now - lastIssued) < period) {
        return plan;
    }

    plan.push(DmRefreshQuery::Keepalive);
    return plan;
}

inline void NoteDmRefreshQueryIssued(std::chrono::steady_clock::time_point now,
                                     DmAxisRefreshScheduleState *state,
                                     DmRefreshQuery query)
{
    if (!state) {
        return;
    }
    switch (query) {
    case DmRefreshQuery::Keepalive:
        state->lastIssued = now;
        return;
    }
}

} // namespace can_driver

#endif // CAN_DRIVER_REFRESH_SCHEDULER_H
