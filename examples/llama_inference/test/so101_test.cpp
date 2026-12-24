// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// Exercise encoder conversion and action validation without opening hardware.

#include <limits>
#include <numeric>
#include <stdexcept>

#include "so101_robot.h"

using so101::ActionQueue;
using so101::Joint;
using so101::kChunkSteps;
using so101::kJointCount;

void Check(bool value) {
    if (!value)
        throw std::runtime_error("unexpected SO-101 result");
}

template <class F>
void ExpectFailure(F op) {
    try {
        op();
    } catch (const std::exception &) {
        return;
    }
    throw std::runtime_error("expected failure");
}

int main() {
    for (bool reversed : {true, false}) {
        for (bool gripper : {true, false}) {
            Joint j{1, 793, 3343, reversed, gripper};
            for (int raw = j.low; raw <= j.high; ++raw)
                Check(j.Target(j.Position(raw)) == raw);
            Check(j.Target(std::numeric_limits<float>::max()) == (reversed ? j.low : j.high));
            Check(j.Target(std::numeric_limits<float>::lowest()) == (reversed ? j.high : j.low));
            Check(j.Target(1000) == (reversed ? j.low : j.high));
            Check(j.Target(-1000) == (reversed ? j.high : j.low));
            Check(j.Target(gripper ? 50 : 0) == 2068);
            ExpectFailure([&] { j.Position(-1); });
            ExpectFailure([&] { j.Position(4096); });
            ExpectFailure([&] { j.Target(std::numeric_limits<float>::infinity()); });
            ExpectFailure([&] { j.Target(-std::numeric_limits<float>::infinity()); });
            ExpectFailure([&] { j.Target(std::numeric_limits<float>::quiet_NaN()); });
        }
    }
    ExpectFailure([] { ActionQueue q(0); });
    ExpectFailure([] { ActionQueue q(51); });
    ActionQueue q(25);
    std::vector<float> chunk(kChunkSteps * kJointCount);
    std::iota(chunk.begin(), chunk.end(), 0.0f);
    for (int n = 0; n < 2; ++n) {
        Check(q.Empty());
        q.Replace(chunk);
        for (int i = 0; i < 25; ++i) {
            auto pose = q.Pop();
            for (int j = 0; j < 6; ++j)
                Check(pose[j] == i * 6 + j);
        }
        ExpectFailure([&] { q.Pop(); });
    }
    // Even a non-finite value beyond the playback window invalidates the whole chunk.
    const float invalid[] = {
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::quiet_NaN(),
    };
    for (float bad : invalid) {
        q.Replace(chunk);
        const float last = chunk.back();
        chunk.back() = bad;
        ExpectFailure([&] { q.Replace(chunk); });
        Check(q.Empty());
        chunk.back() = last;
    }
    ExpectFailure([&] { q.Replace({1, 2, 3}); });
}
