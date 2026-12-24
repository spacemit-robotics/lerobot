// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// SmolVLA policy interface shared by live inference and offline replay.

#ifndef SMOLVLA_POLICY_H
#define SMOLVLA_POLICY_H

#include <filesystem>  // NOLINT(build/c++17): this target requires C++17.
#include <memory>
#include <string>
#include <vector>

#include "so101_robot.h"

namespace vla {
class Policy;
}

namespace so101 {
// Only offline observations may supply fixed noise and expected actions.
struct Observation {
    Images images;
    Pose state{};
    std::string task = "Place the green cube into the box";
    std::vector<float> noise;
    std::vector<float> reference;
};

// Read observation.json and its binary payloads. Reject incomplete records.
Observation ReadSample(const std::filesystem::path &directory);

// One policy per synchronous inference loop. Keep the GGUF pair loaded across calls.
class SmolVLA {
public:
    explicit SmolVLA(const std::filesystem::path &model);
    ~SmolVLA();

    // Return 50 x 6 finite absolute targets or throw on inference or reference failure.
    std::vector<float> Predict(const Observation &obs);

private:
    std::unique_ptr<vla::Policy> policy_;
};
}  // namespace so101

#endif  // SMOLVLA_POLICY_H
