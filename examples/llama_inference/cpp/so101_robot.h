// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// SO-101 joint conversion, device access and synchronous action playback.

#ifndef SO101_ROBOT_H
#define SO101_ROBOT_H

#include <array>
#include <cstddef>
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <string>
#include <vector>

struct motor_dev;

namespace so101 {
inline constexpr std::size_t kJointCount = 6;
inline constexpr std::size_t kChunkSteps = 50;
inline constexpr std::array<const char *, 2> kCameraNames = {"top", "wrist"};

// LeRobot uses degrees for the first five channels and 0..100 for the gripper.
using Pose = std::array<float, kJointCount>;
using Targets = std::array<int, kJointCount>;
using Images = std::array<cv::Mat, kCameraNames.size()>;

struct Joint {
    int id, low, high;
    bool reversed, gripper;

    // Convert a 12-bit encoder reading to LeRobot units. Reject invalid readings.
    float Position(int raw) const;
    // Convert a finite setpoint to encoder ticks, clamped to the calibrated range.
    int Target(float value) const;
};

using Calibration = std::array<Joint, kJointCount>;

// Require all six joints in SO-101 order with unique IDs and usable ranges.
Calibration LoadCalibration(const std::string &file);

// Owns one Feetech bus. Only Enable() initializes motors, and only in execute mode.
class Arm {
public:
    Arm(const Calibration &calibration, const std::string &port, bool execute);
    Arm(const Arm &) = delete;
    Arm &operator=(const Arm &) = delete;
    ~Arm();

    // Read all six positions or throw on the first failed read.
    Pose Read();
    void Enable();
    Targets ToTargets(const Pose &action) const;
    // Reject uninitialized motors and targets outside the calibrated limits.
    void Send(const Targets &targets);

private:
    Calibration calibration_;
    std::array<motor_dev *, kJointCount> devices_{};
    bool execute_;
    bool initialized_ = false;
};

// Read a fresh top/wrist snapshot published by a local preview process (dry-run only).
Images ReadPreview(const std::string &manifest);

// Capture packed RGB8 frames from two distinct V4L2 devices.
class CameraPair {
public:
    CameraPair(int top, int wrist, int fps);
    Images Capture();

private:
    std::array<cv::VideoCapture, kCameraNames.size()> streams_;
};

// Reject invalid values even in the unused suffix of a predicted chunk.
void ValidateActions(const std::vector<float> &actions);

// Play the first count steps of each chunk. Call Replace before Pop on an empty queue.
class ActionQueue {
public:
    explicit ActionQueue(std::size_t count);
    void Replace(const std::vector<float> &actions);
    bool Empty() const;
    Pose Pop();

private:
    std::size_t count_, next_;
    std::array<Pose, kChunkSteps> actions_{};
};
}  // namespace so101

#endif  // SO101_ROBOT_H
