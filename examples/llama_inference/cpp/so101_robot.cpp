// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// Read the SO-101 bus and cameras, convert joint units and validate action chunks.

#include "so101_robot.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>  // NOLINT(build/c++17): this target requires C++17.
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

extern "C" {
#include "motor.h"
}

namespace so101 {
namespace {
constexpr std::array<const char *, kJointCount> kJointNames = {
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
constexpr int kEncoderMax = 4095;
constexpr double kRadiansPerTurn = 6.283185307179586;
constexpr double kMaxPreviewAgeSeconds = 0.3;

int ReadInteger(const cv::FileNode &node, const std::string &key) {
    const auto keys = node.keys();
    if (std::count(keys.begin(), keys.end(), key) != 1 || !node[key].isInt())
        throw std::runtime_error("missing, duplicate or invalid calibration field: " + key);
    return int(node[key]);
}
}  // namespace

Calibration LoadCalibration(const std::string &file) {
    cv::FileStorage json(file, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    if (!json.isOpened() || !json.root().isMap() || json.root().size() != kJointCount)
        throw std::runtime_error("expected a six-joint SO-101 follower JSON");
    Calibration result{};
    for (size_t i = 0; i < kJointCount; ++i) {
        const auto node = json[kJointNames[i]];
        if (!node.isMap())
            throw std::runtime_error(std::string("missing calibration: ") + kJointNames[i]);
        const int id = ReadInteger(node, "id"), drive = ReadInteger(node, "drive_mode");
        const int low = ReadInteger(node, "range_min"), high = ReadInteger(node, "range_max");
        if (id != int(i + 1) || (drive != 0 && drive != 1) || low < 0 || low >= high ||
            high > kEncoderMax)
            throw std::runtime_error(std::string("invalid calibration: ") + kJointNames[i]);
        result[i] = {id, low, high, drive == 1, i == kJointCount - 1};
    }
    return result;
}

// Match the existing LeRobot SO-101 DEGREES and RANGE_0_100 convention.
// The servo already applies its homing offset. GGUF handles model mean/std.
float Joint::Position(int raw) const {
    if (raw < 0 || raw > kEncoderMax)
        throw std::runtime_error("invalid encoder position");
    if (gripper) {
        double value = (raw - low) * 100.0 / (high - low);
        return reversed ? 100.0 - value : value;
    }
    double degrees = (raw - (low + high) * 0.5) * 360.0 / kEncoderMax;
    return reversed ? -degrees : degrees;
}

int Joint::Target(float value) const {
    if (!std::isfinite(value))
        throw std::runtime_error("invalid target");
    double raw;
    if (gripper) {
        const double percent = reversed ? 100.0 - value : value;
        raw = low + percent * (high - low) / 100.0;
    } else {
        raw = (low + high) * 0.5 + (reversed ? -value : value) * (kEncoderMax / 360.0);
    }
    return static_cast<int>(std::lround(std::clamp(raw, double(low), double(high))));
}

Arm::Arm(const Calibration &calibration, const std::string &port, bool execute)
    : calibration_(calibration), execute_(execute) {
    for (size_t i = 0; i < kJointCount; ++i) {
        devices_[i] = motor_alloc_uart("drv_uart_feetech", port.c_str(), 1000000,
                                    calibration_[i].id, nullptr);
        if (!devices_[i]) {
            motor_free(devices_.data(), i);
            throw std::runtime_error(std::string("cannot open motor: ") + kJointNames[i]);
        }
    }
}

Pose Arm::Read() {
    Pose state{};
    // STS3215 position register. Bulk feedback does not propagate failed reads.
    constexpr uint8_t kPositionAddress = 56;
    for (size_t i = 0; i < kJointCount; ++i) {
        uint8_t bytes[2]{};
        if (motor_get_paras(devices_[i], &kPositionAddress, bytes, sizeof(bytes)) != 0)
            throw std::runtime_error(std::string("failed to read ") + kJointNames[i]);
        state[i] = calibration_[i].Position(bytes[0] | (bytes[1] << 8));
    }
    return state;
}

void Arm::Enable() {
    // motor_init changes servo mode. Never initialize during preflight or dry-run.
    if (!execute_)
        throw std::logic_error("read-only arm");
    if (initialized_)
        return;
    if (motor_init(devices_.data(), kJointCount) != 0)
        throw std::runtime_error("motor_init failed");
    initialized_ = true;
}

Targets Arm::ToTargets(const Pose &action) const {
    Targets raw{};
    for (size_t i = 0; i < kJointCount; ++i)
        raw[i] = calibration_[i].Target(action[i]);
    return raw;
}

void Arm::Send(const Targets &targets) {
    if (!initialized_)
        throw std::logic_error("motor control is disabled");
    std::array<motor_cmd, kJointCount> commands{};
    for (size_t i = 0; i < kJointCount; ++i) {
        commands[i].mode = MOTOR_MODE_POS;
        if (targets[i] < calibration_[i].low || targets[i] > calibration_[i].high)
            throw std::runtime_error("target outside calibrated range");
        commands[i].pos_des = targets[i] * kRadiansPerTurn / kEncoderMax;
        commands[i].vel_des = 3.0f;
    }
    if (motor_set_cmds(devices_.data(), commands.data(), kJointCount) != 0)
        throw std::runtime_error("motor command failed");
}

Arm::~Arm() {
    if (initialized_) {
        std::array<motor_cmd, kJointCount> idle{};
        for (auto &cmd : idle)
            cmd.mode = MOTOR_MODE_IDLE;
        if (motor_set_cmds(devices_.data(), idle.data(), kJointCount) != 0)
            std::cerr << "failed to release motors\n";
    }
    motor_free(devices_.data(), kJointCount);
}

Images ReadPreview(const std::string &manifest) {
    // The live producer atomically publishes {"last": CLOCK_MONOTONIC, "files": [top, wrist]}.
    // If it rolls over while we decode, retry the new pair rather than mix observations.
    namespace fs = std::filesystem;
    for (int attempt = 0; attempt < 4; ++attempt) {
        cv::FileStorage pair(manifest, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
        if (!pair.isOpened())
            throw std::runtime_error("cannot open preview manifest");
        const auto files = pair["files"];
        const double timestamp = double(pair["last"]);
        if (!files.isSeq() || files.size() != 2 || files[0].string() == files[1].string())
            throw std::runtime_error("expected distinct top/wrist preview files");
        Images images;
        for (int i = 0; i < 2; ++i) {
            const fs::path name(files[i].string());
            if (name.empty() || name.has_parent_path())
                throw std::runtime_error("invalid preview file");
            auto bgr =
                cv::imread((fs::path(manifest).parent_path() / name).string(), cv::IMREAD_COLOR);
            if (bgr.empty())
                throw std::runtime_error("empty preview image");
            cv::cvtColor(bgr, images[i], cv::COLOR_BGR2RGB);
        }
        cv::FileStorage latest(manifest, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
        if (!latest.isOpened() || double(latest["last"]) != timestamp)
            continue;
        const auto current_files = latest["files"];
        if (!current_files.isSeq() || current_files.size() != files.size() ||
            current_files[0].string() != files[0].string() ||
            current_files[1].string() != files[1].string())
            continue;
        timespec now{};
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
            throw std::runtime_error("cannot read clock");
        const double age = (now.tv_sec - timestamp) + now.tv_nsec * 1e-9;
        if (!std::isfinite(age) || age < 0 || age > kMaxPreviewAgeSeconds)
            throw std::runtime_error("stale preview pair");
        return images;
    }
    throw std::runtime_error("preview changing too fast");
}

CameraPair::CameraPair(int top, int wrist, int fps) {
    if (top < 0 || wrist < 0 || top == wrist)
        throw std::invalid_argument("need two distinct cameras");
    for (size_t i = 0; i < streams_.size(); ++i) {
        auto &cap = streams_[i];
        if (!cap.open(i == 0 ? top : wrist, cv::CAP_V4L2))
            throw std::runtime_error(std::string("cannot open camera: ") + kCameraNames[i]);
        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
        cap.set(cv::CAP_PROP_FPS, fps);
        if (!cap.set(cv::CAP_PROP_BUFFERSIZE, 1))
            throw std::runtime_error("cannot limit V4L2 buffering");
    }
}

Images CameraPair::Capture() {
    Images images;
    // Discard the buffered frame from the previous chunk, then grab both before decoding.
    for (int pass = 0; pass < 2; ++pass)
        for (auto &stream : streams_)
            if (!stream.grab())
                throw std::runtime_error("camera grab failed");
    for (size_t i = 0; i < streams_.size(); ++i) {
        cv::Mat bgr;
        if (!streams_[i].retrieve(bgr) || bgr.empty() || bgr.type() != CV_8UC3)
            throw std::runtime_error(std::string("invalid frame: ") + kCameraNames[i]);
        cv::cvtColor(bgr, images[i], cv::COLOR_BGR2RGB);
    }
    return images;
}

ActionQueue::ActionQueue(size_t count) : count_(count), next_(count) {
    if (!count || count > kChunkSteps)
        throw std::invalid_argument("n-action-steps must be 1..50");
}

void ValidateActions(const std::vector<float> &actions) {
    if (actions.size() != kChunkSteps * kJointCount ||
        !std::all_of(actions.begin(), actions.end(), [](float x) { return std::isfinite(x); }))
        throw std::runtime_error("expected 50 x 6 finite action values");
}

bool ActionQueue::Empty() const {
    return next_ == count_;
}

void ActionQueue::Replace(const std::vector<float> &actions) {
    next_ = count_;
    ValidateActions(actions);
    for (size_t i = 0; i < count_; ++i)
        std::copy_n(actions.begin() + i * kJointCount, kJointCount, actions_[i].begin());
    next_ = 0;
}

Pose ActionQueue::Pop() {
    if (Empty())
        throw std::logic_error("empty action queue");
    return actions_[next_++];
}
}  // namespace so101
