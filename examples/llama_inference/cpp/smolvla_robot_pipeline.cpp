// Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
// Run synchronous SmolVLA inference with offline, read-only and explicit control modes.

#include <algorithm>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "smolvla_policy.h"

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using so101::ActionQueue;
using so101::Arm;
using so101::Calibration;
using so101::CameraPair;
using so101::LoadCalibration;
using so101::Observation;
using so101::Pose;
using so101::ReadPreview;
using so101::ReadSample;
using so101::SmolVLA;
using so101::kChunkSteps;
using so101::kJointCount;

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void HandleStop(int) {
    stop_requested = 1;
}

enum class Mode { kOffline, kDryRun, kExecute };
struct Options {
    Mode mode = Mode::kOffline;
    fs::path model, replay, calibration, preview;
    std::string port = "/dev/ttyACM0";
    int top = -1, wrist = -1;
    int fps = 30, action_steps = 25, iterations = 0, warmup = 1;
    bool infer_every_tick = false, print_actions = false, dump_actions = false;
};

int ParseInteger(const std::string &text, int low, int high) {
    int value{};
    const char *end = text.data() + text.size();
    auto result = std::from_chars(text.data(), end, value);
    if (result.ec != std::errc() || result.ptr != end || value < low || value > high)
        throw std::invalid_argument("invalid integer: " + text);
    return value;
}

void PrintHelp() {
    std::cout << "SmolVLA SO-101 (default: offline)\n"
                << "  --offline [--replay DIR] [--dump-actions]  No devices\n"
                << "  --dry-run --calibration FILE  Read observations without motor commands\n"
                << "  --execute --calibration FILE  Send motor commands (direct cameras only)\n"
                << "  --camera top=N --camera wrist=N [--port PATH]  Default port /dev/ttyACM0\n"
                << "  --preview-pair FILE  Replace both cameras in dry-run only\n"
                << "  --model-dir DIR --warmup N (0..100, default 1) --max-iters N\n"
                << "  --fps N (1..30, default 30) --n-action-steps N (1..50, default 25)\n"
                << "  --infer-every-tick --print-actions\n";
}

void SetCamera(Options &opt, const std::string &spec) {
    const auto eq = spec.find('=');
    const auto name = spec.substr(0, eq);
    if (eq == std::string::npos || (name != "top" && name != "wrist"))
        throw std::invalid_argument("expected --camera top=N or wrist=N");
    int &index = name == "top" ? opt.top : opt.wrist;
    if (index != -1)
        throw std::invalid_argument("duplicate camera: " + name);
    index = ParseInteger(spec.substr(eq + 1), 0, 4095);
}

// Reject incompatible device and replay settings before loading the model.
void ValidateOptions(Options &opt) {
    if (opt.model.empty())
        opt.model = fs::canonical("/proc/self/exe").parent_path() / "../../models/smolvla-k3";
    if (!opt.replay.empty() && opt.mode != Mode::kOffline)
        throw std::invalid_argument("replay requires offline mode");
    if (!opt.preview.empty() && (opt.mode != Mode::kDryRun || opt.top != -1 || opt.wrist != -1))
        throw std::invalid_argument("--preview-pair is only for dry-run without --camera");
    if (opt.mode != Mode::kOffline) {
        if (opt.calibration.empty() ||
            (opt.preview.empty() && (opt.top < 0 || opt.wrist < 0 || opt.top == opt.wrist)))
            throw std::invalid_argument(
                "live mode requires --calibration and distinct top/wrist cameras");
        if (opt.dump_actions)
            throw std::invalid_argument("dump requires offline mode");
        if (!opt.iterations)
            opt.iterations = opt.mode == Mode::kDryRun ? 1 : opt.fps * 60;
    }
}

Options ParseOptions(int argc, char **argv) {
    Options opt;
    bool mode_set = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        auto value = [&]() -> std::string {
            if (i + 1 == argc || !*argv[i + 1] || std::string(argv[i + 1]).rfind("--", 0) == 0)
                throw std::invalid_argument(arg + " requires a value");
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h") {
            PrintHelp();
            std::exit(0);
        } else if (arg == "--offline" || arg == "--dry-run" || arg == "--execute") {
            if (mode_set)
                throw std::invalid_argument("choose exactly one mode");
            mode_set = true;
            if (arg == "--execute")
                opt.mode = Mode::kExecute;
            if (arg == "--dry-run")
                opt.mode = Mode::kDryRun;
        } else if (arg == "--camera") {
            SetCamera(opt, value());
        } else if (arg == "--model-dir" && opt.model.empty())
            opt.model = value();
        else if (arg == "--preview-pair")
            opt.preview = value();
        else if (arg == "--replay")
            opt.replay = value();
        else if (arg == "--calibration")
            opt.calibration = value();
        else if (arg == "--port")
            opt.port = value();
        else if (arg == "--warmup")
            opt.warmup = ParseInteger(value(), 0, 100);
        else if (arg == "--max-iters")
            opt.iterations = ParseInteger(value(), 1, 1000000);
        else if (arg == "--n-action-steps")
            opt.action_steps = ParseInteger(value(), 1, kChunkSteps);
        else if (arg == "--fps")
            opt.fps = ParseInteger(value(), 1, 30);
        else if (arg == "--infer-every-tick")
            opt.infer_every_tick = true;
        else if (arg == "--print-actions")
            opt.print_actions = true;
        else if (arg == "--dump-actions")
            opt.dump_actions = true;
        else
            throw std::invalid_argument("unknown or duplicate option: " + arg);
    }
    ValidateOptions(opt);
    return opt;
}

double ElapsedMs(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

template <typename T>
void PrintValues(const char *key, const T &values) {
    std::cout << key << "=[" << std::setprecision(9);
    for (size_t i = 0; i < values.size(); ++i)
        std::cout << (i ? "," : "") << values[i];
    std::cout << "]\n" << std::setprecision(3);
}

std::vector<float> Infer(SmolVLA &policy, const Observation &obs, const char *label, int index) {
    // Keep application records intact when stderr from GGML shares a log with stdout.
    std::cout.flush();
    const auto start = Clock::now();
    auto actions = policy.Predict(obs);
    const double elapsed = ElapsedMs(start);
    std::cout << "[" << label << " " << index << "] infer_ms=" << elapsed << " shape=50x6"
                << (obs.reference.empty() ? "" : " reference=PASS") << "\n";
    return actions;
}

// Warm up on the first record. Timed iterations start again from that same record.
void RunOffline(SmolVLA &policy, const Options &opt) {
    const auto dir = opt.replay.empty() ? opt.model / "sample" : opt.replay;
    std::vector<fs::path> inputs;
    if (fs::is_regular_file(dir / "observation.json"))
        inputs.push_back(dir);
    else {
        for (const auto &item : fs::directory_iterator(dir))
            if (item.is_directory())
                inputs.push_back(item.path());
        std::sort(inputs.begin(), inputs.end());
    }
    if (inputs.empty())
        throw std::runtime_error("no replay inputs");
    const int n = opt.iterations ? opt.iterations : int(inputs.size());
    auto obs = ReadSample(inputs.front());
    if (opt.replay.empty() && (obs.reference.empty() || obs.noise.empty()))
        throw std::runtime_error("default benchmark requires reference and fixed noise");
    for (int i = -opt.warmup; i < n && !stop_requested; ++i) {
        if (inputs.size() > 1 && i > 0)
            obs = ReadSample(inputs[i % inputs.size()]);
        auto actions = Infer(policy, obs, i < 0 ? "warmup" : "offline", i);
        if (i >= 0 && opt.dump_actions)
            PrintValues("actions", actions);
        if (i >= 0 && opt.print_actions)
            PrintValues("action",
                        std::vector<float>(actions.begin(), actions.begin() + kJointCount));
    }
}

// Refresh the observation only when the action queue is consumed or per-tick inference
// is requested. The arm stays read-only through preflight and the first prediction.
void RunLive(SmolVLA &policy, const Options &opt, const Calibration &calibration) {
    const bool execute = opt.mode == Mode::kExecute;
    // Validate this SO-101 model against its package before opening either device.
    const auto sample = ReadSample(opt.model / "sample");
    if (sample.reference.empty() || sample.noise.empty())
        throw std::runtime_error("missing SO-101 preflight");
    for (int i = 0; i < std::max(1, opt.warmup) && !stop_requested; ++i)
        Infer(policy, sample, "preflight", i);
    if (stop_requested)
        return;
    std::unique_ptr<CameraPair> video;
    if (opt.preview.empty())
        video = std::make_unique<CameraPair>(opt.top, opt.wrist, opt.fps);
    Arm arm(calibration, opt.port, execute);
    ActionQueue queue(opt.action_steps);
    Observation obs;
    std::cout << "[robot] mode=" << (execute ? "execute" : "dry-run") << " ";
    if (video)
        std::cout << "top=" << opt.top << " wrist=" << opt.wrist;
    else
        std::cout << "preview_pair=" << opt.preview;
    std::cout << " port=" << opt.port << " queue=" << opt.action_steps << " task=" << obs.task
                << "\n";
    int sent = 0, predictions = 0, ticks = 0;
    for (int i = 0; i < opt.iterations && !stop_requested; ++i) {
        const auto start = Clock::now();
        const bool refresh = queue.Empty() || opt.infer_every_tick;
        if (refresh)
            obs.images = video ? video->Capture() : ReadPreview(opt.preview.string());
        if (stop_requested)
            break;
        obs.state = arm.Read();
        if (stop_requested)
            break;
        if (refresh) {
            std::cout << "[obs] top=" << obs.images[0].cols << "x" << obs.images[0].rows
                        << " wrist=" << obs.images[1].cols << "x" << obs.images[1].rows << " ";
            PrintValues("state", obs.state);
            queue.Replace(Infer(policy, obs, "live", i));
            ++predictions;
            std::cout << "[refresh] observation_to_action_ms=" << ElapsedMs(start) << "\n";
        }
        const auto action = queue.Pop();
        if (stop_requested)
            break;
        if (refresh) {
            Pose delta{};
            for (size_t j = 0; j < kJointCount; ++j)
                delta[j] = action[j] - obs.state[j];
            PrintValues("first_step_delta", delta);
        }
        const auto raw = arm.ToTargets(action);
        if (execute && !stop_requested) {
            arm.Enable();
            if (stop_requested)
                break;
            arm.Send(raw);
            ++sent;
        }
        if (opt.print_actions) {
            PrintValues("action", action);
            PrintValues("target_ticks", raw);
        }
        ++ticks;
        std::this_thread::sleep_until(start + std::chrono::duration<double>(1.0 / opt.fps));
    }
    std::cout << "[robot] ticks=" << ticks << " predictions=" << predictions << " commands=" << sent
                << "\n";
}
}  // namespace

int main(int argc, char **argv) try {
    std::signal(SIGINT, HandleStop);
    std::signal(SIGTERM, HandleStop);
    auto opt = ParseOptions(argc, argv);
    Calibration calibration{};
    if (opt.mode != Mode::kOffline)
        calibration = LoadCalibration(opt.calibration);
    const auto start = Clock::now();
    SmolVLA policy(opt.model);
    std::cout << std::fixed << std::setprecision(3) << "[smolvla] load_ms=" << ElapsedMs(start)
                << "\n";
    if (opt.mode == Mode::kOffline)
        RunOffline(policy, opt);
    else
        RunLive(policy, opt, calibration);
    std::cout.flush();
    return stop_requested ? 130 : 0;
} catch (const std::exception &error) {
    std::cerr << "Error: " << error.what() << "\n";
    return stop_requested ? 130 : 1;
}
