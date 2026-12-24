# LeRobot SmolVLA 双摄推理（llama.cpp）

在 SpacemiT K3 上通过 `libvla.so` 加载配套的两个 GGUF 文件，用 SO-101 从臂的俯视图、腕部图和六维关节状态预测抓取动作。示例使用绿方块任务的第 100000 步微调模型，每次输出 50 步六维绝对目标。

## 1. 安装与离线推理

在支持 IME2 的 K3 上进入 SpacemiT Robot SDK 的示例目录。构建使用 CMake 3.18 或更高版本、C++17 和 SDK 中的 `components/peripherals/motor`。安装下列 deb 会更新系统中的 llama.cpp 和 SPERT。

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake libopencv-dev python3 dpkg coreutils \
  ca-certificates curl patchelf spacemit-tcm

cd ~/spacemit_robot/components/thirdparty/lerobot/examples/llama_inference
bash tools/prepare_llama_debs.sh
sudo apt-get install --no-remove \
  ./output/debs/spacemit-runtime_0.7.6+20261224_riscv64.deb \
  ./output/debs/llama.cpp-tools-spacemit_0.2.5+20261224+so101.1_riscv64.deb

mkdir -p output
curl -fL --retry 3 -o output/SmolVLA-SO101-GGUF.tar.gz \
  https://archive.spacemit.com/spacemit-ai/model_zoo/vla/SmolVLA-SO101-GGUF.tar.gz
python3 tools/prepare_smolvla_k3.py --model-archive output/SmolVLA-SO101-GGUF.tar.gz
bash cpp/build_smolvla_robot_cpp.sh
cpp/run_smolvla_robot_pipeline.sh --offline
```

- [deb 准备脚本](tools/prepare_llama_debs.sh)从 [llama.cpp 归档](https://archive.spacemit.com/ros2/llama.cpp/) 下载两个原始 deb，移除 llama.cpp 包内重复的 SPERT、TCM 库和构建机的库搜索路径，生成本地版本 `+so101.1`。SPERT 由 `spacemit-runtime` 提供，TCM 由系统源的 `spacemit-tcm` 提供。
- [接口包](assets/smolvla-so101-sdk-20261224.tar.gz)随示例源码提供，包含 K3 预编译的 `libvla.so`、`vla_service.h` 和离线样本。llama.cpp deb 中的 `llama-vla` 是独立命令行工具。C++ 示例在进程内调用 `libvla.so`，使用系统安装的 llama.cpp、MTMD 和 GGML。
- [模型准备脚本](tools/prepare_smolvla_k3.py)将两个 GGUF 文件和样本解压到 `models/smolvla-k3/`，将头文件和接口库解压到 `runtime/`。从配套的旧版离线部署包迁移时，脚本复用内容相同的模型和样本，将旧运行库备份到 `output/legacy-*/runtime/`。

`--offline` 从 `models/smolvla-k3/sample/` 读取双摄图像、关节位置、任务文本和固定噪声，无需连接机械臂和相机。程序默认预热一次，再生成 50 步动作。每步包含 5 个关节角度和 1 个夹爪目标。

## 2. 选择运行模式

| 模式                | 输入                                 | 电机操作                             |
| ------------------- | ------------------------------------ | ------------------------------------ |
| `--offline`（默认） | 示例样本或 `--replay DIR`            | 不打开串口                           |
| `--dry-run`         | 双摄或本机预览帧、从臂标定和实时位置 | 仅读取位置，不初始化电机，不切换扭矩 |
| `--execute`         | 直接采集双摄图像、从臂标定和实时位置 | 初始化并发送位置命令，退出时尝试卸力 |

### 2.1 只读推理（dry-run）

将串口、相机编号和标定文件路径替换为实际值。`top` 对应俯视相机，`wrist` 对应手腕相机。关闭占用这些设备的其他程序。

```bash
calib="$HOME/.cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json"
cpp/run_smolvla_robot_pipeline.sh --dry-run \
  --port /dev/ttyACM0 --camera top=11 --camera wrist=9 \
  --calibration "$calib" --max-iters 26 --n-action-steps 25 --print-actions
```

本例运行 26 个控制周期，在第 0 和第 25 个周期采集图像并推理。`--print-actions` 打印每步的动作和舵机目标计数。添加 `--infer-every-tick` 可在每个周期重新推理。

### 2.2 真机运行

**以下命令会让机械臂运动。** 沿用只读推理时的标定文件、串口和相机编号。若首步偏差过大、相邻目标突变或目标超出标定范围，请勿启动。编码器限位不提供避障或单步位移限制。清空机械臂运动范围，做好停机和防坠准备。程序退出时会尝试卸力，机械臂可能下落。

```bash
cpp/run_smolvla_robot_pipeline.sh --execute \
  --port /dev/ttyACM0 \
  --camera top=11 \
  --camera wrist=9 \
  --calibration "$calib" \
  --n-action-steps 25 \
  --print-actions
```

`--execute` 在首次发送目标前初始化电机。每执行 25 步动作，程序重新采集双摄图像和关节状态，继续推理并下发动作。默认运行 `fps × 60` 个周期，按默认频率 30 Hz 计算共 1800 个周期。同步推理可能使实际运行时间超过 60 秒。按 `Ctrl+C` 可请求停止。

## 3. 代码与工具

| 文件                                               | 用途                                                                                                    |
| -------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| [推理入口](cpp/smolvla_robot_pipeline.cpp)         | 采集观测、调用策略并管理动作队列                                                                        |
| [策略适配器](cpp/smolvla_policy.cpp)               | 加载 GGUF 模型并调用 `libvla.so`                                                                        |
| [SO-101 接口](cpp/so101_robot.cpp)                 | 读写舵机、采集双摄图像并换算关节位置                                                                    |
| [回放转换工具](tools/export_smolvla_replay.py)     | 将 [ONNX 双摄回放](../onnx_inference/tools/export_smolvla_replay.py)和 `runtime.txt` 转换为离线推理输入 |
| [静态测试](test/test_static_functional.sh)         | 覆盖脚本语法、安装流程和回放转换                                                                        |
| [只读模式测试](test/test_smolvla_dry_run.py)       | 通过模拟串口运行只读模式，图像源由 `SMOLVLA_TEST_CAMERAS` 或 `SMOLVLA_TEST_PREVIEW` 指定                |
| [K3 性能统计](test/test_smolvla_k3_performance.sh) | 预热 4 次后统计 12 次推理延迟，默认输出到 `output/logs/`                                                |

独立检出 LeRobot 时，给构建脚本传入 `-DMOTOR_DIR=/path/to/components/peripherals/motor`。x86 Linux 主机可编译适配器和单元测试，K3 推理程序仅在 RISC-V 64 位平台上链接。

使用旧版离线部署包时，`python3 tools/prepare_smolvla_k3.py --bundle DIR` 加载包内运行库。若需同时保留两种运行方式，请使用独立的示例目录。

### 3.1 离线回放

Python 测试和回放转换需要 Python 3.10 或更高版本及 NumPy。将下例中的路径替换为回放文件和对应的元数据路径。输出目录 `replay/` 应为新目录。

```bash
python3 tools/export_smolvla_replay.py \
  --frames /path/to/holdout.bin --runtime /path/to/runtime.txt --output replay
cpp/run_smolvla_robot_pipeline.sh --offline --replay replay --dump-actions
```

转换时可用 `--noise FILE` 指定固定噪声文件，每条记录包含 50 × 32 个小端 FP32 值。程序按样本目录名排序，每个样本默认推理一次，`--dump-actions` 输出完整的 50 × 6 个动作值。
