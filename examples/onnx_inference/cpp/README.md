# c++

c++ onnx benchmark 与真机测试入口。以下命令除非单独说明，均在 `examples/onnx_inference/` 目录下执行。

## ACT pipeline

### 前置文件

```bash
# 模型
ls -l models/onnx/act-fp32/act.onnx
ls -l models/onnx/act-int8/act.q.onnx

# 输入
ls -l models/onnx/act-fp32/act_norm_stats.txt
ls -l cpp/inputs/images.npy
ls -l cpp/inputs/state_deg.npy
```

模型下载、onnx 导出、int8 量化、输入生成见 [tools/README.md](../tools/README.md#act-pipeline)。

### 安装依赖

```bash
sudo apt-get update
sudo apt-get install -y spacemit-onnxruntime python3-spacemit-ort
```

### 构建

k3 板端可使用系统 onnx runtime 和 spacemit ep：

```bash
cd cpp
mkdir -p build && cd build
cmake ..
make -j4
```

如需指定 ort sdk：

```bash
cmake .. -DSPACEMIT_ORT_DIR=/path/to/spacemit-ort-sdk
```

真机测试编译：

```bash
cd cpp
rm -rf build && mkdir build && cd build
cmake .. -DACT_ROBOT_HW=ON
make act_evaluate -j4
```

`ACT_ROBOT_HW=ON` 会打开 ACT 真机入口编译；不传时只编译离线 benchmark。

### benchmark

```bash
cd cpp/build
./act_benchmark ../../models/onnx/act-fp32/act.onnx \
  --images-npy ../inputs/images.npy \
  --state-npy ../inputs/state_deg.npy \
  -s -t 8 -a "8;9;10;11;12;13;14;15" \
  -n 20 -w 3
```

参数说明：

- `--images-npy`：离线图像输入。
- `--state-npy`：离线机械臂 state 输入。
- `-s`：启用 spacemit ep；不传则使用 cpu。
- `-t`：线程数，示例为 `8`。
- `-a`：线程绑核列表，示例为 `8;9;10;11;12;13;14;15`。
- `-n`：正式计时次数，示例为 `20`。
- `-w`：warmup 次数，示例为 `3`。

将模型替换为 `../../models/onnx/act-int8/act.q.onnx` 可测试 ACT int8。

### 真机运行

```bash
cd cpp/build
./act_evaluate ../../models/onnx/act-int8/act.q.onnx \
  --stats ../../models/onnx/act-fp32/act_norm_stats.txt \
  --port /dev/ttyACM0 --camera top=15 --camera wrist=13 \
  --fps 30 --episode-time 180 \
  -s -t 8 -a "8;9;10;11;12;13;14;15"
```

参数说明：

- `--stats`：ACT 归一化和 so-101 标定元数据，需提前生成。
- `--port`：机械臂串口，默认 `/dev/ttyACM0`。
- `--camera`：相机名和设备编号，与数采和训练时一致。
- `--fps`：动作控制频率，默认 `30`。
- `--episode-time`：真机运行时长，默认 `180` 秒。

## SmolVLA pipeline

### 双相机模型

SO-101 双相机抓取绿方块使用 [SmolVLA FP16 K3 优化模型](https://archive.spacemit.com/spacemit-ai/model_zoo/vla/smolvla/models/onnx/so101_smolvla_pick_green_cube_2cam_100k_fp16_k3_optimized.tar.gz)。任务指令为 `Place the green cube into the box`，相机顺序为 `top`、`wrist`，每次输出 50 步六维动作。

**1. 安装依赖**

在 K3 上执行以下命令。推理使用系统提供的 SpacemiT ONNX Runtime，参考版本为 `2.0.8+20261215`。

```bash
cd ~/spacemit_robot/components/thirdparty/lerobot/examples/onnx_inference
sudo apt-get update
sudo apt-get install -y curl build-essential cmake pkg-config libopencv-dev spacemit-onnxruntime python3-numpy
```

**2. 下载并解压模型**

脚本下载并校验约 578 MiB 的优化包，复用已有模型和设备标定。

```bash
python3 tools/prepare_smolvla_k3.py --published
```

**3. 构建并离线运行**

离线模式使用合成输入，无需连接相机和机械臂。

```bash
unset SPACEMIT_ORT_DIR
cpp/build_smolvla_robot_cpp.sh SYSTEM
cpp/run_smolvla_robot_pipeline.sh --k3-optimized --offline
```

默认预热 1 次，计时 3 次。输出中的 `mean_ms` 表示生成一个动作块的平均耗时，`chunk=50x6` 表示动作步数和通道数。

### SO-101 真机运行

使用两路 USB 相机和 SO-101 从臂。俯视相机对应 `top`，腕部相机对应 `wrist`。下例使用串口 `/dev/ttyACM0` 和视频设备 15、13，请按实际连接修改。

```bash
cd ~/spacemit_robot/components/thirdparty/lerobot/examples/onnx_inference
ls -l /dev/serial/by-id/
ls -l /dev/v4l/by-id/
```

首次使用或更换从臂时，在安装了 LeRobot 的环境中完成标定。已有当前从臂的标定文件可直接导入。

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=my_awesome_follower_arm
```

将本机标定写入示例模型的 `runtime.txt`。工具保留已有标定，若已有不同标定，请为新设备使用独立的模型目录。

```bash
calib=~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_awesome_follower_arm.json
python3 tools/prepare_smolvla_k3.py --published --calibration "$calib"
```

先读取真实图像和关节状态，计算动作但不发送推理目标。

```bash
cpp/run_smolvla_robot_pipeline.sh --k3-optimized --dry-run --max-iters 1 \
  --port /dev/ttyACM0 --camera top=15 --camera wrist=13
```

**以下命令会驱动机械臂。** 确认标定与相机顺序正确、动作范围符合当前场景、工作区无人且现场可随时停止后执行。

```bash
cpp/run_smolvla_robot_pipeline.sh --k3-optimized \
  --port /dev/ttyACM0 --camera top=15 --camera wrist=13 --n-action-steps 25
```

`--denoise-steps` 默认 10，决定每个动作块的去噪次数。`--n-action-steps` 决定每次推理后执行多少步动作，再重新采集图像和关节状态。

### 录像回放

在 PC 的 SDK 根目录执行，使用 Python 3.10 或更高版本和 LeRobot v3 数据集。以下示例从 `annyi/record-green-cube` 的第 24 至 39 号片段各取一帧，导出双路图像和同步关节状态。按提示输入 K3 的 SSH 登录地址。

```bash
cd components/thirdparty/lerobot/examples/onnx_inference
python3 -m venv ~/.smolvla-k3
source ~/.smolvla-k3/bin/activate
python -m pip install numpy av pyarrow opencv-python-headless
python tools/export_smolvla_replay.py \
  --dataset ~/.cache/huggingface/lerobot/annyi/record-green-cube \
  --runtime tools/smolvla_native/so101_green_cube.txt \
  --start-episode 24 --count 16 --output models/replay.bin
printf 'K3 SSH (user@host): '
read -r K3
target=spacemit_robot/components/thirdparty/lerobot/examples/onnx_inference
scp models/replay.bin "${K3}:$target/models/"
```

在 K3 上回放。每次使用一组新的双路图像和对应状态，`--replay` 自动进入离线模式。

```bash
cd ~/spacemit_robot/components/thirdparty/lerobot/examples/onnx_inference
cpp/run_smolvla_robot_pipeline.sh --k3-optimized --replay models/replay.bin --seed 42
```

可加 `--dump-actions` 输出完整动作。如需对比 5 步去噪，可加 `--denoise-steps 5 --velocity-correction`。速度修正仅用于离线 2、3、5 步推理。

### 运行参数

| 参数                          | 用途                                                     |
| ----------------------------- | -------------------------------------------------------- |
| `--k3-optimized`              | 选择双图优化模型及其 `runtime.txt`，需使用 `SYSTEM` 构建 |
| `--offline`                   | 使用合成输入，不打开相机或串口                           |
| `--replay FILE`               | 从文件读取预处理后的图像与状态，不访问硬件               |
| `--warmup N`、`--max-iters N` | 预热次数和正式迭代上限                                   |
| `--dry-run`                   | 读取相机和机械臂状态，不发送推理目标                     |
| `--no-motors`                 | 不连接串口，使用归一化后的零状态                         |
| `--debug-numerics`            | 输出各阶段的数值范围和非有限值计数                       |
| `--infer-every-tick`          | 每轮重新推理，不复用待执行的动作序列                     |

### 其他模型

使用自定义优化模型时，传入 `--k3-optimized --model-dir models/onnx/smolvla-k3-custom`，运行参数从模型目录读取。使用原有 FP16 图修复版或三相机模型时，省略 `--k3-optimized` 并指定对应文件。

```bash
cpp/run_smolvla_robot_pipeline.sh --offline \
  --model-dir models/onnx/smolvla-fp16-surgeried \
  --runtime models/onnx/smolvla_runtime.txt

cpp/run_smolvla_robot_pipeline.sh --dry-run --max-iters 1 \
  --model-dir models/onnx/smolvla-3cam-fp16-surgeried \
  --runtime models/onnx/smolvla_runtime_3cam.txt \
  --port /dev/ttyACM0 --camera camera1=3 --camera camera2=1 --camera camera3=5
```

旧版 `EP204` 构建入口继续支持原模型。无参数构建沿用 `EP204`，使用系统运行库时请显式指定 `SYSTEM`。
