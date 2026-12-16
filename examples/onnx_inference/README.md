# onnx_inference

提供 ACT 和 SmolVLA 的模型转换、离线推理与 SO-101 部署示例。

## 目录结构

```text
onnx_inference/
├── models/                         # 模型存放目录
├── tools/                          # 模型转换、模型量化、精度对比工具
├── cpp/                            # c++ 推理链路
├── python/                         # python 推理链路
├── requirements-act-pc.txt         # ACT pc 导出 / 量化 / 对比依赖
├── requirements-smolvla-pc.txt     # SmolVLA pc 导出 / 量化 / 对比依赖
├── requirements-act.txt            # ACT k3 python 依赖
├── requirements-smolvla.txt        # SmolVLA k3 python 依赖
└── README.md
```

## 使用入口

- 模型导出、量化、模型图修复、数值对比：[tools/README.md](tools/README.md)。
- python benchmark、离线测试、真机运行：[python/README.md](python/README.md)。
- c++ benchmark、离线测试、真机运行：[cpp/README.md](cpp/README.md)。

## SmolVLA 快速部署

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

真机运行前需导入当前从臂的标定。设备参数和命令见 [C++ 部署](cpp/README.md#smolvla-pipeline)。

## 其他部署方式

### ACT

1. [安装 python 依赖](tools/README.md#act-install)。
2. [下载已测试模型用于复现 benchmark](tools/README.md#act-models)，可跳过。
3. [从 safetensors checkpoint 导出 onnx fp32 模型](tools/README.md#act-export-fp32)。
4. [量化得到 int8 模型](tools/README.md#act-quant-int8)。
5. [对比 pytorch / onnx 输出](tools/README.md#act-compare)。
6. [python 推理](python/README.md#act-pipeline)，推荐。
7. [c++ 推理](cpp/README.md#act-pipeline)。

### SmolVLA 自训练模型

[模型转换工具](tools/README.md#smolvla-pipeline)支持导出 FP32 和从 FP32 一次生成 K3 优化版。Python 推理使用 FP32 模型，K3 优化版使用 C++ 入口。

## 性能数据

延迟随固件、运行库和散热条件变化。

### python benchmark

| 模型         | 配置      | 平均延迟  |
| ------------ | --------- | --------- |
| act-fp32     | ep 8 线程 | 1290.0 ms |
| act-int8     | ep 8 线程 | 210.9 ms  |
| smolvla-fp32 | ep 8 线程 | 8762.5 ms |

### c++ benchmark

| 模型         | 配置            | 平均延迟  |
| ------------ | --------------- | --------- |
| act-fp32     | ep 8 线程       | 1288.3 ms |
| act-int8     | ep 8 线程       | 195.1 ms  |
| smolvla-fp32 | ep 8 线程       | 9023.9 ms |
| smolvla-fp16 | 系统 EP，8 线程 | 1152.7 ms |
| smolvla-k3   | 系统 EP，8 线程 | 768.5 ms  |

SmolVLA 使用 K3-com260 和系统运行库 `2.0.8+20261202` 回放 16 组双相机数据。FP16 和 K3 优化版均采用 10 步去噪，统计预热后每个动作块的平均耗时。
