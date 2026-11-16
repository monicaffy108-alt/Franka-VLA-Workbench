# D405 wrist-camera hand-eye calibration / D405 腕部相机手眼标定

`base_handeye_collect.py --profile d405` selects an **8 × 11 square**
checkerboard with **29 mm (0.029 m)** square sides: **7 × 10 = 70 inner
corners**. It selects `eye_in_hand`: keep the board stationary and the camera
rigidly attached to the end effector. This uses the camera service's intrinsics
for board pose estimation; it does not recalibrate camera intrinsics.

`--profile d405` 使用 **8 × 11 个方格、每格边长 29 mm（0.029 m）**的棋盘格，
检测 **7 × 10 = 70 个内角点**。标定模式为 `eye_in_hand`：棋盘格保持固定，
D405 刚性固定在末端。此流程使用相机服务提供的内参估计标定板位姿，
不重新标定相机内参。

If “8 × 11” denotes **inner corners** instead, add `--squares-x 9
--squares-y 12`. Explicit board/mode arguments override the preset. Without
`--profile`, existing defaults are unchanged. This preset neither selects a
camera serial nor modifies D435i configuration or existing calibration files.

如果“8 × 11”指的是**内角点**，则额外传入 `--squares-x 9 --squares-y 12`。
显式棋盘格和模式参数优先于预设；不传 `--profile` 时保留原默认值。
预设不会自动选择相机序列号，也不修改 D435i 配置或已有标定文件。

## Capture / 采集

Run from the repository root. Set `ROBOT_IP` to the actual robot address and
`READER` to the built `read_franka_state` executable. The serial and endpoint
below match `robots/franka/config/robot3.yaml`; verify the physical camera.
Reuse an already-running raw camera service; do not start a second process
on the same camera. If the reader runs remotely, add `--ssh-host` and provide
its remote executable path.

在仓库根目录运行。先将 `ROBOT_IP` 设置为实际机器人地址，`READER` 设置为
已编译的 `read_franka_state` 可执行文件路径。以下序列号及端点来自
`robots/franka/config/robot3.yaml`，请核对实际相机。复用正在运行的原始图像服务，
不要重复占用相机。如读取程序在远端，增加 `--ssh-host` 并使用远端程序路径。

```bash
.venv/bin/python calibration_tools/base_handeye_collect.py \
  --profile d405 --arm single \
  --camera-serial 262422273537 \
  --camera-url http://127.0.0.1:8765/raw/wrist \
  --reader "${READER:?Set the read_franka_state executable path}" \
  --robot-ip "${ROBOT_IP:?Set the actual robot address}"
```

Open `http://127.0.0.1:8767`. Use a new session for the new board; do not mix old
15 mm samples with 29 mm samples. The collector does not command robot motion.
After capture, solve the new session with:

打开 `http://127.0.0.1:8767`。新棋盘格使用新会话，不要混入旧的 15 mm 采样。
采集程序不会下发机器人运动指令。完成采集后，对新会话运行：

```bash
.venv/bin/python calibration_tools/solve_wrist_handeye.py \
  "${SESSION_DIR:?Set the newly captured session directory}" \
  --arm single --camera-serial 262422273537
```


## Distortion handling / 畸变处理

For nonzero `distortion.inverse_brown_conrady`, the collector requires
`pyrealsense2` in its own Python environment. It uses the RealSense SDK to
convert detected raw-image corners into ideal pinhole pixels before PnP, and
projects the fitted board back into the raw image with the SDK to evaluate the
existing 1 px RMS limit and draw pose axes. Zero PnP distortion is used only
for the corrected corner coordinates, never for uncorrected pixels.

对于非零的 `distortion.inverse_brown_conrady`，采集程序所在 Python 环境需要
安装 `pyrealsense2`。程序用 RealSense SDK 将原始图像角点转换为理想针孔像素，
再进行 PnP；随后通过 SDK 投影回原始图像，检查原有的 1 px RMS 门限并绘制
位姿坐标轴。只有校正后的角点在 PnP 中使用零畸变，不会对未校正像素直接清零。

Raw images, corner coordinates, camera intrinsics, distortion model and
coefficients remain unchanged in saved samples and candidate metadata.
Ordinary Brown-Conrady still uses OpenCV. Other unsupported nonzero models
remain rejected. This is distortion-model handling, not an intrinsic
recalibration or an automatic activation of hand-eye results.

保存的原始图像、角点坐标、相机内参、畸变模型和系数保持不变，候选结果也保留
原始相机元数据。普通 Brown-Conrady 仍走 OpenCV；其他不支持的非零畸变模型
仍然拒绝。本处理不重新标定内参，也不会自动启用手眼标定结果。
