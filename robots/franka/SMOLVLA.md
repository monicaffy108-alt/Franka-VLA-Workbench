# Single-wrist SmolVLA and RoboLab / 单腕部相机 SmolVLA 与 RoboLab

The standalone runner calls a local LeRobot process with wrist RGB, TCP pose,
and Robotiq aperture. The native Env decodes a prefix of the relative LIBERO
OSC actions and uses RoboLab IK to solve each row from the same measured pose
and Jacobian at the start of the block. It submits normalized joint increments
and binary gripper targets to the existing C++ policy executor. C++ anchors each
row to the measured joints at its own 15 Hz tick; there is no wait for a
Cartesian goal to settle between rows. IK is not recomputed at each tick.
The runner reads a fresh wrist observation before the next prediction.

独立入口把腕部 RGB、TCP 位姿和 Robotiq 开度传给本机 LeRobot 推理进程。Native Env
截取一批 LIBERO 相对 OSC 动作，用该批起点的实测位姿和雅可比逐条求 RoboLab IK，
再把归一化关节增量和二值夹爪目标交给现有 C++ 策略执行器。C++ 以 15 Hz 推进；
每步用当时实测的关节位置作基准，不再逐条等 TCP 到位，也不会逐步重新求 IK。
下一批推理前，runner 会重新读取腕部观测。

The block uses the existing native policy lease, lead and joint limits,
timeouts, cancellation, and final hold. The DROID input format and the Cartesian
primitives' progress checks are unchanged.

动作块沿用已有的策略租约、关节目标领先量限制、关节限位、超时、取消及结束保持。
DROID 的输入格式和笛卡尔原语的进度保护不变。

## Prerequisites / 前置条件

- Use a separate Python environment with `lerobot[smolvla]==0.4.4`; it needs
  local `lerobot/smolvla_libero` weights and local
  `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` config and tokenizer files. The
  runner does not download weights. / 模型在独立 Python 环境中运行，使用
  `lerobot[smolvla]==0.4.4` 和本地模型、配置及分词器文件；启动时不会下载权重。
- Restart the native Env with the current code. The runner **does not** start
  or enable the Env or its control bridge. It requires the configured wrist
  camera to be available. Check the integration using a mock Env first. /
  用当前代码重启 Native Env，确认配置里的腕部相机可用。runner **不会**启动
  或使能 Env 和控制桥，建议先对接 mock Env 验证。
- The LIBERO checkpoint was trained in simulation. The rig's TCP frames and
  Robotiq aperture are not calibrated to the training setup. Gripper direction
  maps to open/closed goals; zero input retains the last binary target in
  the block, initialized to the nearer endpoint. The bridge uses pi0.5's
  15 Hz cadence, not LIBERO's original timing. Mock results do not establish
  physical tracking or grasp success. /
  权重在仿真中训练；真机的 TCP 坐标和 Robotiq 开度没有按训练环境校准。夹爪方向
  转为开合目标；输入为零时沿用本批上一条二值目标，初值取离实测开度较近的端点。
  控制桥沿用 pi0.5 的 15 Hz，而不是 LIBERO 原有的控制节奏。mock 结果不证明
  真机能跟踪或抓取。

## Run against a mock Env / 连接 mock Env

From the repository root, with an existing, enabled **mock** Env and a wrist
frame source, set the model paths and the mock RPC address:

在仓库根目录，先准备已启动、已使能的 **mock** Env 和腕部画面源，再设置下面的路径
和 mock RPC 地址：

```bash
.venv/bin/python -m robots.franka.run_smolvla \
  --env-endpoint "$MOCK_ENV_ENDPOINT" \
  --model-python "$SMOLVLA_PYTHON" \
  --checkpoint "$SMOLVLA_CHECKPOINT" \
  --vlm-path "$SMOLVLA_VLM_CONFIG" \
  --task "Pick up the pink cube." \
  --chunks 2 --steps-per-chunk 2 \
  --output-dir "$SMOLVLA_RUN_DIR"
```

`--chunks` controls the number of observation and inference rounds.
`--steps-per-chunk` can shorten the predicted prefix further. The Env always
applies the configured `native_control.droid_actions.execution_horizon` (8 by
default); it never executes the discarded tail. `poses.jsonl` has one record
per completed block: the OSC prefix, executed row count, the C++ policy trace
with measured and bounded joint positions, and the observed TCP pose at the
end of the block (4×4, column-major in the Env base frame). Block completion
means the timed rows finished, not that each Cartesian displacement was reached.
The runner shuts down its model process and leaves Env ownership with its launcher.

`--chunks` 控制采集和推理轮数，`--steps-per-chunk` 可进一步缩短预测前缀。
Env 始终按 `native_control.droid_actions.execution_horizon` 截取（默认 8 条），
未选中的后续动作不执行。`poses.jsonl` 每个已完成的动作块写一条记录：OSC 前缀、
执行条数、包含实测关节值与限幅后关节目标的 C++ 策略跟踪，以及批末读回的 TCP 位姿
（Env 底座坐标系下按列展开的 4×4 变换）。动作块完成表示定时动作已执行，
不表示每条笛卡尔位移都到位。runner 退出时关闭其模型进程，不接管外部 Env。
