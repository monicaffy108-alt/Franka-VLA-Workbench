# D435i fixed-board TCP touch calibration / 固定棋盘 TCP 触碰标定

This workflow calibrates the external **color optical camera frame** relative to
robot base using a known TCP contact point. It does **not** estimate TCP offset,
recalibrate intrinsics/depth, activate arm motion, or install controller settings.
`guided` and `touch` DO command real gripper closure by default.
It is separate from `base_handeye_collect.py`, whose eye-to-hand workflow requires
a board mounted to the moving end effector.

本流程用已确认的夹爪 A 点触碰固定棋盘，求 D435i **彩色光学坐标系到机器人基座**
的变换；不重新拟合 A 点偏移、不标定相机内参或深度、不自动移动机械臂、不改控制 TCP。
`guided` 和 `touch` 默认会真实闭合夹爪，并在交互采集期间持续监测闭合状态。
相机和棋盘在整个会话期间保持固定。原手眼采集脚本要求棋盘随末端运动，不能用于此流程。

## Prerequisites / 准备

- Robot: `172.16.0.60`; reader: `build/calibration_tools/read_franka_state`.
- D435i serial: `335222074065`; existing raw color service: `http://127.0.0.1:8765/raw/base`.
- Board: **8 × 11 squares**, **29 mm** sides, **7 × 10 internal corners**. The printed 15 mm label is incorrect for this physical board.
- Point A: fully closed gripper, fingertips up, facing the indicator-light face,
  observer-left finger's outer front corner. Keep the same closed state for every touch.
- Tip preset: `config/robot60_closed_contact_A.json`; approximately `[7.05, 4.86, -3.37] mm`
  in EE. It records the user's confirmation of the model calculation; this is not
  a pivot-measured calibration. Actual `F_T_EE` must match the preset's 174 mm EE frame.
- `guided` / `touch` close the gripper via the existing exclusive SDK helper,
  then monitor feedback independently of the read-only arm-state reader.
  The device must already be activated and free of faults; no automatic reset,
  homing, activation or recovery is performed.
- Default registers come from `pi05_control/config/bridge.robot60.json`:
  closed target 227, speed 64, force 64. These are register values, not radians
  or forces in newtons. Another owner of the serial port causes startup to fail.

启动 `guided` / `touch` 前，让夹爪离开棋盘和物体、手指离开夹爪开合区域；程序会先
闭合并确认到位，然后才提示触碰。使用同一个硬质角点轻触，保持停稳，不要压弯或
推移棋盘。机械臂仍由你手动定位，终端按 Enter 只记录状态。读状态时的 EE 定义
与预设不一致会拒绝采集，不会自动覆盖机器人设置。

## 1. Capture and number the board / 保存棋盘编号图

Run from the repository root in the existing `.venv`. Reuse the raw camera
service if it is already running. If no camera service is running and D435i is
not owned by another process, start it in a separate terminal:

```bash
cd /home/chiangkaishek/RPent
.venv/bin/python calibration_tools/raw_camera_service.py \
  --base-serial 335222074065 --port 8765
```

先让夹爪离开棋盘视野，整块棋盘及边框清晰可见。不要重复启动已运行的相机服务。
在采集终端执行：

```bash
cd /home/chiangkaishek/RPent
export SESSION_DIR="/home/chiangkaishek/RPent/calibration_tools/sessions/d435i_touch_robot60_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
.venv/bin/python calibration_tools/fixed_board_touch.py init \
  --session "$SESSION_DIR" \
  --robot-ip 172.16.0.60 \
  --reader /home/chiangkaishek/RPent/build/calibration_tools/read_franka_state \
  --camera-serial 335222074065 \
  --camera-url http://127.0.0.1:8765/raw/base
```

Open `$SESSION_DIR/board_numbered.png`. **Use the labels in this saved image.**
Labels are `(x,y)`, zero-based, with x=0..6 and y=0..9. The origin is the detector's
color-anchored first inner corner, not necessarily the top-left of the displayed
image. Do not count paper edges or switch to a different origin mid-session.

打开输出目录中的 `board_numbered.png`，严格按图中的 `(x,y)` 编号触碰黑白交界的
内角点。编号从 0 开始，不是行列从 1 开始，也不是纸张四个角。编号方向由检测器
确定，可能与屏幕左右上下不同。若无法辨认编号，请放大该图后再采集。

## 2. Guided manual touch capture / 引导触碰

```bash
.venv/bin/python calibration_tools/fixed_board_touch.py guided --session "$SESSION_DIR"
```

The guide requests twelve fit corners `(0,0)`, `(6,0)`, `(0,9)`, `(6,9)`,
`(3,0)`, `(3,9)`, `(0,2)`, `(6,2)`, `(0,7)`, `(6,7)`, `(2,4)`, `(4,5)`,
followed by six held-out validation corners `(0,4)`, `(6,4)`, `(3,5)`, `(1,1)`,
`(5,8)`, `(3,7)`.
Startup issues one close command and waits for three consecutive closed feedback
samples. While waiting for operator input, status polling continues about every
50 ms without repeating close commands. Move the physical A point to the requested
corner, stop, then press Enter.
Use `q` or Ctrl+C to stop. Restart `guided` with the same session path to resume;
each accepted sample is saved immediately. Do not rerun `init` for an existing session.

依次手动触碰终端指定的 12 个拟合点和 6 个验证点，每次停稳后按 Enter；采集前后
两次只读状态检查间隔约 0.2 秒，位置漂移超过 0.5 mm 等条件会拒绝记录。
验证点不参与拟合。中断后保留原目录并重新运行 `guided`，已采点会跳过。
若打开新终端，请将 `SESSION_DIR` 设回原会话目录，不要生成新的时间戳。

Inspect and repeat a mistaken touch without deleting its record:

```bash
.venv/bin/python calibration_tools/fixed_board_touch.py status --session "$SESSION_DIR"
# Replace 1 with the incorrect sample index shown by status.
.venv/bin/python calibration_tools/fixed_board_touch.py exclude --session "$SESSION_DIR" --index 1
.venv/bin/python calibration_tools/fixed_board_touch.py guided --session "$SESSION_DIR"
```

For additional individually selected points, use `touch --corner X Y --role fit`
or `--role validation`. It also waits for Enter before reading state. Each active
corner is unique across both sets; exclude before retrying. Guided corner roles
must match the guide. Do not repeatedly tune the transform against the same
validation points and treat those points as independent validation.

## 3. Recheck the fixed board and solve / 复查并求解

Move the arm out of the image manually. Keep camera and board fixed throughout
capture; moving them away and back is not a valid session even if the final image
looks similar. The final image check cannot detect every intermediate movement.

```bash
.venv/bin/python calibration_tools/fixed_board_touch.py check-board --session "$SESSION_DIR"
.venv/bin/python calibration_tools/fixed_board_touch.py solve --session "$SESSION_DIR"
```

`check-board` compares camera identity/intrinsics and numbered image corners with
the initial frame (RMS ≤1 px, max ≤2 px). A failed recheck invalidates any prior
check. Every new touch or exclusion also requires a new recheck.

求解通过 SVD 刚体配准获取 `T_base_board`，不拟合尺度，再计算：

`T_base_camera = T_base_board @ inverse(T_camera_board)`.

Each solve writes a new `touch_result_<timestamp>.json` with transforms, raw-camera
intrinsics, sample identities, source-manifest hash, and fit/validation errors.
The default quality gates are fit RMS ≤3 mm, validation RMS ≤5 mm, and maximum error ≤6 mm for both sets. These are
acceptance thresholds, not a promised physical accuracy. Failed fits write a
rejected report and exit with code 2. No result is automatically installed.

每次求解生成独立报告，检查 `quality_passed` 和 `residuals_mm`；不通过时先查看触点
和编号，排除错误点后重采、复查、重算。旧结果不会被覆盖，但新增或排除采样后旧
报告不再代表当前会话，请使用最后一次求解结果。输出包含 `T_base_camera`（米）
及逆变换；这是本流程专用报告，不能直接送入原双臂手眼导出器。

Board-plane holdouts do not establish off-plane accuracy, depth accuracy, or
eliminate a systematic TCP/model error. Before downstream use, independently
check the transform with additional points relevant to the intended workspace.

平面内验证不等于已验证空间中任意高度的精度，也不保证深度精度；相同的系统性
TCP 误差可能仍被外参吸收。机器人未闭合、接触点改变、EE 定义或安装方式变化后，
本结果不再适用。

## Code references / 实现参考

- `phanghonghao/qarm-fruit-sorting/python/touch_three_corners.py`: operator touch/corner association.
- `nghiaho12/rigid_transform_3D/python/rigid_transform.py`: point-pair rigid registration approach.
- RPent's existing `CaptureConfig`, `Collector`, `CameraGeometry`, state checks and
  JSON helpers are reused. The new orchestration/fit code is implemented locally;
  no external robot-motion driver is copied or executed.


## Gripper ownership and exit behavior / 夹爪保持与退出

Build the existing SDK helper once if it is absent (compilation sends no commands):

```bash
cmake -S pi05_control -B build/pi05_control
cmake --build build/pi05_control --target pi05_gripper_tool -j 2
```

The Python monitor is the helper's sole client. The existing driver acquires an
exclusive serial lock, and the helper has a 250 ms command watchdog. Activation
must already be complete. Closure requires command echo 227, position within one
register count, and stationary arrival with no object detection. Feedback is
checked before and after each touch, recorded alongside robot states, and checked
again during solving. Unexpected opening, object stop, fault, stale feedback or
helper exit latches an error, requests STOP and aborts acquisition. It never
repeatedly recloses against an obstruction. Failed STOP acknowledgement is reported.

采集期间的等待提示不会暂停夹爪反馈监测。夹物、闭合位置丢失、故障或超时会终止
采集，即使你尚未按 Enter；不会自动重启闭合、清除故障或继续使用未经确认的触点。
按 q、Ctrl+C、终端关闭或采集完成后，程序发送 STOP、释放串口；**不发送张开命令**。
退出后不再主动保持或监测闭合；不能将 STOP 等同于持续力保持。

`init`, `status`, `exclude`, `check-board` and `solve` do not command the gripper.
Use `--gripper-tool PATH` / `--gripper-profile PATH` on `guided` or `touch` only
when intentionally selecting another helper/profile. `--gripper-mode manual`
explicitly disables this automatic control and records the samples as manually
maintained, without verified gripper feedback. Do not use manual mode to bypass
failed automatic closure checks.

`init` 只是棋盘图像初始化；保持闭合从启动交互采集 `guided` 或 `touch` 开始，
持续到该命令完成或退出。原启动命令无需新增参数，默认启用自动模式。

## Measured board dimensions / 实测棋盘尺寸

An existing session can record `board.pitch_xy_m` for independent physical X/Y
pitch measurements. These override nominal `config.square_m` in touch geometry,
board pose refitting, and coverage checks; nominal dimensions remain the default
for new sessions. Do not infer these pitches by fitting the robot touch samples.
After changing measured geometry, recompute both the initial and final image PnP
from their saved raw corners, and update all board-coordinate touch points. Keep
raw image corners, robot states, base-coordinate touches, tip offsets and quality
thresholds unchanged, and archive the prior session manifest before replacement.

本次实测 6 格 177 mm、9 格 265 mm，对应 X 间距 29.5 mm、Y 间距约 29.4444 mm。
这假设每个方向内间距均匀，不进行自动尺度拟合。历史会话已保留修改前备份；新建
会话仍默认 29 mm，不能把历史会话的实测参数默认为所有棋盘的参数。

## Browser workbench / 网页工作台

The same fixed-board workflow is available in a standalone local browser UI.
See [TOUCH_WORKBENCH.md](TOUCH_WORKBENCH.md) for startup, ownership, visual guidance,
repeat capture and stopping behavior. Close a CLI capture before loading its
session in the web server. Browser startup does not close the gripper.

无需在终端逐点按 Enter，可使用网页的“记录当前触点”。启动及恢复已有会话详见
[网页工作台说明](TOUCH_WORKBENCH.md)。网页不自动移动机械臂或启用标定结果。


The browser backend now checks the raw camera service on startup and starts a
missing local `/raw/base` service automatically. This does not change the CLI
collector's manual service-start procedure above. See the workbench guide for
ownership, failure handling and `--no-camera-autostart`.

网页后端启动时会检查并自动拉起缺失的本机 D435i 服务；上面的命令行采集器仍按
原流程单独启动相机。启动失败诊断、退出所有权及禁用开关见网页工作台说明。


网页后端现在默认在进程启动时检查并激活未就绪夹爪（可能产生手指动作），见
[启动自动激活说明](TOUCH_WORKBENCH.md)。本页 CLI `guided/touch` 仍不隐式激活；
可先运行 `.venv/bin/python calibration_tools/activate_gripper.py`。故障不自动复位。


标定门限为拟合组 RMS≤3 mm、验证组 RMS≤5 mm，两组最大误差均≤6 mm。
这是本任务采用的触点残差验收设置，不等同于所有点误差小于 3 mm，也不代表
点云精度认证。原始样本、停稳和像素级检查不变。历史报告保留原门限，工作台
将不匹配当前门限的结果标记为过期，重新求解后才生成新结论。
