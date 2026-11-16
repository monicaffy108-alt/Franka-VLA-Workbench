# Eye-to-hand browser workbench / 网页触碰标定工作台

This localhost-only workbench uses a fixed board and known closed-gripper point A
to calibrate the external camera. It reuses the existing touch solver and gripper
SDK helper. Opening a page, importing a session or detecting a board sends no
arm-motion or gripper-close command. Only the explicitly confirmed **Close gripper
and start capture** operation commands closure. Backend process startup now checks
and, if necessary, activates the gripper. Activation may move the fingers even
without a close target; keep the area clear before launching the backend.
No controller settings are installed.

本地网页工作台支持完整采集、复测和求解。后端进程启动时默认自动检查并激活夹爪，
激活可能使手指运动；启动前清空开合区域。打开／刷新网页不重复激活。要闭合保持，必须取得操作权并
明确确认“开合区域无人、无物体”，点击“闭合夹爪并开始采集”后才执行真实闭合。
机械臂始终手动定位，程序只读机器人状态，不自动修改控制 TCP 或相机外参配置。

## Start / 启动

At startup, the workbench checks the configured raw-camera endpoint for a fresh,
decodable image with the expected serial and (for a loaded session) matching
intrinsics/resolution. A healthy existing service is reused. If the local
`http://127.0.0.1:<port>/raw/base` endpoint (or `localhost`) refuses the connection
and its port is free, the workbench starts `raw_camera_service.py` with the same
Python environment, **only the selected external camera**, 15 FPS, and the saved
session resolution (640×480 for a new session). It waits up to 15 seconds for a
valid image; SDK/device errors are retained in the printed startup log path.

启动时会自动检查并恢复缺失的本机 D435i 图像服务，不需要另开相机终端。恢复已有
会话时使用会话中的相机序列号、URL 和分辨率，不用命令行默认值覆盖它们。
相机服务正常就复用；只有本机 `/raw/base` 连接被拒绝且端口空闲时才启动新进程。
不启动 D405，不发送硬件重置，也不影响机械臂或夹爪。

An existing listener returning an error, stale images, wrong serial or mismatched
intrinsics is **not** killed/replaced. Startup failure leaves the UI available
with an explicit message and the normal preview retries. The workbench does not
repeatedly restart devices at runtime. Remote/custom endpoints are check-only.
Use `--no-camera-autostart` to disable automatic launch while retaining checks.
Demo mode never probes or starts real cameras.

已有端口被占用、画面过期、序列号或内参不匹配时，只报告错误，不抢占或重启其他
服务。自动启动失败时工作台仍可打开，日志路径在终端及页面操作消息中；需要检查
相机是否被其他程序占用、设备是否连接正常。运行期间不做循环重启。可用
`--no-camera-autostart` 禁用拉起；模拟模式完全不接触真实相机。

On workbench shutdown, only its own camera child is stopped (SIGINT and bounded
cleanup). Borrowed services remain running. The raw service binds its HTTP port
before opening cameras, so duplicate launches fail before accessing a device.
If other applications share the service started by this workbench, they will lose
that stream when the workbench exits; use a separately managed service in that case.

退出时只停止本工作台自动启动的相机子进程；复用的外部服务保持运行。若其他应用
共享本工作台拉起的图像服务，它们也会在工作台退出时失去图像；此时应独立管理
相机服务供多方复用。

The Robotiq helper must already be built, and the device must be fault-free and
not owned by another control process. Startup preserves ready devices and
initializes inactive devices once; nonzero hardware faults are not automatically reset. Stop any old CLI `guided` process first.
The web server holds the session file lock while loaded, so the CLI cannot mutate
that session concurrently.

在终端执行（恢复本次已有会话）：

```bash
cd /home/chiangkaishek/RPent
.venv/bin/python calibration_tools/touch_workbench.py \
  --session /home/chiangkaishek/RPent/calibration_tools/sessions/d435i_touch_robot60_20261102_201543_778955
```

The terminal prints a URL like `http://127.0.0.1:8768/#token=...`.
Open the **complete printed URL** in a browser on this computer. The random token
is regenerated on every server start, stored per browser tab, and removed from
its address bar. Do not share it. Only localhost is listened on; remote binding is
not supported. Access errors require reopening the new launch URL, not disabling
authentication.

打开终端打印的完整链接。点击“取得操作权”后才可操作；其他页面只读。不要共享令牌。
省略 `--session` 可从网页新建会话，或选择会话目录下已有会话。`--sessions-dir`
可选择另一个输出根目录，`--session` 必须是其直接子目录。

## Workflow / 操作流程

1. **Prepare:** verify IP, camera identity, point A and EE configuration. The
   robot preflight is an explicit read-only action; its UI label is not live
   robot-state telemetry.
2. **Board geometry:** enter measured X/Y spans (default 177 mm over six intervals,
   265 mm over nine). Detect the complete 70-corner board. The initial frame and
   corners remain stored for solving and later camera/board consistency checks,
   while the main image stays live. Once a session is locked, target markers
   always use its stored reference pixels, including during occlusion. The badge
   explicitly identifies these as reference positions, not live detections.
3. **Capture:** clear the gripper area, explicitly start closure, manually touch
   the indicated point, confirm contact and click record. Backend bracketed arm
   reads and before/after gripper feedback decide acceptance, not the checkbox.
   Twelve fitting corners and six held-out corners are collected separately.
4. **Repeat:** select active records, prepare a repeat queue, then explicitly
   restart closure. Old measurements remain active until replacements are saved.
   A failed/canceled replacement keeps the original. Original samples are retained.
5. **Verify and solve:** stop holding, move the arm out of view without moving the
   board or camera, confirm and run recheck/solve. Geometry changes or sample edits
   invalidate older results. Export reports/matrices only; no automatic activation.

视觉提示：红圈＋十字是当前目标；圆点为拟合点，菱形为验证点；绿色勾号为已采点。
会话建立后，70 个内角点位置固定使用本会话初始参考像素；计划点显示编号。
机械臂遮挡或检测失败时仍保留目标，不用最新检测坐标重新定位，不自动漂移。
角点放大窗口使用初始参考图，因此不会被夹爪遮挡。未建立会话时只显示实时检测。
切换／归档会话会更换或清除锁定点，不跨会话沿用旧标记。尺寸不一致时暂停叠加，
实时图不可用、过期或检测偏差过大时明确警告，标记不等于当前可见位置或碰撞检测。
相机与棋盘必须保持固定；若移动，应停止并重新建立会话，不能沿旧标记触碰。
正式复查和求解仍使用原门限：角点漂移 RMS≤1 px、最大≤2 px；拟合和验证各自
拟合 RMS≤3 mm、验证 RMS≤5 mm，两组最大误差均≤6 mm。高误差不会触发自动删点或放宽门限。

实测跨度修改会备份旧 manifest，并从保存的像素角点重算棋盘位姿；不更改原始
机器人读数、触点偏移或相机内参。重复对同一验证集调试不等于新的独立验收，
平面内通过也不保证其他高度／深度的准确度。

## Ownership and stopping / 控制权与停止

Only one tab holds an expiring control lease. Hardware work is serialized, with
request IDs preventing retried HTTP operations from duplicating a capture. The
backend checks target identity and generation; viewing another point cannot
silently change what is recorded. Slow vision/arm reads do not block the gripper
worker or STOP. A stopped/canceled capture cannot later commit stale measurements.

A dedicated browser heartbeat is sent every 800 ms. After four seconds without
it, the server invalidates control and requests gripper STOP. Status polling does
not extend the lease. Closing/reloading or hiding the page requests release; on
reconnection, explicit control and closure confirmation are required. Browser
shutdown/network failure is bounded by the lease timeout rather than a guaranteed
unload callback.

停止按钮不是硬件急停。STOP 仅请求停止夹爪运动，不张开、不自动重新闭合；退出后
不持续保持力。网页切换到后台会释放操作权并停止保持。STOP／清理异常保守显示
“停止状态未确认”，不显示为安全停止，也不允许页面自动重启；需现场检查并重启
服务。Panda 急停不保证独立供电夹爪停止，应遵守现场安全规程。

## Demo / 无硬件演示

```bash
cd /home/chiangkaishek/RPent
.venv/bin/python calibration_tools/touch_workbench.py --demo --port 18768
```

Demo uses synthetic images, poses and gripper feedback only. A prominent banner
and report flag identify simulation; demo sessions are isolated from real ones.
No camera URL, robot reader or SDK helper is invoked. Use this mode to exercise
the page and its controls without touching hardware.

## Implementation and verification / 实现与验证

- `touch_workbench.py`: local HTTP service, ownership, session locking, background
  preview/analysis, asynchronous operations and synthetic hardware adapter.
- `touch_workbench.html`, `.css`, `.js`: framework-free Chinese UI, live
  session-locked reference target overlay, reference zoom, record inspection and result export.
- `fixed_board_touch.snapshot_from_camera`: shared raw-frame detection extracted
  without changing the CLI workflow.
- `gripper_hold.request_stop`: cooperative nonblocking STOP request, reusing the
  existing bounded cleanup and SDK helper watchdog.

Focused verification:

```bash
.venv/bin/python -m pytest tests/unit_tests/calibration_tools -q
.venv/bin/python -m ruff check --preview calibration_tools/touch_workbench.py \
  calibration_tools/fixed_board_touch.py calibration_tools/gripper_hold.py \
  tests/unit_tests/calibration_tools/test_touch_workbench.py
node --check calibration_tools/touch_workbench.js
```

No real-hardware closure/contacts were executed during frontend implementation.

Optional real-browser E2E (requires an available Playwright Node package and
Chromium; the test starts only `--demo` hardware and cleans up its own server):

```bash
NODE_PATH=/home/chiangkaishek/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules \
RPENT_BROWSER=/usr/bin/google-chrome \
node tests/unit_tests/calibration_tools/workbench_browser_check.cjs
```

The browser test covers nine-point acquisition, successful solving, atomic repeat,
heartbeat loss while status polling remains active, refresh without automatic
reclosure, desktop/mobile screenshots and absence of JavaScript exceptions.

## Session management fixes / 会话管理（2026-11-03）

Confirmation now uses an in-page dialog, not blocking `window.confirm`, so the
control heartbeat continues while the operator reads it. Canceled dialogs do
nothing. Data-changing operations validate session identity and generation to
reject stale submissions. Session-list refresh preserves the current selection;
failed API requests remain visible rather than being overwritten by status polls.

- **清空本轮采样（保留历史）** excludes all active records, writes a manifest backup,
  invalidates the result and reopens the nine-point plan. It retains the reference
  image: if the board or camera moved, create a new session instead.
- **移除当前旧会话（可恢复）** archives and unloads the current session. It disappears
  from the normal selector; files are not permanently deleted. Use **恢复已移除会话**
  to restore it to the selector, then load it normally.
- Excluded/reset records are hidden by default; **显示已排除／已清空的历史记录** shows
  them again. Existing CLI data and historical reports remain on disk.
- Data management remains possible after a latched gripper fault only when its
  worker has exited. This does not clear the fault or permit new gripper motion.

新建失败不会修改当前会话。新建仍要求完整棋盘检测成功；若按钮不可用，请查看
“会话与棋盘尺寸”里的原因提示，先取得操作权或停止保持。以上管理操作不发送
夹爪／机械臂运动命令。程序更新后需重启服务并打开新输出的令牌链接。

Readiness errors include gACT, gSTA, gFLT and gPO. gACT alone is not sufficient:
gSTA must be 3 and gFLT zero before a close command. Startup rejection before any
move is displayed separately from a fault after a confirmed STOP and an unconfirmed
STOP/cleanup. Faults remain latched in all cases; this display improvement does not
activate/reset the device or authorize an automatic retry.


## Automatic activation on backend startup / 后端启动自动激活

默认启动流程：只读检查 → 0x09 通信标志仅通过轮询等待清除 → 已就绪则不写入 →
未激活且无故障则发送一次激活握手 → 等待 gSTA=3、gFLT=0 → 释放串口。
激活过程中可能出现手指开合；不会发送目标位置 227，不启动机械臂控制器。
已经在初始化的夹爪只等待、不重新复位。过温、过流、欠压等故障直接拒绝，不自动恢复。

独立执行一次检查／激活（有潜在真实手指动作，先清空开合区域）：

```bash
/home/chiangkaishek/RPent/.venv/bin/python \
  /home/chiangkaishek/RPent/calibration_tools/activate_gripper.py
```

仅检查网页、禁止启动激活时：

```bash
.venv/bin/python calibration_tools/touch_workbench.py --no-gripper-autostart
```

`--demo` 永不访问真实夹爪。启动失败会记录在网页夹爪状态区，并锁定运动操作；
独立激活成功后需重启后端解除此前保守锁定。初始化期间继续提供 50 ms 轮询，
辅助进程维持 250 ms 看门狗；断开、超时、SIGINT/SIGTERM 会取消未完成初始化，
不自动重试。取消反馈未确认时明确报错，不能当作已安全停止。

独立激活脚本和启动流程共用 `initialize_gripper`；原 CLI `guided/touch` 不自动
激活，仍需先运行此脚本。自动激活不代表物理闭合位置已经校准，触碰时还需闭合
到位反馈及原有 TCP 检查。


标定门限为拟合组和验证组各自 拟合 RMS≤3 mm、验证 RMS≤5 mm，两组最大误差均≤6 mm。
这是本任务采用的触点残差验收设置，不等同于所有点误差小于 3 mm，也不代表
点云精度认证。原始样本、停稳和像素级检查不变。历史报告保留原门限，工作台
将不匹配当前门限的结果标记为过期，重新求解后才生成新结论。
