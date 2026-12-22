# MuJoCo 双臂碰撞监测

`start.sh` 默认先启动碰撞计算进程和独立 MuJoCo 显示进程，再启动原有两臂 daemon 与协调器。
监测只接收协调器已有的实测关节位置和 Franka Hand 开度，不连接 FCI、不打开 GELLO 串口。
模型用正向运动学同步实测姿态，不运行独立动力学去追赶主臂。

## 使用

```bash
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --stop-after-s 60

# 仅覆盖本次的几何余量，单位 mm
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --collision-margin-mm 45 --stop-after-s 60

# 没有图形桌面时保留检测，只关闭显示
/home/chiangkaishek/RPent/standalone/dual_franka_gello/start.sh --collision-headless --stop-after-s 60
```

在可迁移包中，从解压目录执行 `./start.sh`，使用同样的参数。
直接运行 `run_dual_teleop.py` 不会创建监测进程；使用 `start.sh` 才是完整入口。
`start_mujoco.sh` 原有的纯仿真遥操不受影响。

配置位于 `config/collision.json`，可用 `--collision-config /path/to/file.json` 替换：

- `security_margin_m`：默认 `0.045` 米；命令行 `--collision-margin-mm` 优先。
- `feedback_timeout_s`：默认 `0.5` 秒，允许缩短。使用每臂状态请求开始时间减去 daemon 返回的年龄，建立保守采样时间戳，再取双臂关节/夹爪中最旧的一个。往返通信、双臂汇合和后续等待都会计入年龄，结果发送不会刷新旧状态。
- `base_separation_m`：默认 `0.8` 米；竖直底座、朝向顺时针 90°、150 × 96 cm 桌面沿用现有 MuJoCo 场景。启用前必须与实际安装核对。
- `fifo_priority`：固定为 `50`，同时用于计算与显示进程。
- `viewer`：默认 `true`。显示进程与检测进程分离，关闭窗口后检测继续。
- `excluded_body_pairs`：默认空，仅用于显式允许接触的模型 body 对；写错名称会在 daemon 启动前报错。

检查范围为左右机械臂之间（包含 Franka Hand），以及活动连杆与场景中的桌面、安装盘、地面。
同一侧机器人内部不检查。静态固定几何之间不检查。没有 link5/link7 特殊余量，全部被检查的几何对使用统一可配置余量。
当前场景没有深度相机、支架和抓持物体的外形，也不接收深度点云；这些未建模物体不在检测范围内。

## 暂停与恢复

碰撞距离小于等于余量、监测反馈过期或通道失效时，协调器调用原有双臂 `pause()` / HOLD，进入 `HOLDING`。
不增加 daemon 命令、停止联锁或新控制模式，不改力矩控制、Hand 控制和原有碰撞阈值。
已有 daemon 故障及通信故障仍按原流程处理，不能由碰撞监测掩盖。

- 检测覆盖跟踪、对齐等待、回位和回位后张爪；中断回位时取消回位路径及退出请求。
- 暂停后不自动回位、张爪或退出，Hand 执行原有 HOLD 行为。
- 后续安全反馈不会自动恢复。最新状态安全后，Enter 仍要求双 GELLO 每个关节误差小于 30°；e 可重新请求回位。
- q 请求的回位也受监测限制；风险未清除时保持暂停，键盘继续接收输入。需要直接退出时，Ctrl+C 沿用原有清理流程。
- 监测进程崩溃或通道永久失效后需正常结束并重新启动；若只是计算超时，恢复新鲜反馈后可手动接管。

这里的暂停仍是原有 HOLD：冻结已有参考，而不是新设计的减速控制器。参考领先、检测延迟和惯性仍可能带来继续运动。
45 mm 是几何提前告警余量，不是经过实测验证的刹车距离；这不是认证的安全停止或硬件急停替代品。
本版只检查实测姿态，未实现未来轨迹/停止距离预测。

## 时序与调度

参考 Franka `franka_ros2` 提交 `8c946641bdedaf20c35604d8bc5a809117e4ed6c`：

- `franka_selfcollision/src/self_collision_node.cpp`：关节状态到达即检查。
- `franka_selfcollision/config/self_collision_node.yaml`：默认安全余量 0.045 m。
- `franka_example_controllers/src/fr3_duo/fr3_duo_joint_impedance_example_controller.cpp`：0.5 s 监测超时。

这些来源不规定固定 100 Hz 检测率。本实现使用协调器送来的最新实测快照，默认控制周期约 100 Hz，
繁忙时合并待检查快照；每次最多排空 32 条，但如果队列仍有更新快照，则继续排空后再检查，不把队列中段误当最新状态。显示单独限到约 30 Hz。FIFO50 和用 HOLD 暂停是本项目选择，不是官方停止实现。

启动时根据已有 daemon 配置中的控制 CPU 和 FCI 网卡有效 IRQ CPU 选择监测 CPU，同时排除其 SMT 同胞。
计算和显示使用不同物理核心，各自保持 FIFO50；显示核心也避开计算核心的 SMT 同胞。
若没有第二个可用物理核心，可加 `--collision-headless` 保留检测而不启动窗口。
不会修改两臂或网卡的 FIFO99、CPU 绑定、IRQ affinity 或 RPS。若所需核心不可用、无 FIFO50 权限、模型加载失败，
启动在打开两臂 daemon 前失败。监测与显示只设置自己的调度属性；使用 `start.sh` 时原有系统准备脚本仍按原流程执行。

`collision.log` 与左右 daemon 日志在同一个启动日志目录中，记录：

- 实际监测/显示 PID、CPU、FIFO 优先级和有效配置；
- 快照序号、状态时间戳、检测开始/结束时间；
- 是否违反余量、相关 body/geom、距离及余量；
- 违规几何对总数；单条结果最多列出 32 对以限制通信消息大小。

终端提示 `COLLISION PAUSED`，s 状态输出包含 `collision_report` 与暂停原因。
计算进程/窗口随本次启动清理，不停止其他会话的进程。启动等待期间 Ctrl+C 会取消准备并清理本次进程；配置/日志创建失败也会关闭已创建的文件和 socket。

结果通道拥塞时，保留一个尚未送达的碰撞结果和最新检测结果。碰撞结果先发送，
后续安全结果不能覆盖它；即使没有新关节快照，也会重试发送。重试保留原序号与采样时间，不会续期旧反馈。
无法解析的反馈、错误的消息类型或非法序号/时间戳会使协调器保持暂停，
不会作为安全结果接管，也不会因解析异常直接退出协调器。

## 终端输出与控制心跳

真机及纯仿真遥操入口在打开设备前安装异步终端输出。状态打印、按键提示和碰撞日志
写入有界队列，由普通优先级线程输出；终端堵塞不阻塞协调器的 HOLD 心跳。
独立碰撞监测和显示进程也采用同样的有界输出，日志线程显式使用 SCHED_OTHER，
不会继承计算/显示的 FIFO50。日志盘/输出管道堵塞不阻塞检测结果发布；
监测内部异常的 traceback 也通过队列输出，避免退出时重新卡在 stderr 上。
队列最多保存 256 个输出块，每块最多 16384 个字符。队列满时丢弃后续输出块，
终端恢复后提示丢弃数量；持续故障仍可通过 s 查询当前状态。
关闭输出管道不会使控制线程抛出写入异常，退出时最多等待输出线程 0.2 秒。
上述处理适用于 `run_dual_teleop.py` / `run_dual_mujoco.py` 的 `main()` 入口，以及 `run_collision_monitor.py` 的监测/显示循环；
直接在其他程序中创建协调器时，调用方应同样使用 `queued_console()` 或自己的非阻塞日志设施。
