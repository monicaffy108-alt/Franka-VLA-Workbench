# 双 Franka + GELLO 迁移包

本包用于将当前双 Panda/Franka Hand + 双 GELLO 程序迁移到 Ubuntu 24.04 PREEMPT_RT。
保留当前控制器、双 GELLO 标定、回位、暂停/重复计时和夹爪参数。无需 ROS、RPent 服务或原 bridge。
`robots/franka/` 下只有网卡系统调度助手，不启动 bridge。

包含源代码、libfranka 0.9.1（含 common 子模块）、Dynamixel SDK 3.7.51 Python 源码、Panda MuJoCo 模型、离线测试和许可证。
不包含旧电脑的虚拟环境、二进制、历史日志或模型权重。安装时需要 apt/pip 网络访问；不是完全离线安装包。
安装会在包目录生成 `.venv`、`.local` 和 `build`，不覆盖系统 libfranka。
源码、配置与依赖的 SHA256 见 `SHA256SUMS`；来源与打包修改见 `MANIFEST.json`；验证范围见 `VALIDATION.md`。

## 1. 解压及安装

将 `.tar.gz` 与同名 `.sha256` 一起复制到新机，例如 `~/robot`。
在压缩包所在目录验证外部校验文件，再解压（文件名以实际收到的为准）：

```bash
sha256sum -c dual-franka-gello-ubuntu24.04-20261126.tar.gz.sha256
tar -xzf dual-franka-gello-ubuntu24.04-20261126.tar.gz
cd dual-franka-gello
sha256sum -c SHA256SUMS
./install.sh
```

默认安装已经包含 MuJoCo 图形/监测依赖，`./install.sh --simulation` 保留为等价入口。
已手动装好 apt 依赖时，可用 `./install.sh --skip-apt`；pip 仍需网络。
安装脚本使用 Ubuntu 自带 `/usr/bin/python3`（24.04 为 Python 3.12），不使用 conda。
脚本编译 libfranka 和 daemon、运行离线 mock 测试，最后打印 dry-run 命令；不会连接真机。
请在最终目录安装；迁移已经生成的 `.venv`/CMake build 目录可能留下绝对路径。
安装失败请保留完整输出，不要直接运行半成品。

## 2. 新机权限与 CPU

以将来运行遥操的普通用户执行：

```bash
./setup_permissions.sh
```

这一步使用 sudo 创建 `dfg-realtime` 组，将当前用户加入该组和 `dialout`，并写入
`/etc/security/limits.d/99-dual-franka-gello.conf`：rtprio 99、memlock unlimited。
随后必须完全退出桌面会话并重新登录；仅新开终端可能不够。不要用 sudo 启动整套遥操。

默认左臂绑定 CPU 4、右臂 CPU 6，两个控制线程 FIFO99。
这两个编号是原电脑的设置，不应假设新机拓扑相同：

```bash
lscpu -e=CPU,CORE,SOCKET,ONLINE
./configure_cpus.py --left 4 --right 6
```

把示例编号换成新机两个可用、不同物理核心的 CPU（不是同一核心的两个 SMT 线程）。
脚本验证逻辑 CPU 可用且互不相同，但物理核心与网卡 IRQ 分布需结合 `lscpu` 和 `/proc/interrupts` 确认。
尽量避免控制线程与网卡接收线程争用同一核心。
脚本仅修改左右臂配置，不改系统 affinity；其余参数保持不变。

## 3. 网络及 GELLO

保持同一对机器人：左 `172.16.0.10`，右 `172.16.0.30`。
原电脑两臂共用一个网卡和子网；新机可在同样接线下为专用有线网卡设置不冲突的地址，
例如 `172.16.0.1/24`，不设置该专网的默认网关。旧电脑若仍占用 `.1`，先断开旧连接或选择其他空闲地址。
网络设置必须依据实际接线完成，本包不会自动修改 Netplan/NetworkManager。
如果使用两个独立网口，不要直接给两口重复配置同一网段并依赖默认选路，需明确各机器人路由。

```bash
ip route get 172.16.0.10
ip route get 172.16.0.30
ls -l /dev/serial/by-id/
./check_host.py
```

检查脚本只读本机内核、权限、路由、CPU 和串口访问条件，不测试 FCI，不发送机器人命令。
默认串口对应当前同一对 GELLO：

- 左：FTBQX1AD
- 右：FTB75K0E

同一设备的 by-id 路径通常保持不变。更换设备或电机后，应重新核对标定，不能沿用别的 GELLO 标定。
串口配置在 `standalone/dual_franka_gello/config/teleop.calibrated.json`；仿真另有 `mujoco.calibrated.json`。

启动脚本会将两个 FTDI 的 USB latency 设置/复查为 1 ms，并准备网卡接收线程 FIFO99。
需要时提示 sudo；共享网卡只准备一次。调度原设置备份在新机 `/var/backups/rpent-fci-priority-*`。
重启后下次启动会重新准备，不依赖原电脑的 TID、网卡名字或启动服务。
网卡助手要求 RPS 关闭、IRQ effective affinity 为单个 CPU；不满足会拒绝启动并给出原因。
不同网卡需要按报错检查 IRQ/RPS，不要关闭此检查来掩盖新机配置问题。

## 4. 仿真及真机启动

源码安装脚本默认包含 MuJoCo 依赖，因为真机入口也使用 MuJoCo 碰撞监测；
`--simulation` 仍可接受，但不再是安装这些依赖的必要条件。
真机启动会先开启 FIFO50 监测和窗口；无图形桌面时加 `--collision-headless`，检测仍保留。
同一机械臂内部不检查，默认 45 mm 余量检查左右臂之间及桌面/安装盘。
触发后沿用 HOLD 暂停，不自动回位；详见 `standalone/dual_franka_gello/docs/COLLISION_MONITOR_ZH.md`。


仿真需要桌面显示会话与两个 GELLO：

```bash
./start_mujoco.sh --stop-after-s 60
```

真机首次运行前，在两台 Desk 中确认当前工具/相机负载配置正确、故障已处理并启用 FCI。
本包使用当前系统已经使用的 libfranka 0.9.1，不推断它适用于其他型号/系统版本。
先检查展开命令，再在操作区和回位路径清空后启动：

```bash
./start.sh --dry-run --stop-after-s 60
./start.sh --stop-after-s 60
```

- `e`：双臂回位，然后张开 Hands。
- Enter：等每个主从关节误差小于 30° 后接管。
- `p`：暂停；再次 Enter 使用相同完整倒计时，包含等待对齐时间。
- 到时：暂停，不退出进程。
- `q`：回位、张爪后退出。

首轮计时从就绪循环开始，包含回位和对齐。回位参考上限为 0.5 rad/s、0.8 rad/s²、3 rad/s³。
夹持力请求为 20 N，闭合目标 0，抓取容差 inner 5 mm、outer 80 mm；抓取成功仍需确认实际物体保持情况。
回位超时判定与当前程序一致；本次打包不修改此前调查中的回位逻辑。
如发生故障，保留终端 traceback 以及脚本打印的 `/tmp/dual-franka-gello-*` 日志。

离线测试和 dry-run 不证明新机 FCI 链路满足实时要求。首次真机测试从短时保持与回位开始，
再做小幅遥操；不要把原电脑的网络测试结果当成新机验收。

## 5. 目录与许可证

`standalone/dual_franka_gello/` 是控制程序；`vendor/libfranka-0.9.1/` 是构建依赖；
`third_party/gello_software/third_party/mujoco_menagerie/franka_emika_panda/` 只包含 Panda 模型。
各自 LICENSE/NOTICE 保留在对应目录。libfranka 仅将依赖 Git 的版本发现替换为明确的 0.9.1，
没有修改控制或通信实现；因此解压后不需要 Git 仓库。
原项目 README 保留为开发参考，其中旧电脑的绝对路径应替换为本机解压目录；部署以本说明为准。
