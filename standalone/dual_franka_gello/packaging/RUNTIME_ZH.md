# 双 Franka + GELLO 可直接运行环境

适用目标：**Ubuntu 24.04 x86_64 / amd64，PREEMPT_RT 内核**。
这不是 ARM/aarch64 包。无需联网、apt/pip 安装或编译，不依赖 Conda 或旧机用户名/目录。
内含 Python 3.12、已安装 Python 依赖、已编译 daemon、libfranka 0.9.1、Dynamixel SDK 3.7.51、
MuJoCo/dm-control 与 Panda 模型、原有双臂/GELLO 配置及离线测试。
包内运行环境是从已验证的独立遥操环境直接复制并做路径迁移，不包含整个 RPent 的无关模型依赖。

## 解压后运行

复制压缩包和 .sha256 文件，在同一目录执行（不要 sudo 解压）：

```bash
sha256sum -c dual-franka-gello-runtime-ubuntu24.04-x86_64-20261126.tar.gz.sha256
tar -xzf dual-franka-gello-runtime-ubuntu24.04-x86_64-20261126.tar.gz
cd dual-franka-gello
sha256sum -c SHA256SUMS
./self_test.sh
./start.sh --dry-run --stop-after-s 60
```

`self_test.sh` 使用假机械臂与本地临时 socket，不连接真机、不开 FCI、不发送运动。
不要激活或复制其他虚拟环境；启动脚本自动使用本包 `.venv/bin/python` 入口。
源码包中的安装步骤不适用于本包，顶层不提供 install.sh。

新机系统条件就绪、两臂 Desk 已启用 FCI 且回位路径清空后：

```bash
./start.sh --stop-after-s 60
```

仿真：

```bash
./start_mujoco.sh --stop-after-s 60
```

按键保持原样：e 回位张爪，Enter 等待每个关节误差 <30° 后跟踪，p 暂停，q 回位张爪退出。
到时暂停，暂停后 Enter 重新采用同样的完整计时。回位速度上限 0.5 rad/s。

## 新机只需核对系统设置

应用环境已打包，但网卡 IP、用户权限、实时内核和显卡驱动是新电脑自己的系统状态，不能随目录复制。

```bash
./check_host.py
lscpu -e=CPU,CORE,SOCKET,ONLINE
ip route get 172.16.0.10
ip route get 172.16.0.30
ls -l /dev/serial/by-id/
```

默认左/右 CPU 为 4/6。若新机不适用，选两个不同物理核心、避开网卡接收核心，然后执行：

```bash
# 编号仅作示例，按新机拓扑选择
./configure_cpus.py --left 4 --right 6
```

同一对 GELLO：左 FTBQX1AD，右 FTB75K0E，标定已保留。换硬件需重新核对标定。
两臂：左 172.16.0.10、右 172.16.0.30。新机专用网口应具备到两臂的正确路由；
不要让仍连接的旧电脑与新电脑重复占用 172.16.0.1。

如果检查提示 rtprio、memlock 或串口权限不足，仅执行一次权限配置，再完全退出桌面并重新登录：

```bash
./setup_permissions.sh
```

这不是安装环境：脚本只给当前用户加入 dfg-realtime/dialout 组并配置 rtprio 99、memlock unlimited。
用户已有正确权限可跳过。网卡接收线程 FIFO99 和 USB 1 ms 检查仍在每次启动时执行，必要时请求 sudo。
不自动修改网络地址、IRQ affinity、RPS、Desk 负载配置或恢复机器人故障。

Ubuntu 基础命令（bash、sudo、ip、Python3、groupadd/usermod）由系统提供，管理员辅助脚本只用系统 Python 标准库。
本包使用 Ubuntu 24.04 的 glibc 基线，不捆绑替换系统动态加载器/glibc。
图形库前端已包含，但 MuJoCo GUI 仍需要新机自己的图形会话与适配显卡的驱动；不复制旧机 NVIDIA/Mesa 驱动。

## 验证与运行库

本次迁移不改变控制参数、碰撞阈值或标定。历史故障不会因换机打包而自动解决，首次真机测试仍需核对实时链路。
`RUNTIME_VALIDATION.md` 记录本包离线验证；`MANIFEST.json` 记录源码与环境来源。
`runtime/native-libraries.json` 记录复制的原生库及由系统提供的 glibc 库，`runtime/licenses/` 保存系统库版权信息。
Python 包的许可证位于各 dist-info 目录，libfranka 与 Panda 模型的许可证保留在源码目录中。
程序可在不同解压目录直接启动；不要单独移动 runtime、.venv、build 或 standalone 子目录。
