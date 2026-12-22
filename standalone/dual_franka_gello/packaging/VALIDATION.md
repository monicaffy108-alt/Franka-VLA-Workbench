# 迁移包验证记录

2026-11-26，在 Ubuntu 24.04 x86_64 上将候选包解压至独立 `/tmp` 目录验证。
使用系统 `/usr/bin/python3`（3.12）新建虚拟环境，从随包源码重新编译 libfranka 0.9.1 和 daemon。
未使用原 RPent 虚拟环境或原 daemon 可执行文件。

- `./install.sh --skip-apt`：完整通过；系统 apt 依赖已预装，因此未执行 apt 安装分支。
- CTest：4/4 通过。包未附带 RoboLab 仓库，因此可选的 RoboLab 差分测试未构建。
- Python 基础测试：155 项通过；未安装仿真 extras 时明确跳过仿真测试文件。
- 安装 requirements-simulation.txt 后：159 项 Python 测试全部通过，包括双 Panda MuJoCo 场景与协议测试。
- 仿真测试使用临时 HOME，明确确认模型来自包内 third_party 路径，未借用用户目录的 GELLO 模型。
- ldd：daemon 链接包内 `.local/lib/libfranka.so.0.9`，其余为 Ubuntu 系统库；未链接原电脑的 Conda 或系统 libfranka。
- CMake：使用 `/usr/bin/cmake`、系统 Poco/Eigen/nlohmann-json；清理构建环境中的 Conda 前缀。
- `./start.sh --dry-run`：两臂配置、daemon 和协调器路径均定位到解包目录，不启动进程。
- CPU 配置工具：非法 CPU 输入不修改文件；有效输入仅改变左右 CPU/优先级字段。
- 新增 Python 打包脚本通过 Ruff；shell 脚本通过 `bash -n`。

修复了一个原有 USB 启动顺序测试的网卡 mock 遗漏；它现在不再依赖当前主机是否已设置 FIFO99，
也不尝试 sudo 网卡准备。运行时控制代码、标定、增益、碰撞阈值均未因打包而改变。

未验证：目标新机的实际网络延迟、真实 FCI 控制、真实 GELLO 读取、GUI 渲染及机器人运动。
setup_permissions.sh 仅做静态/帮助检查，未在当前机器重新写系统权限；目标机器须按说明执行并重新登录。
依赖通过 apt/pip 获取，需要联网；主依赖锁定版本，传递依赖由 pip 解析，本包不是离线依赖镜像。
最终归档包含文件级 SHA256SUMS 和外部归档 SHA256。
