# 可直接运行环境验证

日期：2026-11-26。目标系统范围：Ubuntu 24.04 x86_64 PREEMPT_RT。

实际验证过程：

- 直接复制已经安装完成、通过验证的专用 Python 3.12 环境，附带解释器和标准库。
- daemon 仅在打包机重新链接为 `$ORIGIN/../../runtime/lib` 相对运行库路径；目标机无需编译。
- 收集 46 个额外原生运行库，并检查 269 个 ELF 文件的依赖是否可解析。
- 包从组装目录移动到新的中文路径；原 Python 环境所在路径改名，使原路径不可用。
- 使用 `env -i` 清空原环境，临时 HOME、仅系统 PATH，在新目录运行 `self_test.sh`。
- 4 项 C++ 测试通过；159 项 Python 测试通过，包含 MuJoCo 场景与 mock 双臂协议。
- 因无 DISPLAY，有一条 GLFW 警告；没有打开 GUI，测试不依赖可视窗口。
- 随后再次移动到同时包含中文和空格的目录，Python/模型加载、启动 dry-run 仍通过。
- ldd 确认 libfranka、Poco、libstdc++ 等来自新目录 runtime/lib；没有解析到旧机 Conda 或原环境。
- 随包 Python 的 `-I` 模式可定位自身标准库；管理员探针所需标准库可正常导入。

没有执行 apt/pip 安装来完成以上迁移测试，没有使用原 RPent 虚拟环境来运行包内测试。
未启动 FCI、未打开真实 GELLO 串口、未发送机器人运动命令。

本包不包含内核、目标机器的网络地址、用户实时权限、显卡专用驱动或系统 glibc。
真实 FCI 时序与图形显示需在目标机验证；不支持 ARM 或任意其他 Linux 版本。
Python 包清单见 runtime/python-packages.json；原生库及源路径记录见 runtime/native-libraries.json。
