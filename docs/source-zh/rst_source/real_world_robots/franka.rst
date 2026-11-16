单臂 Franka
=============

.. Product image: https://store.clearpathrobotics.com/products/franka-research-3

.. figure:: https://cdn.shopify.com/s/files/1/1750/5061/products/FR3_image3_x700.png?v=1663341441
   :alt: Franka Research 3 机械臂与夹爪全貌
   :figclass: rpent-robot-figure
   :align: center

   用于真机实验的 Franka 机械臂。

RPent 可以通过 RLinf 的 ``RealWorldEnv`` worker 控制单台 Franka 机械臂。

完成本页的原生控制器与标定配置后，可按 :doc:`franka_quest_collection` 使用
Meta Quest 3 遥操作，并采集 Kinect/D405 双视角 RGB-D 示教数据。


pi0.5-DROID 底层策略
----------------------------------------

pi0.5-DROID 是 RPent 内部的底层策略，不替代上层规划器、工具、记忆、Flash 或评测。
RLinf ``RealWorldEnv`` worker、Franky 控制器、原有安装依赖和 ``example.yaml`` 均保留。
``pi05_control/`` 只新增 DROID 策略所需的执行支持；现有
``robots.franka.env_server`` 根据 ``robot.backend`` 选择执行实现。
不要让 RLinf/Franky 和原生 Bridge 同时控制同一台机械臂。

原生执行链可复制 ``robots/franka/config/pi05_droid.example.yaml``，或使用经过审核的
站点配置，例如 ``robots/franka/config/robot3.yaml``。保持
``robot.backend: pi05_droid``，并将 ``vla.model_path`` 指向真实的 pi0.5-DROID
checkpoint。RPent 统一管理内部 Env 和策略组件，不要求手动拼装另一个应用。
独立服务端点仅作为部署覆盖选项保留；``--vla-model-path`` 可覆盖 YAML 中的模型路径。

完整运行链路为::

   RPent 规划器 / 记忆 / 工具
     -> vla_grasp -> pi0.5-DROID 底层策略 -> Env.chunk_step
     -> NativeBackend -> BridgeClient -> robolab_pi05_franka_bridge
     -> libfranka + Robotiq 2F-85

``move_delta``、``rotate_delta``、``open_gripper`` 和 ``close_gripper`` 仍通过同一个
已配置的 Env 执行后端完成。观测、相机元数据、几何工具、Flash 和运行记录均保留。
DROID 推理只使用两个 RGB 视角（RealSense 腕部相机和 Kinect 固定外部相机）及关节、
夹爪状态，不要求相机外参或手眼标定；几何反投影和基于几何的 Flash 仍需要相应的
深度数据及标定。

启用原生执行前先编译新增 Bridge::

   cmake -S pi05_control -B build/pi05_control \
     -DPI05_WITH_FRANKA=ON
   cmake --build build/pi05_control -j2
   ctest --test-dir build/pi05_control --output-on-failure

RoboLab 力矩控制 Bridge 和 Robotiq SDK 使用仓库内固定版本；Ruckig 和 JSON
依赖也已随代码提供。真机编译需要兼容的 libfranka 开发包。
``robolab_pi05_franka_bridge`` 是 RPent 唯一的 C++ Bridge 构建目标，
不再构建独立的旧 libmodbus 后端。
``-DPI05_WITH_FRANKA=OFF`` 用于离线 mock/core 编译。提供真实 checkpoint 并审核站点
配置后，可由 RPent 自行启动内部 Env 和策略服务::

   rpent --robot franka --planner codex --task-id 0 \
     --robot-config robots/franka/config/robot3.yaml \
     --robot-ip 172.16.0.40 \
     --vla-model-path /path/to/pi05-droid-checkpoint

``robot3.yaml`` 要求启动时传入 ``--robot-ip``，覆盖仅在当前进程生效，不会改写
YAML。独立入口 ``robots/franka/start_native.sh`` 也支持此参数。
``--print-config`` 只解析配置，不连接硬件；正常启动保持禁止运动，显式添加
``--enable-motion`` 后才会在站点参数通过验证时进入硬件保持模式，同时初始化夹爪。
RoboLab 配置为 ``pi05_control/config/bridge.robolab.example.json``，来源哈希记录在
``_source`` 中，本机 Robotiq 标定与硬件验证仍不可省略。CPU 绑定沿用 RoboLab 的
``PI05_CONTROL_CPU`` 控制线程机制，不对整个进程绑核。

笛卡尔原语复用独立仓库
``heinrich-150:/home/heinrich/roboLab/src/cartesian_control`` 中的原始
``CartesianController``。正常 CMake 构建会生成 ``robolab_cartesian_plan``，
需要 Eigen3。规划器在锁存关节目标上计算增量，并与 FCI 起始 Jacobian 核对；
规划完成后固定发送绝对关节终点，不因实测滞后反复重建终点。
关节限制、看门狗和进度保护均保留。TCP 的 XYZ/RPY 范围检查由
``workspace.enforce_tcp_limits`` 控制，默认 ``true``。本机 ``robot3.yaml``
设为 ``false``，与 RoboLab 仅配置关节边界的方式一致；仍校验命令目标及模型路径
位姿，但不再限制 TCP 的盒状活动范围。单臂 Flash 使用同一开关，双臂工作空间
检查不受影响。修改后需重启 Env 才会生效。
关节限位和碰撞阈值不提供工作台或障碍物禁入区。离线模型收敛不代表真机轨迹精度
或各轴同步跟踪已经通过验证。

Bridge 状态提供关节参考及力矩诊断字段： ``q_reference``、 ``tau_command``、
``tau_J_d`` 和 ``tau_ext_hat_filtered``。笛卡尔原语在位姿误差持续没有可测改善时，
按 ``native_control.cartesian_progress_timeout_s`` （默认 1.0 秒）停止。
此进度保护独立于总超时，不提高控制增益或运动上限。

原生 Env 默认禁止运动。导入的 RoboLab 配置沿用原仓库 Robotiq 全开/全闭位置值
``3`` 和 ``227``，串口则使用本机连接的 USB 适配器。这些是复用的参考值，
不是本机重新实测的标定结果。启用控制前仍须核验安装的 Desk 工具、负载和夹爪行为；
原驱动要求 ``gACT=1``、``gSTA=3``、``gFLT=0`` 才允许控制。认领 Bridge 后会先保持机械臂和夹爪，
待工具请求目标且初始保持状态得到确认后才恢复跟踪。必须在现场验证负载、惯量、关节和工作空间限制、
Robotiq 端点、看门狗及急停行为之前，保持 Bridge ``hardware_verified: false``。
规划器不能修改硬件配置或启用运动。未配置 checkpoint
时，RPent 保留原语及观测工具，``vla_grasp`` 会明确报告策略不可用。未新增自动恢复或
回零行为。已有操作员 Dashboard 仍可连接独立管理的原生 Env；其显式运动开关不属于
规划器工具。


安装
----

请先按照 `libfranka 官方快速安装指南 <https://docs.ros.org/en/humble/p/libfranka/__README.html#quick-install>`_ 安装 libfranka 0.19.0。

克隆 RPent 并安装 Python 依赖。若已有仓库，进入仓库后执行 ``uv sync``：

.. code-block:: bash

   git clone https://github.com/RLinf/RPent.git
   cd RPent
   uv sync --extra franka

该命令将 RLinf ``release/v0.4``、``rpent-openpi`` 以及 Franka 的相机、夹爪和遥操作依赖安装到 ``.venv``。其中的 ``franky-control`` wheel 已包含 libfranka 0.19.0。

标定（Calibration）
----------------------

手眼标定使用 ROS 的 `easy_handeye <https://github.com/IFL-CAMP/easy_handeye>`_ 完成。它为每台相机生成一个 YAML （外部相机为 eye-on-base，腕部相机为 eye-on-hand），默认保存在 ``~/.ros/easy_handeye/`` 下。

RPent 会直接加载这些 YAML 文件：在机器人配置的 ``perception.calibration`` 下，将每台相机映射到对应的 easy_handeye YAML 即可（仓库中的 ``robots/franka/config/example.yaml`` 已经包含该映射）：

.. code-block:: yaml

   perception:
     calibration:
       external: ~/.ros/easy_handeye/fr3_external_apriltag_eye_on_base.yaml
       wrist: ~/.ros/easy_handeye/fr3_wrist_apriltag_ee_eye_on_hand.yaml

路径可以是绝对路径、以 ``~`` 开头的路径或相对路径；相对路径会相对启动 RPent 时的工作目录解析。

开发配置
--------

仓库中给出的值是开发默认值，在启用机械臂运动前必须逐项核对：

* ``robots/franka/config/example.yaml``，包含机器人身份（机器人 IP、相机序列号、夹爪）、工作空间几何（目标/复位位姿、安全边界）和 easy_handeye YAML 映射（见上方标定说明）。示例设置 ``backend: franky`` 和 ``realtime_config: ignore``。如果需要强制 RPent 在 PREEMPT_RT 内核上运行，可将 ``realtime_config`` 改为 ``enforce``，此时若 RPent 无法获得实时保证，将拒绝启动。

RPent 会把这份机器人配置转换成内部的 RLinf cluster 和环境对象。如需改用其他文件，请传入 ``--robot-config /path/to/robot_config.yaml``。

启动 Ray
--------

Ray 在启动时会捕获环境变量，因此必须先设置 node rank 再启动：

.. code-block:: bash

   export RLINF_NODE_RANK=0
   ray stop --force
   ray start --head

运行冒烟测试
------------

先按 :doc:`../guides/configure_planner` 配置规划器与模型服务。

冒烟测试用于验证基本的解析式运动和夹爪动作是否正常工作。运行时指定任务 ``0``：

.. code-block:: bash

   # replace --robot-config with your own config
   uv run --extra franka rpent --robot franka --task-id 0 \
     --planner claude_code --model claude-opus-4-8 \
     --robot-config robots/franka/config/example.yaml

RPent 会使用当前解释器启动 ``robots/franka/env_server.py``：加载机器人配置、生成内部的 RLinf 适配器配置、连接 Ray、等待 ``healthz``，并将初始状态记录为第 ``0`` 步。

VLA 抓取演示
-------------

RPent 提供了一个使用 VLA 抓取物品的演示。任务 ``1`` 提供 ``vla_grasp`` 工具。当前单臂 Franka 需要兼容的外部 VLA 服务，其观测布局、动作布局、checkpoint 和归一化统计必须与 Franka 训练配置一致：

.. code-block:: bash

   uv run --extra franka rpent --robot franka --task-id 1 \
     --vla-endpoint http://VLA_HOST:PORT \
     --planner claude_code --model claude-opus-4-8 \
     --robot-config robots/franka/config/example.yaml

可用 ``--vla-endpoint`` 连接已有推理服务，或配置 ``vla.model_path`` / ``--vla-model-path``，由 RPent 管理底层策略。两者均未配置时，解析式运动和夹爪工具仍然可用，但 ``vla_grasp`` 会抛出运行时错误。

工具与状态产物
--------------

Franka 扩展提供 ``view_env_state``、``view_camera_meta``、``move_delta``、 ``rotate_delta``、``open_gripper``、``close_gripper`` 和 ``vla_grasp``。所有会改变环境状态的工具都会把机器人状态、腕部与外部 RGB 图像、可选的对齐深度数组和相机元数据保存到 RPent 统一的 ``EnvState`` 中。

安全要求
--------

操作员必须守在急停按钮旁。在尝试抓取之前，先用极小幅度动作验证任务 ``0``。一旦相机与状态结果不一致、目标运动没有到位，或任何标定存在疑问，应立即停止。

.. _franka-flash:

Franka Flash 任务卡
------------------------

单臂和双臂 Franka 可通过 ``--planner flash`` 回放经过人工审阅的 v1 JSON
任务卡。任务卡固定动作顺序和运动意图；每次平移前，Molmo 在最新相机图像中
选点，再通过已有的深度反投影和标定转换为机器人坐标。回放不调用规划模型。

平移偏移取自示范中 **实际到达的 TCP 终点** 与示范锚点位置之差。回放时，
用当前定位的锚点加上该偏移得到新目标，再减去当前 TCP 位置得到移动量。
动作顺序保持不变，连续运动的插值仍由现有控制器负责。

先按本页配置机器人及 ``perception.calibration``，启动 Molmo 服务，并记录一次
成功操作。检查 ``states.json``，按原始步骤编号填写 ``annotations.json``::

   {
     "1": {"intent": "approach the cup rim", "phrase": "visible cup rim", "camera": "third_person"},
     "2": {"intent": "align the gripper", "rotation_mode": "relative"}
   }

每次平移都需要语义锚点；每次旋转都需要意图及 ``relative`` 或 ``fixed`` 模式。
单臂可使用 ``third_person``、``wrist``；双臂可使用 ``base``、``d455``、
``left_wrist``、``right_wrist``。所选视角必须具有深度和有效标定。
单步平移限制为 0.20 m，单步旋转限制为 0.35 rad。

从审阅后的记录生成任务卡；此操作不连接机器人，但需要可访问的 Molmo 服务::

   python -m robots.franka.flash.generate \
     --robot franka --task franka_t0 \
     --robot-config /path/to/robot.yaml \
     --run-dir /path/to/successful-run --annotations annotations.json \
     --molmo-endpoint http://localhost:9000 --destination plan.json

按提示确认原始操作成功。生成器拒绝不支持的命令，且不会覆盖已有目标文件。
新记录保存 ``recording_fingerprint.json``，包含机器人配置及标定文件的哈希。
生成器在定位锚点前拒绝缺少指纹或录制后配置、标定发生变化的记录；此时需重新录制，
没有来源指纹的旧记录不能使用。回放仍检查任务卡与当前文件是否一致。
已知观察、确认记录及初始确认的场景重置不进入任务卡；任务动作之后的重置会被拒绝，
避免拼接不同尝试。
双臂改用 ``--robot dual_franka --task dual_franka_t0``。

在独立操作员终端中回放::

   rpent --robot franka --planner flash --task-id 0 \
     --robot-config /path/to/robot.yaml --flash-plan plan.json \
     --molmo-endpoint http://localhost:9000

双臂使用 ``--robot dual_franka`` 及相应任务卡和配置。按机器人部署文档配置 Env/VLA
端点或由 RPent 管理的策略；含 ``vla_grasp`` 的单臂任务卡需要配置 checkpoint 或提供
``--vla-endpoint``。回放在驱动初始化
（可能复位机器人）前、执行前请求确认，结束后由操作员判定任务是否成功。
本模式不能与 ``--interactive``、``--dashboard``、``--explore`` 同用。

像素或深度无效、目标违反已启用的工作空间边界、运动过大、原语执行失败都会停止回放。
左臂工作空间检查使用左臂基座坐标系。RPC 成功不代表任务成功，最终结果由操作员
确认。``flash_outcome.json`` 和 ``flash_recipe.jsonl`` 保存结果和已下发动作。

仅支持审阅后的 v1 任务卡；实验版 v2 的分阶段监督回放、阶段拼接、参考图选点及
历史点复用不属于本接口。运行需要对应机器人环境及操作员验证；离线单测不能证明
真机任务成功。

.. _agent:

Flash 模式加入大模型 Agent 介入选点
------------------------------------------

在 Flash 模式下，Molmo 找不到目标、选点的像素或深度无效，或请求失败时，
可以由 Agent 重新选点。

开启后，RPent 会先刷新观测，再让 Agent 在同一目标部位重试一次。
再次失败则停止回放，不执行本次运动。下一次平移仍先用 Molmo。

此功能默认关闭，只用于 Flash 模式的实时回放，不用于离线生成任务卡。

在回放命令中增加 ``--grounding-agent-model`` 即可开启：

.. code-block:: bash

   rpent --robot franka --planner flash --task-id 0 \
     --robot-config /path/to/robot.yaml --flash-plan plan.json \
     --molmo-endpoint http://localhost:9000 \
     --grounding-agent-model codex:YOUR_MODEL

用户可以指定 Astra 等 RPent 已支持的大模型来介入选点，以此提高选点成功率。
将 ``YOUR_MODEL`` 换成对应的模型名称，所选模型需要支持图像输入和结构化输出。
双臂 Franka 使用 ``--robot dual_franka``，并换成对应的任务卡和机器人配置。

模型登录和 API 配置参见 :doc:`../guides/configure_planner`。
使用 Codex CLI 时填写 ``codex:model``，使用 API 模型时填写 ``provider:model``。
需要更换模型端点时，可增加 ``--grounding-agent-base-url``。


Codex 复用已有的模型/provider 配置和文件登录，来加载介入的agent，不加载用户的 MCP 和插件。
如果检测到启用的 MCP，发送图片前会停止请求。若登录凭据只保存在系统钥匙串中，
请改用文件登录或设置 ``CODEX_API_KEY``。

每次尝试保存到对应步骤的 ``flash_grounding.json``。Agent 请求可能产生模型费用，
当前设置的超时时间为 90 秒；Agent 选点请求产生的 token 不计入 Flash 规划器的统计。

本地 Panda 工作站连接远端 pi0.5-DROID 策略
-------------------------------------------

原生 Panda/Robotiq 站点配置可连接 SSH 主机 ``3090`` 上已有的推理服务，
不在本地加载权重。该主机须支持非交互 SSH 登录，并在远端回环地址的
``8220`` 端口提供 DROID HTTP RPC 服务。本地 ``8220`` 端口须空闲。

.. code-block:: bash

   cd /home/chiangkaishek/RPent
   robots/franka/start_vla_tunnel.sh --start
   robots/franka/start_vla_tunnel.sh --status
   # 终端 1：启动未使能运动的 Env，不打开硬件控制桥。
   robots/franka/start_native.sh --robot-ip 172.16.0.40 --port 8770
   # 终端 2：Dashboard 连接已有的 Env 和策略服务。
   robots/franka/start_dashboard.sh --robot-ip 172.16.0.40

启动 Dashboard 前，将 ``robots/franka/config/planner.local.example.yaml``
复制为 ``planner.local.yaml``，手动填写中转站的 ``provider``、``model``、
``base_url`` 与 ``api_key``，并执行 ``chmod 600``。Git 会忽略该本地文件。
启动器固定使用 ``openai`` provider 对接 OpenAI Responses API，并将推理强度设置为
``xhigh``。密钥只通过 ``OPENAI_API_KEY`` 环境变量传给 API Planner，不会放入命令行。

打开 ``http://127.0.0.1:8771/``。启动脚本传入
``--vla-endpoint http://127.0.0.1:8220``，本地 ``vla.model_path`` 保持未设置。
启动 Dashboard 不会使能运动。真机执行前，须确认实际腕部与固定外部相机的角色，
启动图像服务并验证新鲜观测。合成观测推理返回有限的 ``[15, 8]`` 动作，
只能证明模型接口可用，不能证明硬件执行、标定精度或任务成功。
不得用零图像或重复视角代替缺失的相机图像。

Franka 面板中的“重新连接 Franka”会记录当前运动使能状态、停止当前控制、重启固定的
``rpent-native.service``，并等待 Env 恢复。重连前已启用运动时，重连完成后会恢复
启用；重连前未启用或无法读取状态时保持禁用。恢复仍受硬件配置和实时反馈检查约束。
此按钮要求 Native Env 由该用户级 systemd unit 托管。

运行 ``robots/franka/start_vla_tunnel.sh --stop`` 仅关闭此专用隧道。
脚本不会启动、重启或关闭远端模型进程。

DROID 动作换算与重观测周期
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

原生后端通过 ``native_control.droid_actions`` 选择
``droid_normalized_joint_velocity_local_limits_v1`` 契约，
``frequency_hz: 15.0``，``execution_horizon: 8``（整数 1–8）。每步计算
``v=clip(action,-1,1)*min(3.0,max_velocity)``，再计算
``q_target=clip(q_measured+v/15,joint_lower,joint_upper)``。
当前桥接限速对应 J1–J4 每步最多 0.02 rad，J5–J7 每步最多 0.0266667 rad。
笛卡尔规划的 ``joint_delta_scale`` 独立保留。夹爪通道仍为连续位置，
0 为打开、1 为闭合，不设置二值阈值。

客户端要求有限的 ``[15,8]`` 预测，检查服务声明的动作块长度，
并拒绝与 DROID 冲突的 embodiment。旧服务若没有声明 embodiment，
状态检查不能验证远端模型身份或动作语义。
Env 每轮最多执行前八步并返回新观测，``vla_grasp`` 丢弃剩余步骤后重新预测。
八步执行约 0.53 秒，另需加上观测和推理耗时。该换算不改变底层力矩增益、
参考限速，也不保证真机跟踪精度。

运行 ``python -m robots.franka.droid_shadow --help`` 查看无硬件控制的回放方式。
NPZ 观测需包含外部和腕部 RGB 图像、实测关节及归一化夹爪位置。
``--actions`` 使用保存的策略输出；``--vla-endpoint`` 显式请求模型推理。
两种方式都只根据同一份关节观测生成假想目标，须在真机动作验证前完成离线及真实观测
shadow 检查。

停止运行
------------

在终端按 Ctrl+C 请求结束 RPent；紧急情况下使用硬件急停按钮。确认机械臂与夹爪状态后，再按控制节点的停机流程关闭服务。
