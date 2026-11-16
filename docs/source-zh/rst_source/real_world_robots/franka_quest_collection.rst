Franka Quest 3 数据采集
===========================

本流程使用 Open-Teach 的 Meta Quest 3 应用控制 ``172.16.0.60`` 的 Franka，
同时由 RPent 记录本机 Kinect V2 与腕部 D405 的同步 RGB-D 观测。机械臂控制仍由
RPent 的原生 pi0.5/RoboLab Bridge 负责；Open-Teach 提供 Quest 协议，RoboLab
采集仓库提供仅追加的 HDF5 writer。

两个外部仓库不会复制进 RPent，而是固定到明确 commit。每次启动前，RPent 都会检查
两个 commit 和 Quest APK 的 SHA-256。RoboLab 仓库没有发布覆盖整个源码仓库的许可，
因此 RPent 只在运行时从固定的本地 checkout 加载其 Python writer。

前置条件
--------

先完成 :doc:`franka` 中的原生 Franka 配置，并确认：

* 工作站可通过 Franka 控制网卡访问 ``172.16.0.60``；
* ``robots/franka/config/robot3.yaml`` 对应当前安装的 Robotiq、D405 序列号
  ``262422273537``、Kinect V2 序列号 ``277805633947``，以及该工位审核过的标定；
* Bridge 硬件配置与当前机械臂一致；``--enable-motion`` 不会绕过工具、payload
  或实时反馈检查；
* 操作员始终守在急停旁。首次测试前清空机械臂可达范围内的人员和障碍物。

安装 Franka extra，并下载固定的外部版本：

.. code-block:: bash

   uv sync --extra franka
   scripts/fetch_vr_collection_sources.sh

脚本会在 Git 忽略的 ``third_party/`` 下创建 checkout，并验证：

* RoboLab 采集 commit
  ``ff8d0c428b436413d22a69a3bd073dcff1c08ecd``；
* Open-Teach commit ``32a7d44b33953066ff27312a7b2b4c294f4f52c5``；
* ``VR/APK/SingleArmBot.apk`` SHA-256
  ``5a4547e24d4bd20b9b54ee19fdba6c858ab945bbb4730427d56a1c650ee93b98``。

安装 Quest 应用
---------------

在 Quest 3 中启用开发者模式和 USB 调试。安装 Android platform-tools（系统包通常名为
``adb``），连接并授权一台头显，然后执行：

.. code-block:: bash

   robots/franka/install_quest_apk.sh

安装脚本只在 APK 哈希匹配且恰好存在一台已授权 Android 设备时继续。如果工作站无法
通过包管理器安装 ``adb``，也可以使用 SideQuest 安装同一个固定 APK。

配置 Quest 网络
---------------

头显连接的是 **工作站**，不是直接连接机械臂。让 Quest 与工作站的 Wi-Fi/LAN 接口位于
同一网络。在 Open-Teach 应用中打开 **Menu**，选择 **Change IP**，填写 Quest 能访问的
工作站地址。除非 Quest 确实能路由到 Franka 控制网段，否则不要填写 ``172.16.0.60``。

用以下命令查看工作站地址：

.. code-block:: bash

   ip -4 -brief address

在面向 Quest 的接口上允许以下固定 TCP 端口入站：

.. list-table::
   :header-rows: 1

   * - 端口
     - 方向
     - 数据
   * - ``8087``
     - Quest 到工作站
     - 右手 24 个关键点
   * - ``8095``
     - Quest 到工作站
     - 高/低平移分辨率
   * - ``8100``
     - Quest 到工作站
     - 机械臂继续/暂停状态
   * - ``10505``
     - 工作站到 Quest
     - 640 x 360 双相机 JPEG 预览

本机相机服务只监听 loopback：D405 使用 ``127.0.0.1:8765``，Kinect 使用
``127.0.0.1:8766``。不要把这两个 HTTP 端点暴露到头显网络。

无运动检查来源和相机
--------------------

首次运行，以及更换相机、标定或外部源码后，先执行：

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task inspect \
     --collector operator \
     --inspect

该命令不会连接 FCI，也不会使能运动。它会检查来源版本、相机身份、内参、标定分辨率、
对齐深度、帧新鲜度，以及 Kinect/D405 配对。健康的已有相机服务会被复用；仅当本机
endpoint 明确拒绝连接时，RPent 才启动配置中的服务，并在退出时只停止自己拥有的进程。

无运动测试 Quest 数据流
------------------------

安装 APK 并配置工作站 IP 后，在打开 FCI 之前先验证头显协议：

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task quest-smoke \
     --collector operator \
     --quest-smoke-test

在 Quest 应用中选择 **Stream**，并人工确认双相机预览持续刷新。该命令最多等待 60 秒
接收手部数据，然后要求关键点序号持续递增 5 秒。它不会启动 Bridge，也不会向机械臂
发送命令。成功的 JSON 报告中 ``motion_enabled`` 为 ``false``，并包含
``quest_stream.new_frames``。此检查用于在考虑真机控制前识别随附 APK 可能出现的首帧后
停滞问题。

运行采集
--------

先启动工作站进程：

.. code-block:: bash

   robots/franka/start_vr_collection.sh \
     --task "拿起插头" \
     --task-id plug \
     --collector operator \
     --enable-motion

进程会在所有工作站接口上绑定 Quest socket，启动双相机预览，显式使能已验收的 Bridge，
并独占唯一机械臂命令流。启动后先保持当前机械臂和夹爪状态。

在 Quest 应用中填写工作站 IP 并选择 **Stream**。Open-Teach 使用以下左手手势：

.. list-table::
   :header-rows: 1

   * - 左手捏合
     - 边框颜色
     - RPent 行为
   * - 中指
     - 蓝色
     - 绝对机械臂模式。RPent 先锁存当前手部和机械臂位姿，再允许运动。
   * - 食指
     - 绿色
     - 相对/仅手模式。RPent 保持机械臂，并使旧位姿基准失效。
   * - 无名指
     - 红色
     - 暂停。RPent 保持机械臂。
   * - 小指
     - 黑色
     - 分辨率选择。选择 High 或 Low；重新进入蓝色模式前，RPent 保持机械臂。

右手拇指与食指的距离连续控制 Robotiq 开口。每次暂停、进入相对模式、Quest 消息过期
或打开分辨率菜单后，都必须重新进入蓝色模式并建立新基准，避免恢复控制时沿用旧手部
位姿造成跳变。

终端按键只控制 episode 记录，不改变上述遥操作模式：

.. list-table::
   :header-rows: 1

   * - 按键
     - 操作
   * - ``r``
     - 蓝色模式完成标定且两路相机新鲜时开始记录。
   * - ``e``
     - 结束本条记录，保持机械臂并进入审阅。
   * - ``s``
     - 将审阅结果保存为成功 episode。异步 HDF5 写入排空期间继续保持机械臂。
   * - ``d``
     - 丢弃当前审阅记录。
   * - ``q``
     - 中止未保存数据，保持机械臂，停止 Bridge session 并退出。

首次测试应空载并使用很小的手部动作。当前工位配置将单条命令限制为 1 cm 和
0.05 rad，将目标限制在当前蓝色模式起点每轴 20 cm、旋转 1 rad 内，并保留 Bridge
关节限位。这些边界不是无碰撞工作空间，也不能替代急停。

记录数据
--------

成功 episode 保存到 ``data/franka_vr``。丢弃或未完成的记录不会发布。每个 HDF5 包含：

* ``images/main`` 和 ``images/wrist``：补边后的 224 x 224 RGB ``uint8``；
* ``depth/main`` 和 ``depth/wrist``：相机原始分辨率的 ``uint16`` 毫米深度；
* 实测 ``q``、``gripper_width``，以及 Bridge 已 ACK 的 ``q_target``、
  ``gripper_command_width``；
* 相机接收时间、就绪时间、设备时钟和 frame id；
* ``quest/keypoints``、来源序号、主机接收时间、分辨率模式和拇指-食指距离；
* 文件属性中的两个上游 commit、APK 哈希、机器人 IP 和序列化相机 contract。

只有 Bridge 已 ACK 的命令才可进入记录。相机帧从机器人状态审计时刻之前的历史帧中
选择，帧龄不超过 200 ms，两路主机接收时间差不超过 80 ms。这是主机时间配对，
不代表相机曝光在硬件上同步。

故障排查与验证边界
------------------

Quest 没有预览或关键点时，检查 APK 中的工作站 IP、四个防火墙端口，以及是否有其他
进程占用端口。无法开始记录时，先进入蓝色模式并等待标定日志。相对、暂停、格式错误
或超过 250 ms 的 Quest 消息都会按设计保持机械臂。

固定的 Open-Teach Unity 源码在发送手部帧后还保留了一次旧的
``PushSocket.ReceiveFrameBytes()`` 调用，而 PUSH socket 不接收回包。因此在使能运动前，
必须先用实际头显验证随仓库提供的 APK。如果应用在第一帧后停止，应从固定 Unity 工程
重新构建 ``SingleArmBot.apk``，并删除该 receive 调用；不要把工作站 PULL socket 改成
不兼容的 request/reply 协议。

相机进程日志位于对应 session 的 ``logs/cameras``。来源 commit 或 APK 哈希错误时重新
运行 fetch 脚本。Bridge 硬件配置、实时调度、Robotiq 或 FCI 错误必须按原生
Franka 流程处理，不能在 VR 适配层绕过。

``--inspect`` 能验证本地软件、两路实时相机和已保存 contract。Quest smoke test 还会在
无运动状态验证持续关键点数据，并发布预览供操作员在头显中检查。两者都不能验证 FCI
控制、真机运动、碰撞间隙、新场景标定精度或任务成功。第一次真机测试必须由现场操作员
在空工作区完成，并确保可立即触发急停。
