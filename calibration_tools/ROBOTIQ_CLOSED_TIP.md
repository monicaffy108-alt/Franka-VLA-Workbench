# Nominal closed Robotiq fingertip / 闭合指尖模型计算

`robotiq_closed_tip.py` reads the official Robotiq 2F-85 macro, including its
`gripper_closed_position` default and mimic joints, then transforms distal
visual-mesh vertices into `robotiq_85_base_link`. It does not contact hardware.

本工具读取官方 2F-85 宏中的闭合角度与 mimic 关节，使用真实 visual 网格顶点，
而非碰撞包围盒角点。默认输出夹爪基坐标中的候选点，不连接硬件，不修改控制 TCP。
照片右侧不等于 URDF 的 right；必须确认具体指爪及角点。

Local source: `/home/chiangkaishek/robotiq_ws/src/ros/grippers/robotiq_description`.
Repository: `https://github.com/robotiq/ros`, revision
`f95169e1b085254e0a98159ca93bdd1aff7a681f`. The report records file SHA-256 hashes.

```bash
/home/chiangkaishek/RPent/.venv/bin/python \
  /home/chiangkaishek/RPent/calibration_tools/robotiq_closed_tip.py \
  --description /home/chiangkaishek/robotiq_ws/src/ros/grippers/robotiq_description \
  --output /tmp/robotiq_closed_tip_candidates.json
```

Use a new output path; existing reports are not overwritten. Optional
`--mount-json` accepts explicit **row-major nested 4x4** matrices named
`T_flange_gripper_base` and `T_flange_ee`. These map gripper-base and EE
coordinates into flange coordinates. EE points follow:

`p_ee = inverse(T_flange_ee) @ T_flange_gripper_base @ p_gripper_base`.

可选安装参数必须来自与实物一致的装配定义，不能以单位矩阵猜测。libfranka 的
16 元素矩阵是列优先，必须先按列优先解码为 4x4，再传入此工具。
当前报告没有实际 flange→夹爪基座安装变换，所以不输出 `p_ee_m`。

The saved controller readback from
`pi05_control/config/tools/backups/robot60_franka_hand_20261102_171226/fci_state_after.json`
has `F_T_EE` translation Z approximately 0.174 m with identity rotation. This
is a dated configuration snapshot, not a live read or proof of mounting geometry.
It supersedes the earlier 0.1034 m snapshot for that recorded configuration only.

闭合角 0.7929 rad 是资产中的标称参数，不证明实物已完全闭合；0.8 rad 是关节上限，
不是应直接替换的闭合角。串口位置 227 也不是弧度值。模型无载闭合状态与实物
接触状态应分别验证。报告不能当作实测 TCP 标定或自动启用的相机标定输入。

## Contact A with reference installation 1 / 第一种参考安装的 A 点

The user selected `nickswalker/franka-robotiq-end-effectors/robotiq-2f-85`,
revision `e053dff4df3ebc2bed9b62ac255d30aaac18a29e`. The separate
`solve_robotiq_reference_tip.py` registers the official fixed base mesh to
that assembly's fixed base, including nested CAD transforms, then composes
the supplied URDF visual rotation. It uses native assembly node coordinates;
the assembly's physical length axis and the reference TCP both run along +Z.
It does not reuse the static assembly's open finger pose as a closed pose.

用户指定第一种参考安装后，新工具将官方夹爪固定基座网格与参考装配的基座配准，
再叠加参考 URDF 的 visual 旋转。闭合角点仍来自官方可动 URDF。参考中的蓝色
小圆件被解释为指示灯，其位置映射到官方模型 +Y 面；指尖朝上、面对 +Y 面时，
观察者左侧是 -X，因此 A 对应 `right_v1148`。这是几何识别推断，不是语义 LED 标注。

For the saved 174 mm `F_T_EE`, the nominal result is approximately
`p_ee_tip_m = [0.0070467, 0.0048616, -0.0033734]`. The report includes
source hashes, transformations, competing registration orientations and
residuals. This supersedes the earlier 11 mm / zero-yaw / `left_v1148`
conditional estimate. Registration residuals are model agreement, not physical
TCP accuracy. Physical closure and current EE state were not measured.

基于保存的 174 mm EE 配置，A 点偏移约为 `[7.05, 4.86, -3.37] mm`。
这取代先前的条件估计，但仍需实物验证；不能自动写入控制器。若实际 `F_T_EE`
或安装方式改变，必须重新换算，不能只沿用这三个数值。

Reproduce from repository root (choose a new output path):

```bash
.venv/bin/python calibration_tools/solve_robotiq_reference_tip.py \
  --description /home/chiangkaishek/robotiq_ws/src/ros/grippers/robotiq_description \
  --mesh calibration_tools/validation/franka_robotiq_reference_e053dff4/mesh.dae \
  --reference-urdf calibration_tools/validation/franka_robotiq_reference_e053dff4/endeffector.urdf \
  --state-json pi05_control/config/tools/backups/robot60_franka_hand_20261102_171226/fci_state_after.json \
  --output /tmp/robotiq_contact_A_model_result.json
```
