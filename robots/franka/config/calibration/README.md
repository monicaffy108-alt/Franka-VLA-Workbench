# Robot 172.16.0.60 external-camera calibration / 外部相机标定

`kinect_v2_robot60_20261105.yaml` is an easy_handeye-compatible source used by
`robot3.yaml` under `perception.calibration.external`. It stores **T_base_camera**,
not its inverse. Translation is in meters and quaternion fields are qx/qy/qz/qw.
`eye_on_hand: false` means camera points map directly into libfranka's **O base**,
without multiplication by the current end-effector pose or the contact-A offset.

相机为 Kinect V2 `277805633947`，输出 640×360、旋转 0°，坐标为彩色光学系
（X 向图像右、Y 向图像下、Z 沿视线向前），目标为 libfranka `O_T_EE` 中的 O
基座坐标系。`T_base_camera @ [x_camera,y_camera,z_camera,1]` 得到基座坐标。
它不是法兰、EE、夹爪 A 点、Kinect 深度/红外或模型世界坐标系。

The touch solver already uses the A-point offset when deriving base-frame board
points. Applying that offset again to the exported camera transform is incorrect.
The relation `T_base_camera @ T_camera_board == T_base_board` was verified along
with the existing RPent perception transform loader. Native camera metadata now
publishes the same matrix as `extrinsic_cam2base`. No controller TCP changes.

## Provenance and acceptance / 来源与验收

Source session: `calibration_tools/sessions/d435i_touch_20261105_101306_782932`.
The historical directory name contains `d435i`, but its actual serial and recorded
camera contract identify Kinect V2. The source manifest matched the original
report's SHA-256. A consistent read-only snapshot was re-solved with the approved
RMS <=3 mm / max <=4 mm gates; no source sample or old report was overwritten.

- Fit: RMS 2.131239 mm; maximum 3.455295 mm (6 points).
- Held-out: RMS 1.705001 mm; maximum 2.008523 mm (3 points).
- New report and snapshot: `calibration_tools/validation/kinect_rpent_integration_20261105/`.

原报告使用 RMS≤2 mm 而未通过；重新求解仅采用用户指定的新门限，矩阵保持一致。
这不是三维工作空间的全面精度认证；棋盘平面内验证不能排除共同 TCP 系统误差。

## Runtime contract / 运行时约束

The native backend requires the matching robot IP, camera serial, image size,
rotation/optical frame, K and distortion metadata. Changes are rejected before
observations can use stale calibration. Restart the Env process to load a changed
calibration configuration; loading alone does not enable hardware motion.

The wrist D405 entry stores **T_EE_camera**, mapping the D405 color optical frame
into libfranka's current ``O_T_EE`` end-effector frame. Its supplied
``T_flange_camera`` was converted with ``inverse(F_T_EE) @ T_flange_camera``;
the configured Desk tool must retain the recorded 174 mm ``F_T_EE`` transform.

Kinect V2 depth is factory-registered into the color frame before resizing and
rotation. D405 depth is aligned to color by librealsense. Both services publish
lossless uint16 depth with an explicit scale. RPent converts valid samples to
float32 meters, then applies the calibration file's optional additive
``depth_correction``; zero/invalid depth remains zero. The Kinect correction is
measured on a known ``Z=0`` ArUco paper plane at multiple image positions. Factory pinhole K with empty Kinect RGB distortion coefficients
remains the stream assumption, not a new intrinsic calibration. The pi0.5 RGB
policy input and action semantics are unchanged.
