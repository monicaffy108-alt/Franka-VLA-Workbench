# Kinect v2 camera service

`kinect_camera_service` exposes the Kinect v2 color stream through the same
loopback JSON endpoint consumed by the native Franka backend:

```text
GET http://127.0.0.1:8766/raw/base
```

It uses libfreenect2 and publishes RGB plus color-aligned depth. The deployed command below
uses the current horizontal mount without rotation (`--rotate-deg 0`) and
outputs 640x360 RGB-D frames. PNG encoding stays below the native backend's
0.5 second freshness bound. The depth stream is factory-registered to color and
encoded losslessly as uint16 millimeters; RPent converts it to float32 meters.

Build the optional target after installing libfreenect2 and libpng:

```bash
cmake -S calibration_tools -B build/calibration_tools -DCMAKE_BUILD_TYPE=Release
cmake --build build/calibration_tools --target kinect_camera_service -j2
```

Start the wrist RealSense service and the fixed external Kinect service in
separate long-running shells:

```bash
PYTHONPATH=calibration_tools .venv/bin/python calibration_tools/raw_camera_service.py \
  --wrist-serial 262422273537 --port 8765 --width 640 --height 480 \
  --fps 15 --publish-fps 10

build/calibration_tools/kinect_camera_service \
  --serial 277805633947 --port 8766 --width 640 --height 360 --publish-fps 10 --rotate-deg 0
```

`robots/franka/config/robot3.yaml` assigns the Kinect to `external_1` and the
RealSense to `wrist_1`. The wrist remains D405. Old D435i calibration sessions are not Kinect
calibration and must not be reused as Kinect extrinsics.


## Kinect touch calibration / Kinect 触碰标定

The workbench now defaults to Kinect V2 serial `277805633947`, backend `kinect2`,
and `http://127.0.0.1:8766/raw/base`. Start without `--session` to create a new
Kinect session; old D435i sessions retain their own serial, endpoint and driver.

```bash
cd /home/chiangkaishek/RPent
.venv/bin/python calibration_tools/touch_workbench.py --no-gripper-autostart
```

此命令启动相机及网页，不自动激活夹爪。网页中显式开始采集仍会闭合夹爪。
需要打开旧 D435i 配置时可传 `--camera-backend realsense`，不要将旧会话当作新相机的外参。
相机旋转和分辨率属于标定配置，采集后不可更改。

The Kinect service publishes RGB plus factory-registered depth aligned to the
output color pixels. Depth is encoded losslessly as uint16 millimeters and the
native backend converts it to float32 meters. Its factory color K is exposed with
no RGB distortion coefficients (`distortion: []`); this remains a pinhole
assumption, not a newly measured intrinsic calibration. Rotation is applied to
both RGB and registered depth and recorded in `rotate_deg` and `optical_frame`.
Inspect reprojection, depth coverage, and held-out contact residuals before use.

## Single camera owner / 避免重复取流

The service locks `/tmp/rpent-kinect-<serial>.lock` before opening USB and binds
its HTTP listener before constructing the Kinect stream. A second instance for
the same serial, or an occupied port, fails before device enumeration. Do not
remove the lock file to bypass ownership. Client read/write timeouts prevent an
incomplete HTTP request from indefinitely blocking frame delivery.

若接口返回 `503: no fresh Kinect frame`，表示服务没有足够新的帧，不是网页令牌
错误。检查是否有旧取流进程卡在关闭阶段、USB 连接或数据流中断；不要重复启动
更多取流进程。相机服务恢复后工作台会自动重新取图，无需重建标定会话。
进程独占锁仅约束采用此服务的进程，不能代替其他 SDK 程序之间的设备协调。
