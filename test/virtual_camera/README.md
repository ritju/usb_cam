# 虚拟相机（无硬件测试）

本目录提供一台**用户态 V4L2 虚拟相机**，让 `usb_cam` 在没有真实摄像头
（没有 `/dev/video*`、也没有 `v4l2loopback` 内核模块）的机器上完整跑起来：
启动 → V4L2 采集 → MJPEG 解码 → 帧校验 → 去畸变（CPU/GPU）→ 发布
`image_raw` + `camera_info`。

不修改驱动、节点和 launch 的任何生产代码。

## 原理

`v4l2_virtual_camera.cpp` 编译成 `libusb_cam_virtual_camera.so`，通过
`LD_PRELOAD` 注入节点进程：

- 节点配置 `video_device:=/dev/null`。`/dev/null` 是真实的字符设备，所以驱动里的
  `stat()`（`S_ISCHR` 检查）和 `open(O_RDWR)` 都自然成功；
- 垫片拦截该 fd 上的 `ioctl()` / `mmap()` / `close()`，按 V4L2 协议实现
  `QUERYCAP`、`ENUM_FMT`、`ENUM_FRAMESIZES`、`ENUM_FRAMEINTERVALS`、`G/S_FMT`、
  `G/S_PARM`、`CROPCAP`、`REQBUFS`、`QUERYBUF`、`QBUF`、`DQBUF`、`STREAMON/OFF`、
  `G/S_CTRL`、`QUERYCTRL`；
- 帧数据来自**真实录制** `/rgb_camera_back/compressed`（`extract_frames.py`
  从 rosbag2 抽取的 JPEG），按 MJPEG 流回放，因此 `pixel_format: mjpeg2rgb`
  的解码路径与真机完全一致；
- `select()` 依赖 `/dev/null` 永远可读；`DQBUF` 每被调用一次就给出下一帧，并
  带上 `CLOCK_MONOTONIC` 时间戳（节点再换算成 epoch 时间）。

因为节点走的是同一套 `UsbCam` + `UsbCamNode` 代码，帧校验、坏帧计数、
watchdog、`fatalExit` 重生等行为都能被测到。

**为什么要把帧重编码成 4:2:2**：`MJPEG2RGB` 的 `sws` 上下文是按
`av_device_format` 参数建立的（back 相机配置是 `YUV422P`），但它不会按每帧
实际解码格式更新。rosbag 里的 `/rgb_camera_back/compressed` 是节点用 OpenCV
二次编码的 **4:2:0** JPEG，直接回放会让 `sws_scale` 按 4:2:2 的几何去读 4:2:0
的色度平面而崩溃。因此垫片在加载时把每帧解码→按 4:2:2 重编码（与真机 UVC
MJPEG 一致），启动脚本同时传 `av_device_format:=YUV422P`。手动运行节点时若
不传这个参数（默认 `YUV444P`），同样会触发该崩溃——这是驱动侧既有假设，
不是虚拟相机引入的问题。

## 用法

1. 抽取帧序列（只需 `python3` 标准库；可在宿主或容器里跑）：

   ```bash
   ./extract_frames.py \
       --bag /home/sherlock/data/rosbags/imu_3d_lidar_full/mk29/bag_recordings/recording_20260605_171202 \
       --topic /rgb_camera_back/compressed \
       --out frames --count 60
   ```

   也可以直接指向任意包含 `*.jpg` 的目录（脚本按文件名排序循环播放）。

2. 构建垫片（随 `usb_cam` 一起构建，`BUILD_TESTING` 默认开启）：

   ```bash
   colcon build --merge-install --cmake-args \
     -DCMAKE_PREFIX_PATH="/opt/opencv_lib;/opt/pcl_lib;/opt/depends/install"
   source install/setup.bash
   ```

   产物：`install/lib/usb_cam/libusb_cam_virtual_camera.so`。没有 libjpeg 时
   该目标自动跳过（只影响测试）。

3. 启动节点：

   ```bash
   ./run_virtual_camera.sh
   ```

   默认发布 `/rgb_camera_back/image_raw`、`/rgb_camera_back/camera_info`，
   640x480、10 fps、CPU 去畸变。

4. 验证：

   ```bash
   ros2 topic hz /rgb_camera_back/image_raw
   ros2 topic echo --once /rgb_camera_back/camera_info --field width
   ros2 run usb_cam show_image --topic /rgb_camera_back/image_raw   # 需要图形界面
   ```

## 可配置项

| 环境变量 | 默认 | 说明 |
|---|---|---|
| `USB_CAM_VIRTUAL_FRAMES` | `test/virtual_camera/frames` | JPEG 帧目录 |
| `USB_CAM_VIRTUAL_DEVICE` | `/dev/null` | 被接管的设备路径（节点 `video_device` 必须一致） |
| `USB_CAM_VIRTUAL_WIDTH` / `_HEIGHT` | `640` / `480` | 请求的分辨率；与帧尺寸不同时用 libjpeg 重采样 |
| `USB_CAM_VIRTUAL_UNDISTORT` | `1` | 是否去畸变 |
| `USB_CAM_VIRTUAL_UNDISTORT_GPU` | `0` | `1` = CUDA 去畸变 |
| `USB_CAM_VIRTUAL_WITHOUT_UNDISTORT` | `0` | `1` = 关闭去畸变 |
| `USB_CAM_VIRTUAL_FPS` | `10` | 上报给驱动/节点的帧率 |
| `USB_CAM_VIRTUAL_BAD_FRAME_EVERY` | `0` | 每第 N 帧发送无 SOI 的坏载荷，用于测 `frame_sanity` 丢帧与连续坏帧重启 |
| `USB_CAM_VIRTUAL_SOLID` | 空 | `red`/`green`/`blue`（或 `R,G,B` 三元组）：输出该纯色帧，忽略帧目录 |
| `USB_CAM_VIRTUAL_MAX_FRAMES` | `300` | 最多加载的帧数（等间隔抽样） |
| `USB_CAM_VIRTUAL_SHIM` | 自动查找 | 垫片 `.so` 路径 |
| `USB_CAM_VIRTUAL_EXTRA_LIB_DIRS` | `/opt/depends/install/lib /opt/opencv_lib/lib /opt/pcl_lib/lib` | 追加到 `LD_LIBRARY_PATH` 的第三方库目录 |

示例：

```bash
# GPU 去畸变
USB_CAM_VIRTUAL_UNDISTORT_GPU=1 ./run_virtual_camera.sh

# 1280x1024（帧会被重采样）
USB_CAM_VIRTUAL_WIDTH=1280 USB_CAM_VIRTUAL_HEIGHT=1024 ./run_virtual_camera.sh

# 每 5 帧注入一个坏帧：日志出现 "dropping frame"，累计 10 次后容器退出（fatalExit）
USB_CAM_VIRTUAL_BAD_FRAME_EVERY=5 ./run_virtual_camera.sh

# 追加节点参数
./run_virtual_camera.sh -p publish_rate:=5.0
```

## 自动化测试场景

两个场景脚本都需要先 `source install/setup.bash`（脚本内部也会自动 source），
运行环境需要 `numpy`（ROS 2 自带即可）。

### 场景 1：纯色 R/G/B 通道校验

```bash
./scenario_channel_order.sh
```

对 `undistort=on` 和 `undistort=off` 各跑三次（红、绿、蓝纯色帧），每次启动真实
节点并订阅 `/rgb_camera_back/image_raw`，**按消息 `encoding` 解码字节**后检查
中心区域的 RGB 中位数：主通道必须接近 255、其余通道接近 0，且 `encoding` 必须
分别是 `bgr8`（去畸变后）和 `rgb8`（不去畸变）。正常代码输出：

```text
  [PASS] undistort=on  red   encoding=bgr8  rgb=(255, 0, 0)     frames=5
  [PASS] undistort=on  green encoding=bgr8  rgb=(0, 255, 0)     frames=5
  [PASS] undistort=on  blue  encoding=bgr8  rgb=(0, 0, 255)     frames=5
  [PASS] undistort=off red   encoding=rgb8  rgb=(255, 0, 0)     frames=5
  ...
RESULT: PASS
```

### 场景 2：复现历史提交里的去畸变 R/B 通道错误

```bash
./scenario_historical_rgb_bug.sh
```

脚本会：

1. 把 `src/usb_cam_node.cpp` 临时改回 **commit `7be554d`（修正颜色通道）之前**的
   写法（`patches/reintroduce_color_channel_bug.patch`：把 `encoding` 赋值放回
   `if (data.size() != ...)` 块内），重新编译；
2. 跑场景 1 的通道测试（`--undistort on`），**要求它失败**——此时红帧会被解码成
   `(0, 0, 255)`、蓝帧变成 `(255, 0, 0)`（绿帧不受 R/B 交换影响，仍通过）；
3. `git checkout` 恢复源码并重新编译，**要求测试通过**。

退出时通过 `trap` 保证源码被还原并重新编译（前提：脚本运行前
`src/usb_cam_node.cpp` 没有本地改动，否则脚本会直接拒绝执行）。脚本会自动定位
git 仓库**上层**的 colcon 工作区根并构建到 `install/`，不会污染包目录。

实测输出（历史代码 → 固定代码）：

```text
== 2/3 run the channel test on the historical code (it must fail)
  [FAIL] undistort=on  red   encoding=bgr8  last_rgb=(0, 0, 255)     frames=5
  [PASS] undistort=on  green encoding=bgr8  last_rgb=(0, 255, 0)     frames=5
  [FAIL] undistort=on  blue  encoding=bgr8  last_rgb=(255, 0, 0)     frames=5
RESULT: FAIL
[expected] channel test failed with exit code 1: bug reproduced
...
RESULT: PASS - historical R/B swap reproduced and the fixed code passes
```

历史 bug 的机制：旧代码只在缓冲区尺寸变化时才写 `encoding`（`rgb8`）。去畸变
那一帧会被 `undistortImage()` 替换成 `bgr8` 的消息，于是从第二帧开始：字节是
`get_image()` 填入的 RGB，而 `encoding` 仍是 `bgr8`，消费者按 BGR 解读就得到
红蓝互换的图像。

## 覆盖范围与限制

覆盖：

- `UsbCam` 的 `configure/start/get_image` 全流程，包括 `sizeimage`、几何校验、
  `S_PARM` 跳过逻辑、MMAP 多 buffer "只取最新帧"；
- `mjpeg2rgb` 的 ffmpeg 解码 + 帧校验（SOI/长度）、坏帧计数与升级重启；
- `undistortImage()` 的 `initUndistortRectifyMap` + CPU `remap` / CUDA `remap`；
- `CameraPublisher` 的 `image_raw` + `camera_info`、timestamp、watchdog heartbeat。

不覆盖：

- 真实 UVC 驱动的时序/丢包、`VIDIOC_S_PARM` 的真实提交、USB 热插拔；
- 真机的 `exposure/focus/white_balance` 行为（控制项只是模拟成功）；
- `v4l2-ctl`、ffmpeg 等**其他进程**看不到这台虚拟相机（它只在
  `LD_PRELOAD` 的进程内有效）；
- `io_method:=read`（只实现 MMAP 路径，与部署配置一致）。

若以后需要"系统级"的虚拟相机（任何 V4L2 程序可见），可在 WSL2 上编译
`v4l2loopback` 内核模块，再把设备 `--device` 挂进容器；本目录的方案不需要
内核模块、不需要 root、重启后依然可用。
