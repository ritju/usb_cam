# Mixed container recovery on camera failure

The back-camera launch puts `usb_cam`, `cpp_video_stream` and `apriltag` in one
`component_container_mt`.  When the camera component fails during startup, the
container process must **exit** for the launch-level
`respawn=True, respawn_delay=10` policy to restart it.

Calling `rclcpp::shutdown()` from inside the component is not enough: the
container keeps running (and the other components stay loaded) even though the
camera node has no timer / no device.  The result is a camera stack that is
alive but never recovers without a manual restart.

The same applies when a component **fails to construct**: `rclcpp_components`
catches the constructor exception, returns a failed `load_node` response and
keeps the container process alive, and the stock launch_ros
`LoadComposableNodes` action only logs that failure.  `respawn=True` never
fires.  Both cases must terminate the container process.

## Fix

`UsbCamNode::fatalExit()` now:

1. logs `FATAL` with the reason;
2. flushes stdout/stderr;
3. calls `rclcpp::shutdown()`;
4. calls `_Exit(EXIT_FAILURE)`.

It deliberately does **not** run component destructors first: a wedged V4L2 fd
can block teardown, and the kernel releases the fd when the process dies
anyway.

Fatal paths that use it:

- `Failed to configure camera` (device open / S_FMT / G_FMT / REQBUFS errors);
- `Failed to start camera stream`;
- unknown `io_method`;
- invalid `publish_rate`;
- consecutive-bad-frame escalation (`frame_sanity_max_consecutive`);
- any exception thrown during `UsbCamNode` construction / initialization
  (including invalid parameter types) — logged as `Camera startup failed: ...`.

At the launch layer, `launch/fused_camera_container.py` no longer uses the
stock `LoadComposableNodes` action.  `launch/component_loader.py` provides
`LoadComposableNodesOrRestart`, which:

- calls the container's `load_node` service for every component;
- on a failed response, request exception, or timeout (60 s), logs the reason
  and **SIGKILLs the container process** (`event.pid` captured from
  `OnProcessStart`), so `respawn=True` restarts the whole stack;
- stops waiting when the container process is already dead (avoiding a stale
  loader attaching to the respawned container).

## Expected logs

```text
[FATAL] ... Failed to configure camera: Cannot access /dev/rgb_camera_back: No such file or directory
[ERROR] [component_container_mt-1]: process has died [pid ..., exit code 1, ...]
[INFO] [component_container_mt-1]: process started with pid ...
```

The last line is the launch respawn about 10 s later.  A component that fails
to load logs the loader error first:

```text
[ERROR] [component_loader]: Failed to load node ...; terminating container '/fused_usbcam_back' (pid ...) so the launch respawns it
[ERROR] [component_container_mt-1]: process has died [pid ..., exit code -9, ...]
```

Each respawn is
followed by

```text
[fused_usbcam_back]: Load Library: .../libusb_cam_node.so
[fused_usbcam_back]: Instantiate class: ...UsbCamNode
```

because the launches no longer rely on `ComposableNodeContainer`'s one-shot
component load.  They start the container with an empty description list and
register:

```python
def on_start(event, context):
    return [LoadComposableNodesOrRestart(
        composable_node_descriptions=nodes,
        target_container=container,
        container_pid=event.pid,
    )]

RegisterEventHandler(OnProcessStart(
    target_action=container,
    on_start=on_start,
))
```

`OnProcessStart` fires for the initial process and for every respawn, so the
camera, recorder and AprilTag components are loaded again each time.

## Tests

`test/test_fused_container_recovery.py` covers the loader (failed response,
exception, timeout, dead container) and runs real `ros2 launch` cases that
assert the container respawns after both a failed component load and a camera
startup exception, so later launch refactors cannot silently drop the restart
path.

## Trade-off

The whole mixed container restarts, including the recorder and AprilTag
detector.  That is intentional for a camera failure: the downstream consumers
need a working image source.  If a deployment needs camera-only recovery, run
`usb_cam` in a separate container/launch instead of the mixed container.
