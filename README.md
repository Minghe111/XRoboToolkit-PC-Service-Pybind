# XRoboToolkit-PC-Service-Pybind

[PC service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service) · **Python bindings** · [Simulation examples](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python)

`xrobotoolkit_sdk` exposes headset, controller, hand and body tracking data to Python. This fork extends the [upstream bindings](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/c64ccf6acd577a333e03b66fafe8efeeceb511b1) with [per-stream diagnostics and fault isolation](bindings/py_bindings.cpp). A malformed joint can leave an older value in the cache while other joints continue to update. Disconnect events clear the cached controller inputs.

## Choose a binding build

| Goal | Where to start | What to expect |
| --- | --- | --- |
| Read poses in a teleoperation example | [Upstream package at `8941e1d`](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind/tree/8941e1dbbf4313fe83846f82984eaa8c992690bf) | Version 1.1.0 uses `python -m pip install xrobotoolkit-sdk`. Its wheels bundle the platform SDK. |
| Investigate stale or partial body frames | [This fork’s source build](#building-the-project) | [Version 1.0.2](setup.py) includes `get_stream_diagnostics()` and `get_body_parse_counts()`. The upstream revision above lacks these two methods. |

Both builds import as `xrobotoolkit_sdk`. Use separate environments when comparing them. An installer that clones upstream and runs `bash setup_ubuntu.sh` expects an older layout. Upstream removed that script. This fork retains [its own Ubuntu installer](setup_ubuntu.sh).

Check the loaded extension before opening the service. The feature check also works when the package version alone is ambiguous.

```bash
python -c "import xrobotoolkit_sdk as x; print(x.__file__); print({name: hasattr(x, name) for name in ('get_stream_diagnostics', 'get_body_parse_counts', 'get_body_joints_timestamp')})"
```

## Is the body stream still updating?

The [body stream example](examples/check_body_stream.py) compares five successive one-second windows. It reads counters and joint timestamps without sending robot commands. First run the offline tests with synthetic snapshots. The second command needs this fork’s extension, the PC service and a connected headset with body tracking enabled.

```bash
python -m unittest discover -s examples -p test_check_body_stream.py
python examples/check_body_stream.py
```

| Observation across samples | Next check |
| --- | --- |
| `offline` or `new baseline needed` | Check the service and headset connection. A disconnect or a counter reset invalidates the interval. |
| `json_seq` stays flat | Check state callbacks in the [PC service console](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/tree/85bac4dbc1fd5cef42c74a160d9c30aa3491f122/RoboticsService/SDKDemo/CppSrc/ConsoleDemo). |
| JSON arrives but `body_present` stays flat | Check whether the source is sending a `Body` section. |
| `body_present` rises but `joint_arrays` stays flat | Inspect `Body.joints`. The second counter counts arrays, including empty ones. |
| Both rise but some of the 24 timestamps stay fixed | Compare `advancing`, `unchanged` and `regressed` with `parse_error_count`. A malformed joint can retain an older value while its neighbors update. |

The example reports **counter changes** per window. Its three reads happen separately, so a callback can land between them. Compare several windows before drawing a conclusion. Timestamp progression alone cannot verify the pose values. A parse error may also come from a different section of the packet.

`*_rx_mono_ns` uses the host monotonic clock. Compare successive values on the same host. `source_timestamp` comes from the device message and can repeat. Subtracting these two clocks cannot measure transport latency.

## Requirements

- Python 3.10 or newer, CMake 3.14 or newer, and a C++17 compiler

- [`pybind11`](https://github.com/pybind/pybind11)
- [`XRoboToolkit PC Service`](https://github.com/XR-Robotics/XRoboToolkit-PC-Service)

## Building the Project

[CMake](CMakeLists.txt) selects the native library and headers by platform. Check these directories if the Python loader cannot resolve a library or reports the wrong architecture.

| Host | Native library in this checkout | Header directory |
| --- | --- | --- |
| Ubuntu x86_64 | `lib/libPXREARobotSDK.so` | `include/` |
| Ubuntu ARM64 | `lib/aarch64/libPXREARobotSDK.so` | `include/aarch64/` |
| Windows x64 | `lib/PXREARobotSDK.lib` and `lib/PXREARobotSDK.dll` | `include/` |

The [Orin installer](setup_orin.sh) pulls the service’s `orin` branch. The [Windows installer](setup_windows.bat) copies the x64 SDK and attempts to place the DLL beside the installed extension. If import fails on Windows, verify the DLL is visible to the selected interpreter.

### Ubuntu 22.04 x86_64

Run from the root of this fork in a fresh environment. Use a different name if `xr-bindings` already exists.

```bash
conda create -n xr-bindings python=3.10
conda activate xr-bindings

mkdir -p tmp
cd tmp
git clone https://github.com/XR-Robotics/XRoboToolkit-PC-Service.git
cd XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK
bash build.sh
cd ../../../..

mkdir -p lib include/nlohmann
cp tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/PXREARobotSDK.h include/
cp -r tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/nlohmann/. include/nlohmann/
cp tmp/XRoboToolkit-PC-Service/RoboticsService/PXREARobotSDK/build/libPXREARobotSDK.so lib/

# Build the project
conda install -c conda-forge pybind11

python setup.py install
```

### Ubuntu 22.04 ARM64 (NVIDIA Orin)

Run this script in a fresh Conda environment. It replaces the installed SDK in that environment.

```bash
bash setup_orin.sh
```
### Windows

**Ensure pybind11 is installed before running the following command.**

```
setup_windows.bat
```

## Using the Python Bindings

If the diagnostics methods are missing, [check which build is loaded](#choose-a-binding-build).

The snippets below read the current cache. Allow time for callbacks to arrive after `init()` before interpreting initial values.

**1. Get Controller and Headset Poses**

```python
import xrobotoolkit_sdk as xrt

xrt.init()

left_pose = xrt.get_left_controller_pose()
right_pose = xrt.get_right_controller_pose()
headset_pose = xrt.get_headset_pose()

print(f"Left Controller Pose: {left_pose}")
print(f"Right Controller Pose: {right_pose}")
print(f"Headset Pose: {headset_pose}")

xrt.close()
```

**2. Get Controller Inputs (Triggers, Grips, Buttons, Axes)**

```python
import xrobotoolkit_sdk as xrt

xrt.init()

# Triggers and Grips
left_trigger = xrt.get_left_trigger()
right_grip = xrt.get_right_grip()
print(f"Left Trigger: {left_trigger}, Right Grip: {right_grip}")

# Buttons
a_button_pressed = xrt.get_A_button()
x_button_pressed = xrt.get_X_button()
print(f"A Button Pressed: {a_button_pressed}, X Button Pressed: {x_button_pressed}")

# Axes
left_axis = xrt.get_left_axis()
right_axis_click = xrt.get_right_axis_click()
print(f"Left Axis: {left_axis}, Right Axis Clicked: {right_axis_click}")

# Timestamp
timestamp = xrt.get_time_stamp_ns()
print(f"Current Timestamp (ns): {timestamp}")

xrt.close()
```

**3. Get hand tracking state**
```python
import xrobotoolkit_sdk as xrt

xrt.init()

# Left Hand State
left_hand_tracking_state = xrt.get_left_hand_tracking_state()
print(f"Left Hand State: {left_hand_tracking_state}")

# Left Hand isActive
left_hand_is_active = xrt.get_left_hand_is_active()
print(f"Left Hand isActive: {left_hand_is_active}")

# Right Hand State
right_hand_tracking_state = xrt.get_right_hand_tracking_state()
print(f"Right Hand State: {right_hand_tracking_state}")

# Right Hand isActive
right_hand_is_active = xrt.get_right_hand_is_active()
print(f"Right Hand isActive: {right_hand_is_active}")

xrt.close()
```

**4. Read full-body motion tracking with Full Body mode enabled in the Unity app**
```python
import xrobotoolkit_sdk as xrt

xrt.init()

# Check if body tracking data is available
if xrt.is_body_data_available():
    # Get body joint poses (24 joints, 7 values each: x,y,z,qx,qy,qz,qw)
    body_poses = xrt.get_body_joints_pose()
    print(f"Body joints pose data: {body_poses}")
    
    # Get body joint velocities (24 joints, 6 values each: vx,vy,vz,wx,wy,wz)
    body_velocities = xrt.get_body_joints_velocity()
    print(f"Body joints velocity data: {body_velocities}")
    
    # Get body joint accelerations (24 joints, 6 values each: ax,ay,az,wax,way,waz)
    body_accelerations = xrt.get_body_joints_acceleration()
    print(f"Body joints acceleration data: {body_accelerations}")
    
    # Get IMU timestamps for each joint
    imu_timestamps = xrt.get_body_joints_timestamp()
    print(f"IMU timestamps: {imu_timestamps}")
    
    # Get body data timestamp
    body_timestamp = xrt.get_body_timestamp_ns()
    print(f"Body data timestamp: {body_timestamp}")
    
    # Example: Get specific joint data (Head joint is index 15)
    head_pose = body_poses[15]  # Head joint
    x, y, z, qx, qy, qz, qw = head_pose
    print(f"Head pose: Position({x:.3f}, {y:.3f}, {z:.3f}) Rotation({qx:.3f}, {qy:.3f}, {qz:.3f}, {qw:.3f})")
else:
    print("Body tracking data not available. Make sure:")
    print("1. PICO headset is connected")
    print("2. Body tracking is enabled in the control panel")
    print("3. At least two Pico Swift devices are connected and calibrated")

xrt.close()
```

**Body Joint Indices (similar to SMPL, 24 joints total):**
- 0: Pelvis, 1: Left Hip, 2: Right Hip, 3: Spine1, 4: Left Knee, 5: Right Knee
- 6: Spine2, 7: Left Ankle, 8: Right Ankle, 9: Spine3, 10: Left Foot, 11: Right Foot
- 12: Neck, 13: Left Collar, 14: Right Collar, 15: Head, 16: Left Shoulder, 17: Right Shoulder
- 18: Left Elbow, 19: Right Elbow, 20: Left Wrist, 21: Right Wrist, 22: Left Hand, 23: Right Hand


## License

See the [license](LICENSE) for the terms of this project.
