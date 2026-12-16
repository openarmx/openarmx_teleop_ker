# openarmx_teleop_ker

[中文文档 / Chinese](README_CN.md)

**Version**: `V6.1`

This ROS 2 package teleoperates OpenArm robots with a KER exoskeleton. KER joint data are read through **USB** or low-latency **UDP/Wi‑Fi**, converted by a YAML mapping, and sent to robot controllers. The node source contains no robot-specific names or fixed joint count.

> ⚠️ **Safety notice:** use `use_fake_hardware:=true` while debugging a new configuration, keep the emergency stop available, set a sufficiently long `startup.ramp_sec`, and verify every joint direction and limit before enabling the motors.

## Features

- 🔌 USB and UDP/Wi‑Fi support (Wi‑Fi default port `19090`).
- 🧩 Robot adaptation through `schema_version: 2` YAML files.
- 🎛️ `forward_position`, `joint_trajectory`, and `gripper_action` outputs.
- 🛡️ Startup ramp, NaN/Inf checks, isolated-jump rejection, output limits, and `max_step` rate limiting.
- 📡 UDP keeps only the newest pose, avoiding TCP backlog and stale commands.

## Installation

Requirements: Ubuntu 22.04/24.04, ROS 2 Humble/Jazzy, Python 3, `numpy`, `PyYAML`, and `pyusb`.

```bash
cd ~/openarmx_ws
colcon build --packages-select openarmx_teleop_ker --symlink-install
source install/setup.bash
```

Install the USB backend if needed:

```bash
python3 -m pip install pyusb
```

Configure USB access for the current user (a reboot is required for the change to take effect):

```bash
sudo usermod -a -G dialout $USER
```

Also install the M5Stack/KER udev rule described by your firmware project, then reconnect the device. The current user must be able to access it without `sudo`.

## 1. Start a robot

Choose one of the following launch commands and keep it running in one terminal. Start the teleoperation node in another terminal.

<details open>
<summary>🤖 OpenArm 1.0</summary>

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=openarm_v1.0 \
  use_fake_hardware:=true \
  robot_controller:=forward_position_controller
```

Select its mapping with `robot:=openarm_1.0`. If controller joint names differ, copy `config/openarm_1.0.yaml` and edit the mapping.
</details>

<details>
<summary>🤖 OpenArm 2.0</summary>

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=openarm_v2.0 \
  use_fake_hardware:=true \
  robot_controller:=forward_position_controller
```

Select its mapping with `robot:=openarm_2.0`. Change `use_fake_hardware` to `false` only after the mapping has been verified.
</details>

<details>
<summary>🤖 OpenArmX V6.1</summary>

```bash
ros2 launch openarmx_bringup openarmx.bimanual.launch.py \
  control_mode:=mit \
  robot_controller:=forward_position_controller \
  use_fake_hardware:=true
```

Select its mapping with `robot:=openarmx`. The controller must accept the joint order and command dimensions specified in `config/openarmx.yaml`.
</details>

## 2. Connect the KER exoskeleton

### USB (default)

Connect the KER M5Stack and run:

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarm_2.0 connection:=usb
```

Set `robot:=openarm_1.0` or `robot:=openarmx` for the other configurations.

### UDP/Wi‑Fi

Connect the computer and KER to the same network:

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarmx connection:=wifi \
  wifi_host:=openarm-ker.local wifi_port:=19090
```

If mDNS is unavailable, enter the KER IPv4 address (which can be viewed on the host computer or the exoskeleton screen):

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarmx connection:=wifi wifi_host:=192.168.3.112
```

The node performs protocol negotiation, sends a heartbeat every second, rejects out-of-order frames, and receives only the newest frame. If no commands arrive, inspect the node log for transport or schema errors. Do not let two nodes use the same KER USB interface simultaneously.

## 3. Start with a custom configuration

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  config_file:=/absolute/path/my_robot.yaml connection:=usb
```

`config_file` takes precedence over `robot`; the `.yaml` suffix may be omitted from a `robot` name. The default publish rate is 500 Hz. Useful checks:

```bash
ros2 topic list | grep -E 'forward_position|joint_trajectory'
ros2 topic echo /left_forward_position_controller/commands
ros2 topic echo /joint_states
```

After adding a configuration, rebuild and run `source install/setup.bash` again.

## Adapting another robot

Copy [`config/demo.yaml`](config/demo.yaml), give it a new filename, and edit only YAML:

1. Keep `schema_version: 2` and describe the input packet (`source.unit`, field, and length).
2. Map every KER channel in packet order under `source_channels`.
3. Add one `outputs` entry per controller and list joints in the controller's exact order.
4. Set each joint's `input_range`, `output_range`, and units. Reverse a joint by swapping the two `output_range` values; do not add an `invert` parameter.
5. Use `output_unit: m` for linear grippers; use `gripper_action` when the controller provides a `GripperCommand` action.
6. Tune `startup.ramp_sec`, `filter`, `safety.max_step`, and final `min`/`max` limits.

Read the full references: [English configuration reference](CONFIGURATION.md) · [中文配置说明](配置文件说明_CN.md). After adding a file under `config/`, rebuild with `--symlink-install` and source the workspace again; validate in fake hardware first.

## Troubleshooting

- ⚠️ **Screen is blank:** USB voltage may be insufficient; try another USB port.
- ⚠️ **Controller update error:** check output type, topic/action, joint count, and order.
- ⚠️ **No data:** check USB permissions, Wi‑Fi address/port, and whether KER is in STREAM mode.
- ⚠️ **Wrong direction:** swap the two values in that joint's `output_range`.
- ⚠️ **Gripper does not move:** check trigger index, ranges, `output_unit`, and controller interface.
- ⚠️ **Startup jump:** increase `startup.ramp_sec` and confirm that `/joint_states` is publishing.
- ⚠️ **Jerky motion:** disable Hampel; prefer `jump_reject` and tune `safety.max_step` appropriately.

## 10. License

This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License (CC BY-NC-SA 4.0).

Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.

See the project LICENSE file or <http://creativecommons.org/licenses/by-nc-sa/4.0/>.

## 11. Authors

- **Wei Lindong** (魏林栋)
- **Zhao Tianhe** (赵天赫)
- Company: Chengdu Changshu Robot Co., Ltd. (成都长数机器人有限公司)
- Website: <https://openarmx.com/>

## 12. Version

**Current version:** `V6.1`

## 13. Contact

### Chengdu Changshu Robot Co., Ltd.

| Contact | Information |
|---------|-------------|
| Email | openarmrobot@gmail.com |
| Phone/WeChat | +86-17746530375 |
| Website | <https://openarmx.com/> |
| Address | No. 11 Xinye 8th Street, West District, Tianjin Economic-Technological Development Area, Huacheng Machinery Factory |
| Contact person | Mr. Wang |
