# openarmx_teleop_ker

[English](README.md) | 简体中文

**版本**：`V6.1`

这是一个使用 KER 外骨骼遥操 OpenArm 机器人的 ROS 2 软件包。KER 关节数据可通过 **USB** 或低延迟 **UDP/Wi‑Fi** 读取，经 YAML 映射后发送给机器人控制器。节点源码不包含特定机器人名称或固定关节数量。

> ⚠️ **安全须知：** 调试新配置时请使用 `use_fake_hardware:=true`，保持急停可用，设置较长的 `startup.ramp_sec`，并在上电前逐关节确认方向和限位。

## 功能

- 🔌 支持 USB 与 UDP/Wi‑Fi（Wi‑Fi 默认端口 `19090`）。
- 🧩 通过 `schema_version: 2` YAML 配置适配不同机器人。
- 🎛️ 支持 `forward_position`、`joint_trajectory`、`gripper_action`。
- 🛡️ 支持缓启动、NaN/Inf 检查、孤立跳变拒绝、输出限位和 `max_step` 限速。
- 📡 UDP 只保留最新姿态，避免 TCP 队列造成延迟和过期命令。

## 安装

需要 Ubuntu 22.04/24.04、ROS 2 Humble/Jazzy、Python 3、`numpy`、`PyYAML` 和 `pyusb`：

```bash
cd ~/openarmx_ws
colcon build --packages-select openarmx_teleop_ker --symlink-install
source install/setup.bash
```

若尚未安装 USB 后端：

```bash
python3 -m pip install pyusb
```

配置USB接口
```bash
# 配置当前用户，配置完毕后需重启才能生效
sudo usermod -a -G dialout $USER  
```

请按 KER/M5 固件项目说明配置 USB udev 规则，使当前用户无需 `sudo` 即可访问设备。

## 1. 启动机器人

以下三个启动命令任选其一，在另一个终端启动遥操节点。

<details open>
<summary>🤖 OpenArm 1.0</summary>

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=openarm_v1.0 \
  use_fake_hardware:=true \
  robot_controller:=forward_position_controller
```

使用 `robot:=openarm_1.0` 选择对应配置。
如果控制器关节名与配置不同，请复制 `config/openarm_1.0.yaml` 后修改配置。
</details>

<details>
<summary>🤖 OpenArm 2.0</summary>

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  arm_type:=openarm_v2.0 \
  use_fake_hardware:=true \
  robot_controller:=forward_position_controller
```

使用 `robot:=openarm_2.0` 选择对应配置。确认映射无误后，才可将 `use_fake_hardware` 改为 `false`。
</details>

<details>
<summary>🤖 OpenArmX V6.1</summary>

```bash
ros2 launch openarmx_bringup openarmx.bimanual.launch.py \
  control_mode:=mit \
  robot_controller:=forward_position_controller \
  use_fake_hardware:=true
```

使用 `robot:=openarmx` 选择对应配置。
控制器必须接受 `config/openarmx.yaml` 中规定的关节顺序和命令维度。
</details>

## 2. 连接 KER 外骨骼

### USB（默认）

连接 KER M5Stack 后执行：

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarm_2.0 connection:=usb
```

将 `robot` 改为 `openarm_1.0` 或 `openarmx` 即可使用对应配置。

### UDP/Wi‑Fi

让电脑和 KER 接入同一网络：

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarmx connection:=wifi \
  wifi_host:=openarm-ker.local wifi_port:=19090
```

如果 mDNS 不可用，直接填写 KER 的 IPv4 地址：

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  robot:=openarmx connection:=wifi wifi_host:=192.168.3.112
```
IP 可从上位机或外骨骼屏幕上查看。
节点会自动完成协议协商、每秒心跳、乱序帧丢弃和最新帧接收。
如果没有命令到达，请查看节点日志中的传输或 schema 错误。不要让两个节点同时占用同一个 KER USB 接口。

## 3. 使用自定义配置启动

```bash
ros2 launch openarmx_teleop_ker teleop_ker.launch.py \
  config_file:=/absolute/path/my_robot.yaml connection:=usb
```

`config_file` 优先于 `robot`，默认发布频率为 500 Hz。可用以下命令检查：

```bash
ros2 topic list | grep -E 'forward_position|joint_trajectory'
ros2 topic echo /left_forward_position_controller/commands
ros2 topic echo /joint_states
```

`robot` 名称可以省略 `.yaml` 后缀。新增配置后需重新构建并再次执行 `source install/setup.bash`。

## 适配其他机器人

复制 [`config/demo.yaml`](config/demo.yaml)，给它一个新的文件名，并且只修改 YAML：

1. 保持 `schema_version: 2`，描述输入数据包（`source.unit`、字段名和长度）。
2. 按 KER 数据包的实际顺序，在 `source_channels` 中为每个通道建立映射。
3. 为每个控制器添加一个 `outputs`，并严格按照控制器要求的顺序列出关节。
4. 为每个关节设置 `input_range`、`output_range` 和单位；需要反向时交换 `output_range` 两端，不要添加 `invert` 参数。
5. 线性夹爪使用 `output_unit: m`；控制器提供 `GripperCommand` action 时使用 `gripper_action`。
6. 调整 `startup.ramp_sec`、`filter`、`safety.max_step` 以及最终 `min`/`max` 限位。

完整协议说明：[英文配置说明](CONFIGURATION.md) · [中文配置说明](配置文件说明_CN.md)。新增 `config/` 文件后，使用 `--symlink-install` 重新构建并重新 source；先在 fake hardware 下验证。

## 故障排查

- ⚠️ 屏幕不亮：USB电压不够尝试换其他 USB 接口。
- ⚠️ 控制器 update error：检查输出类型、话题/action、关节数量和顺序。
- ⚠️ 无数据：检查 USB 权限、Wi‑Fi 地址/端口及 KER 是否处于 STREAM。
- ⚠️ 方向错误：交换该关节 `output_range` 两个值。
- ⚠️ 夹爪不动：检查 trigger 索引、范围、`output_unit` 和控制器接口。
- ⚠️ 启动跳动：增大 `startup.ramp_sec` 并确认 `/joint_states` 已发布。
- ⚠️ 卡顿：关闭 Hampel，优先使用 `jump_reject` 和合理的 `safety.max_step`。

## 10. 许可证

本作品采用知识共享 署名-非商业性使用-相同方式共享 4.0 国际许可协议（CC BY-NC-SA 4.0）进行许可。

版权所有 (c) 2026 成都长数机器人有限公司 (Chengdu Changshu Robot Co., Ltd.)

详情请参阅项目 LICENSE 文件或访问：<http://creativecommons.org/licenses/by-nc-sa/4.0/>

## 11. 作者

- **Wei Lindong** (魏林栋)
- **Zhao Tianhe** (赵天赫)
- 公司：Chengdu Changshu Robot Co., Ltd. (成都长数机器人有限公司)
- 网站：<https://openarmx.com/>

## 12. 版本

**当前版本**：`V6.1`

## 13. 联系我们

### 成都长数机器人有限公司

**Chengdu Changshu Robotics Co., Ltd.**

| 联系方式 | 信息 |
|---------|------|
| 邮箱 | openarmrobot@gmail.com |
| 电话/微信 | +86-17746530375 |
| 官网 | <https://openarmx.com/> |
| 地址 | 天津经济技术开发区西区新业八街11号华诚机械厂 |
| 联系人 | 王先生 |