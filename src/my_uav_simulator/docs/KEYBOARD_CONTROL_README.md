# PX4 Keyboard Control for UAV Simulator

## 概述 (Overview)

这是一个用于PX4无人机仿真的键盘控制ROS节点。该节点可以自动切换到OFFBOARD模式并解锁（arm）无人机，然后通过键盘进行实时控制。

This is a keyboard control ROS node for PX4-based UAV simulation. The node automatically switches to OFFBOARD mode, arms the drone, and provides real-time keyboard control.

## 功能特性 (Features)

- ✅ **自动模式切换**: 自动切换到OFFBOARD模式
- ✅ **自动解锁**: 自动arm无人机
- ✅ **实时键盘控制**: 通过键盘实时控制无人机运动
- ✅ **多种控制模式**: 支持位置控制和速度控制
- ✅ **紧急停止**: 按Q键可以无阻塞强制关闭节点
- ✅ **安全悬停**: 支持一键悬停和返回初始点

## 安装 (Installation)

### 1. 编译工作空间

```bash
cd ~/UAVsim
catkin_make
source devel/setup.bash
```

### 2. 确保脚本可执行

```bash
chmod +x src/CERLAB-UAV-Autonomy/uav_simulator/scripts/keyboard_control_px4.py
```

## 使用方法 (Usage)

### 启动仿真环境

首先启动PX4仿真环境：

```bash
roslaunch uav_simulator px4_start.launch
```

### 启动键盘控制节点

在新的终端中启动键盘控制节点：

```bash
roslaunch uav_simulator keyboard_control_px4.launch
```

或者使用自定义参数：

```bash
roslaunch uav_simulator keyboard_control_px4.launch cruise_height:=3.0 cruise_speed:=0.8
```

## 键盘控制说明 (Keyboard Controls)

### 飞行控制 (Flight Controls)

| 按键 | 功能 | 说明 |
|------|------|------|
| **Z** | 起飞 (Takeoff) | 起飞到巡航高度 |
| **X** | 降落/下降 (Land/Descend) | 切换到自动降落模式 |
| **V** | 悬停 (Hover) | 停止所有运动，保持当前位置 |
| **C** | 返回初始点 (Return Home) | 返回到初始巡航点 |

### 运动控制 (Movement Controls)

| 按键 | 功能 | 说明 |
|------|------|------|
| **W** | 上升 (Ascend) | 增加高度 |
| **S** | 下降 (Descend) | 降低高度 |
| **A** | 左旋转 (Yaw Left) | 逆时针旋转 |
| **D** | 右旋转 (Yaw Right) | 顺时针旋转 |
| **I** | 前进 (Forward) | 向前移动 |
| **K** | 后退 (Backward) | 向后移动 |
| **J** | 左移 (Move Left) | 向左平移 |
| **L** | 右移 (Move Right) | 向右平移 |
| **空格** | 停止 (Stop) | 停止所有运动 |

### 紧急控制 (Emergency Control)

| 按键 | 功能 | 说明 |
|------|------|------|
| **Q** | 紧急停止并退出 (Emergency Stop & Exit) | 立即悬停并关闭节点 |

## 参数配置 (Parameters)

可以通过launch文件或命令行参数调整以下参数：

| 参数名 | 默认值 | 单位 | 说明 |
|--------|--------|------|------|
| `cruise_height` | 2.0 | 米 (m) | 巡航高度 |
| `cruise_speed` | 0.5 | 米/秒 (m/s) | 巡航速度（前后左右移动） |
| `yaw_rate` | 0.5 | 弧度/秒 (rad/s) | 旋转角速度 |
| `altitude_rate` | 0.3 | 米/秒 (m/s) | 垂直速度（上升下降） |

### 示例：自定义参数启动

```bash
roslaunch uav_simulator keyboard_control_px4.launch \
    cruise_height:=3.0 \
    cruise_speed:=0.8 \
    yaw_rate:=0.7 \
    altitude_rate:=0.5
```

## 工作原理 (How It Works)

### 1. 初始化阶段
- 连接到MAVROS
- 等待FCU（飞控）连接
- 记录初始位置

### 2. 模式切换
- 发送初始设定点（2秒）
- 切换到OFFBOARD模式
- 解锁（arm）无人机

### 3. 控制循环
- 读取键盘输入（非阻塞）
- 根据按键更新控制命令
- 发布位置或速度命令到MAVROS
- 20Hz控制频率

### 4. 退出处理
- 按Q键触发退出
- 发送悬停命令
- 恢复终端设置
- 安全关闭节点

## 控制模式 (Control Modes)

节点支持两种控制模式，会根据操作自动切换：

### 位置控制模式 (Position Control)
- 用于：起飞、返回初始点
- 发布到：`/mavros/setpoint_position/local`
- 特点：精确定位，适合定点飞行

### 速度控制模式 (Velocity Control)
- 用于：实时键盘控制（WASD、IJKL等）
- 发布到：`/mavros/setpoint_velocity/cmd_vel`
- 特点：响应快速，适合手动控制

## 安全特性 (Safety Features)

1. **自动衰减**: 松开按键后，速度会自动衰减到零（0.9衰减系数）
2. **紧急停止**: Q键可以立即悬停并退出
3. **悬停保护**: V键或空格键可以立即停止所有运动
4. **初始点记录**: 自动记录起始位置，可一键返回

## 故障排除 (Troubleshooting)

### 问题1: 节点无法启动
**解决方案**:
```bash
# 检查MAVROS是否运行
rostopic list | grep mavros

# 确保脚本有执行权限
chmod +x src/CERLAB-UAV-Autonomy/uav_simulator/scripts/keyboard_control_px4.py
```

### 问题2: 无法切换到OFFBOARD模式
**解决方案**:
- 确保PX4仿真环境已启动
- 检查MAVROS连接状态
- 查看节点日志：`rosnode info keyboard_control_px4`

### 问题3: 键盘输入无响应
**解决方案**:
- 确保终端窗口处于焦点状态
- 检查是否有其他程序占用键盘输入
- 尝试重启节点

### 问题4: 无人机不响应控制命令
**解决方案**:
```bash
# 检查话题是否正常发布
rostopic echo /mavros/setpoint_velocity/cmd_vel

# 检查无人机状态
rostopic echo /mavros/state
```

## 技术细节 (Technical Details)

### ROS话题 (ROS Topics)

**订阅 (Subscribed)**:
- `/mavros/state` (mavros_msgs/State) - 无人机状态
- `/mavros/local_position/pose` (geometry_msgs/PoseStamped) - 当前位置

**发布 (Published)**:
- `/mavros/setpoint_position/local` (geometry_msgs/PoseStamped) - 位置命令
- `/mavros/setpoint_velocity/cmd_vel` (geometry_msgs/TwistStamped) - 速度命令

### ROS服务 (ROS Services)

**使用的服务**:
- `/mavros/cmd/arming` (mavros_msgs/CommandBool) - 解锁/上锁
- `/mavros/set_mode` (mavros_msgs/SetMode) - 模式切换

### 依赖项 (Dependencies)

- ROS (Melodic/Noetic)
- MAVROS
- PX4 Autopilot
- Python 3
- geometry_msgs
- mavros_msgs

## 开发者信息 (Developer Information)

### 文件结构
```
uav_simulator/
├── scripts/
│   └── keyboard_control_px4.py          # 主控制节点
├── launch/
│   └── keyboard_control_px4.launch      # 启动文件
└── KEYBOARD_CONTROL_README.md           # 本文档
```

### 扩展开发

如果需要添加新的控制功能，可以在 `process_keyboard_input()` 方法中添加新的按键处理逻辑：

```python
elif key == 'n' or key == 'N':
    # 添加你的自定义功能
    rospy.loginfo("Custom function")
    # ... 你的代码
```

## 许可证 (License)

MIT License - 详见 LICENSE 文件

## 联系方式 (Contact)

如有问题或建议，请联系项目维护者。

---

**注意**: 请在安全的环境中测试，确保周围没有障碍物和人员。

**Note**: Please test in a safe environment, ensuring there are no obstacles or people nearby.
