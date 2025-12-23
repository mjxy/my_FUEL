# 自动探索类文档
## 概述
`AutoExploration` 是一个继承自 `flightBase` 的**自主探索类**，它订阅规划指令并发布用于轨迹跟踪的目标状态。

## 架构
### 继承关系
```
flightBase（基类）
    ↓
AutoExploration（派生类）
```

## 话题
### 订阅话题
- `/mavros/state`（`mavros_msgs::State` 类型）—— 飞行控制器状态
- `/planning/pos_cmd`（`quadrotor_msgs::PositionCommand` 类型）—— 来自规划器的目标位姿
- `/move_base_simple/goal`（`geometry_msgs::PoseStamped` 类型）—— 来自RViz的手动触发指令
- `/mavros/local_position/odom`（`nav_msgs::Odometry` 类型）—— 飞行控制器里程计数据

### 发布话题
- `/autonomous_flight/target_state`（`tracking_controller::Target` 类型）—— 提供给跟踪控制器的目标状态

## 参数
### 配置文件：`auto_exploration.yaml`

| 参数名称 | 类型 | 默认值 | 描述 |
|----------|------|--------|------|
| `takeoff_height` | 双精度浮点型 | 1.0 | 起飞高度（单位：米） |
| `desired_velocity` | 双精度浮点型 | 0.5 | 期望速度（单位：米/秒） |
| `desired_acceleration` | 双精度浮点型 | 2.0 | 期望加速度（单位：米/秒²） |
| `desired_angular_velocity` | 双精度浮点型 | 0.5 | 期望角速度（单位：弧度/秒） |
| `trajectory_info_save_path` | 字符串 | ~/rosbag_exploration_info | 轨迹数据的保存路径 |
| `initial_scan` | 布尔型 | true | 是否在初始化阶段执行360°扫描 |

## 工作流程
自主探索流程遵循以下步骤：

### 1.  参数确认
```
按下回车键确认参数，或按下Ctrl+C终止程序
```

### 2.  起飞
- 无人机起飞至配置的 `takeoff_height` 高度
- 等待确认指令

### 3.  ROS数据包录制
- 创建用于存储轨迹数据的目录
- 开始录制以下数据：
  - 相机图像
  - 里程计数据
  - 规划指令
  - 目标状态

### 4.  初始化探索（`initExplore` 函数）
- 清空局部地图
- 执行初始化360°扫描（若功能开启）：
  - 旋转至-90°（按下回车键确认）
  - 旋转至-180°（按下回车键确认）
  - 旋转至90°（按下回车键确认）
  - 旋转至0°（完成扫描）

### 5.  启动规划
```
按下回车键启动规划
```

### 6.  自主执行
- 注册回调函数
- 启动轨迹执行定时器
- 等待来自 `/planning/pos_cmd` 话题的规划指令

## 回调函数
### `twistCB`（位姿指令回调函数）
- **触发条件**：接收到来自规划器的 `quadrotor_msgs::PositionCommand` 类型消息
- **执行动作**：更新内部指令状态
- **触发频率**：消息到达时触发

### `trajExeCB`（轨迹执行回调函数）
- **触发条件**：100Hz定时器触发（周期0.01秒）
- **执行动作**：
  - 从指令中提取位置、速度、加速度信息
  - 转换为 `tracking_controller::Target` 数据格式
  - 发布目标状态
- **触发频率**：100Hz

## 核心方法
### `makeTargetFromPVA`
该方法将位置、速度、加速度和偏航角数据，转换为 `tracking_controller::Target` 类型的消息。

**参数**：
- `pos`：位置向量（`Eigen::Vector3d` 类型）
- `vel`：速度向量（`Eigen::Vector3d` 类型）
- `acc`：加速度向量（`Eigen::Vector3d` 类型）
- `yaw`：偏航角（双精度浮点型）

**返回值**：`tracking_controller::Target` 类型的消息

### `initExplore`
初始化探索流程，执行以下操作：
1.  清空局部地图
2.  执行360°初始化扫描（若功能开启）

### `clearLocalMap`
地图清空功能的占位方法，需根据实际的地图管理器接口实现具体逻辑。

## 使用方法
### 启动节点
```bash
roslaunch exploration_manager auto_exploration.launch
```

### 手动启动
```bash
rosrun exploration_manager auto_exploration_node
```

### 加载自定义参数启动
```bash
roslaunch exploration_manager auto_exploration.launch \
  desired_velocity:=0.8 \
  initial_scan:=false
```

## 集成示例
### 与FUEL规划器集成
```xml
<launch>
  <!-- FUEL 规划器 -->
  <include file="$(find plan_manage)/launch/fuel_planner.launch"/>
  
  <!-- 自动探索模块 -->
  <include file="$(find exploration_manager)/launch/auto_exploration.launch"/>
  
  <!-- 跟踪控制器 -->
  <include file="$(find tracking_controller)/launch/controller.launch"/>
</launch>
```

## 类扩展方法
### 添加地图接口
如需与自定义地图管理器集成，可按以下方式实现：
```cpp
void AutoExploration::clearLocalMap(){
    // 示例实现代码
    if (this->map_){
        this->map_->clearLocalMap();
        cout << "[AutoExploration]: 局部地图已清空。" << endl;
    }
}
```

### 添加自定义回调函数
```cpp
// 在头文件中声明
ros::Timer customTimer_;
void customCB(const ros::TimerEvent&);

// 在registerCallback()函数中注册
this->customTimer_ = this->nh_.createTimer(
    ros::Duration(0.1), &AutoExploration::customCB, this);
```

## 故障排查
### 未接收到规划指令
- 检查规划器是否正常运行：执行命令 `rostopic echo /planning/pos_cmd`
- 检查启动文件中的话题重映射配置

### 无人机无法起飞
- 检查MAVROS连接状态：执行命令 `rostopic echo /mavros/state`
- 确认**自主模式（OFFBOARD）**已启用
- 检查无人机解锁状态

### 数据录制异常
- 验证保存路径是否存在：执行命令 `ls ~/rosbag_exploration_info`
- 检查磁盘剩余空间
- 确认已安装rosbag功能包

## 依赖项
- ROS（已验证支持Melodic/Noetic版本）
- MAVROS
- quadrotor_msgs
- tracking_controller
- Eigen3

## 注意事项
- 该类目前未实现地图清空功能（`clearLocalMap` 为占位方法）
- 期望速度/加速度参数已加载，但未在轨迹执行中实际生效
- 轨迹执行逻辑直接转发来自规划器的指令
- 继承自 `flightBase` 类的所有方法均可直接调用（如起飞、停机、姿态调整等）
