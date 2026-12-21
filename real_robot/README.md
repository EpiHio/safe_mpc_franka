# Franka 右臂 Safe MPC 的 ROS 2 节点

控制和学习分别运行，默认只输出预览。复用本包 scripts 下的
right_arm_state_reader.py 和 mobile_pouring_mpc.py。两个节点都要使用相同的
real_robot.yaml。solver_repo 默认指向 ~/Safe-MPC-Alignment。
Python 需能同时导入 ROS 2 消息、rclpy、NumPy、SciPy、CasADi、MuJoCo、
CVXPY 和 Matplotlib。MuJoCo 是上游模型导入时的依赖，不启动仿真。
需要支持 positive_barrier_slack 的 ocsolver_v4。

## 构建和预览

在已加载 ROS 2 的终端执行

```bash
cd ~/franka_ros2_ws
colcon build --packages-select safe_mpc_franka --symlink-install
source install/setup.bash
ros2 run safe_mpc_franka learner_realworld --ros-args --params-file "$PWD/src/safe_mpc_franka/real_robot/real_robot.yaml"
```

另一个已加载 ROS 2 的终端执行

```bash
cd ~/franka_ros2_ws
source install/setup.bash
ros2 run safe_mpc_franka arm_ctrl_realworld --ros-args --params-file "$PWD/src/safe_mpc_franka/real_robot/real_robot.yaml"
```

检查 ros2 topic echo /velocity_preview 和 ros2 topic echo /theta。
没有新纠正时学习节点重复发布当前参数。单独启动控制节点时初始权重全为 1。
ros2 topic info -v /human_correction 可检查发布端。相对话题名可用
--ros-args -r human_correction:=/实际话题 重映射。更改消息类型需要另写适配器。

## 数据约定

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| /franka_robot_state_broadcaster/current_pose | geometry_msgs/msg/PoseStamped | 基座系末端位姿，传感器 QoS，时间戳与节点共用时钟 |
| /franka_robot_state_broadcaster/measured_joint_states | sensor_msgs/msg/JointState | 沿用读数节点的订阅，末端 MPC 不依赖关节数据 |
| human_correction | std_msgs/msg/Float64MultiArray | 每次纠正一条，前 16 个数为当时的 T_base_ee 按列展开，后 6 个数为基座系末端纠正 [vx,vy,vz,wx,wy,wz] |
| theta | std_msgs/msg/Float64MultiArray | 20 个权重，先姿态再高度，10 Hz 并在更新后立即发布 |
| target_x | std_msgs/msg/Float64MultiArray | MPC 系目标 [x,y,z,qw,qx,qy,qz]，仅供观察，两个节点从同一配置读取固定目标 |
| velocity_preview 或 velocity_command | std_msgs/msg/Float64MultiArray | 基座系末端速度 [vx,vy,vz,wx,wy,wz]，单位 m/s、rad/s |

纠正端需使用可靠 QoS，位姿和纠正要在采集时配对。Learner 将纠正转换到 MPC
系工具点，只保留 10 倍的 z 分量和绕 x 的旋转，调用 Cutter 和 MVE。
每次成功更新写入 log_dir 下用户和试验目录。默认 15 次后停止更新并继续发布。
重新启动学习节点会重置权重和累计约束。

## 坐标与输出边界

T_mpc_tool = T_mpc_base T_base_ee T_ee_tool。配置中的位姿均为米和 wxyz。
当前 YAML 仅用于离线验证。侧装变换后再绕竖直轴转 90°，任务系
(x, y, z) 增量对应右臂基座系 (z, -y, x)。起点映射到 (0.22, -0.5, 0.48)。
虚拟工具原点仍在 EE，假设示教起点为直立姿态，目标保持该姿态并使用终点位置。
这不包含杯口偏移或独立的重力方向测量。两节点必须使用相同配置。

重新示教后更新包内 pose/start_pose.yaml 和 pose/end_pose.yaml，在工作区运行
`python3 src/safe_mpc_franka/real_robot/calibrate_task.py`，核对并复制打印的四项到
共享参数。该脚本仅读文件。rbf_x_center 取任务 X 中点，rbf_x_half 暂用原半宽 0.15 m。
当前示教数据和全 1 权重下，静止起点预测的 g 为正，起点求解反向，中点和终点
冷启动达到迭代上限。请保持 publish_commands 为 false，先验证约束模型及初始权重。

限幅按比例缩放整个
六维输出，学习仍使用限幅前的 MPC 预测，实际执行轨迹可能有偏差。

publish_commands 默认为 false。仅在明确填写 base_frame 且启用该参数时才改发
velocity_command。包内没有驱动接收器或人类纠正采集器。接入硬件前须核对
驱动消息、单位、坐标系、工作空间和独立超时停机机制。50 Hz 是定时器目标，
求解会阻塞当前节点，超时、坐标系不符或求解失败时控制回调发零速度。
停进程、通信丢失或求解阻塞时无法保证零速度送达。示例速度上限未经真机验证。

## 离线测试

无需 ROS 图。使用能导入上游依赖的 Python，在工作区根目录执行

```bash
python3 src/safe_mpc_franka/real_robot/test_real_mpc.py
```
