# MR1000 右臂 MPC 速度预览

目标是用右臂实测位姿计算速度、验证学习节点发布初始权重。全程保留 `publish_commands: false`。回位是独立的真机运动步骤。只检查数据时不需要 MoveIt、RViz 或激活轨迹控制器。

## 1．准备和驱动

按实验室流程开机并准备 FCI，确认侧装、工具、负载与标定一致，空夹爪，底盘和左臂静止，工作区净空，急停可用。停止其他运动任务。每个新终端先运行

```bash
cd ~/franka_ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

终端 A 保持运行。已有同一套驱动时跳过。

```bash
ros2 launch safe_mpc_franka mr1000_state_drivers.launch.py
```

终端 B 检查右臂数据。应持续收到新时间戳，位姿属于右臂基座系，关节名从 right_fr3_joint1 到 right_fr3_joint7。没有数据先查驱动和命名空间。

```bash
ros2 topic echo /right_fr3/franka_robot_state_broadcaster/current_pose --once --qos-reliability best_effort
ros2 topic echo /right_fr3/franka_robot_state_broadcaster/measured_joint_states --once --qos-reliability best_effort
```

## 2．按需回位

要对照标准起点且右臂尚未到位时，按 [回位清单第 2 至 7 步](RETURN_TO_START.md) 操作。单独打开回位所需窗口，不要重复启动驱动。确认读取了 pose/right_start.yaml，检查本次 RViz 路径，执行后检查 EE error 和 Maximum joint error。验收失败时保留日志，先排查。仅测试当前姿态可跳过回位，此时速度会与起点示例不同。

## 3．准备 MPC 环境

终端 C 和 D 都先执行第 1 步的环境命令，再分别执行下面的命令。当前可用环境在临时目录，重启或清理后可能消失。若已有可用的持久环境，请用其激活脚本替换第一行。激活或导入失败时先恢复依赖。

```bash
source /tmp/mpc_repair.1rarnXQV/env/bin/activate
export PYTHONPATH="$HOME/Safe-MPC-Alignment:$PYTHONPATH"
python3 -c 'import rclpy, casadi, Envs.robot_arm, Solvers.MVEsolver; print(casadi.__version__)'
grep -E 'pose_topic|joint_state_topic|publish_commands' "$HOME/franka_ros2_ws/src/safe_mpc_franka/real_robot/real_robot.yaml"
```

确认两个输入均以 /right_fr3/ 开头且 publish_commands 为 false。终端 B 用 `ros2 node list` 排除重复节点，检查 `ros2 topic info /velocity_command` 无发布者（话题不存在也正常）。

## 4．终端 C 启动学习节点

```bash
ros2 run safe_mpc_franka learner_realworld --ros-args --params-file "$HOME/franka_ros2_ws/src/safe_mpc_franka/real_robot/real_robot.yaml"
```

## 5．终端 D 启动预览

```bash
ros2 run safe_mpc_franka arm_ctrl_realworld --ros-args --params-file "$HOME/franka_ros2_ws/src/safe_mpc_franka/real_robot/real_robot.yaml" -p publish_commands:=false
```

确认日志显示 Output=velocity_preview，两个节点打印的 target_mpc 相同。持续出现 Waiting for fresh pose 或 MPC failed 时停止预览并检查输入和求解器。异常时程序可能持续发零值，频率正常也不能证明求解成功。

## 6．终端 B 验证

```bash
ros2 param get /arm_ctrl_realworld publish_commands
ros2 topic echo /theta --once
ros2 topic echo /target_x --once
ros2 topic echo /velocity_preview --once
ros2 topic info /velocity_command
```

初始 theta 为 20 个 1，未输入纠正时保持不变。目标前三项约为 [-0.203118, -0.514803, 0.513714]。预览前三项是右臂基座系线速度（m/s），后三项为角速度（rad/s）。两组三维向量的模长分别不超过 0.05 和 0.2。使用当前文件和全 1 权重时，标准起点离线首帧约为 [0.003320, 0.000336, 0.049889, -0.000012, 0, -0.043215]。实测位姿和求解历史会影响数值，此例只供对照。

逐条运行，每条观察数秒后按 Ctrl+C 结束该频率检查。

```bash
ros2 topic hz /theta
ros2 topic hz /velocity_preview
```

theta 约 10 Hz，控制定时器为 50 Hz，实际速度输出还受位姿更新和求解耗时影响。记录两项实测频率和异常日志。

## 7．结束

依次在 D、C 按 Ctrl+C 退出预览和学习节点。确认无运动任务后按实验室流程关闭已开的 RViz、MoveIt、驱动和设备。关闭终端不能代替急停。预览阶段不发纠正，学习日志可能尚未生成。速度执行接口、失联停机和纠正采集仍需独立验证，不要将本次预览结果直接用于驱动真机。
