# MR1000 右臂回到实验起点

适用环境为本机 ROS 2 Humble、已编译的 safe_mpc_franka、双臂和两只夹爪在线。只让右臂回位。已运行的部分跳过，不重复启动驱动或 MoveIt。若驱动、执行模式 MoveIt、RViz 都还开着，直接从第 5 步检查。

**现场准备**　按实验室流程完成开机和 FCI 准备，确认侧装重力配置、工具及负载与标定一致。保持空夹爪、底盘和左臂静止，停止 MPC 和其他运动指令源。清空运动范围，确保急停可用。RViz 可能没有显示桌面、杯子和线缆。

每个新终端先运行以下两行。保留各个启动窗口。

```bash
cd ~/franka_ros2_ws
source install/setup.bash
```

## 1．终端 A 启动双臂和夹爪驱动

```bash
ros2 launch safe_mpc_franka mr1000_state_drivers.launch.py
```

默认左臂 192.168.60.60，右臂 192.168.61.61。若现场已运行相同驱动，跳过。

## 2．终端 B 检查并启动右臂轨迹控制器

```bash
ros2 control list_controllers -c /right_fr3/controller_manager
```

两个状态广播器均应为 active。按 right_fr3_arm_controller 的状态操作。若其他运动控制器正在运行，先停下排查。

- **active**　跳到第 3 步。
- **未列出**　先加载，再按 inactive 处理。

```bash
ros2 run controller_manager spawner right_fr3_arm_controller -c /right_fr3/controller_manager --inactive
```

- **inactive**　确认现场准备完成再激活。此时力矩控制器会接管右臂。

```bash
ros2 control set_controller_state right_fr3_arm_controller active -c /right_fr3/controller_manager
ros2 control list_controllers -c /right_fr3/controller_manager
```

确认右臂控制器为 active，右臂静止且无异常。

## 3．终端 C 启动允许执行的 MoveIt

```bash
ros2 launch safe_mpc_franka mr1000_return.launch.py allow_execution:=true
```

无需另开单臂 MoveIt。若已有预览模式，在无运动任务、设备静止时先结束旧的 mr1000_return.launch.py，确认旧 /move_group 已退出。保留驱动。若只想预览，可跳过第 2 步，省略 allow_execution:=true，并仅执行第 5 步的预览命令。

## 4．终端 D 打开 RViz

等待 MoveIt 就绪后运行以下命令。保持窗口打开。

```bash
bash src/safe_mpc_franka/scripts/preview_rviz.sh
```

## 5．回到终端 B 检查并预览

```bash
ros2 node list | grep '^/move_group$'
ros2 param get /move_group allow_trajectory_execution
ros2 control list_controllers -c /right_fr3/controller_manager
ros2 action info /right_fr3/right_fr3_arm_controller/follow_joint_trajectory
ros2 topic echo /return_joint_states --once
```

实机执行前应只有一个 /move_group，执行开关为 True，右臂轨迹控制器为 active，Action servers 为 1，能收到双臂和夹爪共 18 个关节的状态。缺项时先检查对应启动窗口。

```bash
ros2 run safe_mpc_franka return_to_start --repeatable
```

这一步只预览。检查 RViz 中 /display_planned_path 的整段轨迹，特别是肘部、夹爪和左臂间距。看到 First return 表示按示教末端位姿求解，肘部构型可能变化。看到 Using saved right-arm joints 才表示已读取七关节参考。

## 6．终端 B 实机回位

```bash
ros2 run safe_mpc_franka return_to_start --repeatable --execute
```

程序会重新规划。检查这一次的新轨迹与实际环境，确认安全才在提示处输入 `RETURN RIGHT` 并回车。直接回车取消。运动中异常按现场安全流程停机，不依赖 Ctrl+C 或关闭窗口。

## 7．确认起点是否保存

```bash
ls -l src/safe_mpc_franka/pose/right_start.yaml
readlink -f "$(ros2 pkg prefix --share safe_mpc_franka)/pose/right_start.yaml"
```

- 默认使用项目中的 `pose/right_start.yaml`，请配套保留 `pose/start_pose.yaml`。
- 后续仍用 `--repeatable`，查看 `Using saved right-arm joints` 和结束时的 `Maximum joint error`。固定的是目标构型，每次路径仍会重新规划。
- 若出现 `Outside repeatability tolerance`，记录误差并检查标定、工具与跟踪情况。不要连续重试或直接放宽阈值。验收失败不会改写已有参考文件。
- 原示教点的首次回位未通过姿态验收。随后实验者确认以实测快照 `right_joints_1798014524402451435.yaml` 为新起点，已同步保存七关节参考、末端位姿和 MPC 标定。下次预览应显示 `Using saved right-arm joints`。若看到 `First return`，先检查参考文件路径。新起点的真机重复性仍需实测。完整验收条件见 [README](../real_robot/README.md#重复回到同一起点)。

实验结束后先确认动作已结束、机械臂静止，再按实验室流程退出控制和关机。若要切换到 MPC，先核对控制器切换流程，避免两个控制器同时接管右臂。
