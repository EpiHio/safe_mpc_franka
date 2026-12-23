# 右臂返回示教起点

[下次实验用的分终端操作清单](../launch/RETURN_TO_START.md)

目标是同一右臂在 `pose/start_pose.yaml` 中保存的 EE 位姿。规划仅移动右臂。
目标不指定肘部构型。文件中的 `base` 按右臂 link0 解释，保持示教时工具配置不变。
用实时 F_T_EE 把 EE 目标换算法兰 link8 目标，规划容差为 2 mm 和各轴 0.01 rad。

## 先核对运行环境

每个终端从工作区根目录加载 `source install/setup.bash`。先检查现有进程和话题。

```bash
ros2 node list | grep move_group
ros2 topic list -t | grep -E 'joint_states|FrankaRobotState'
```

已经启动单臂 MoveIt 时，仅用 `ros2 run safe_mpc_franka return_to_start --arm fr3`
做单臂预览。不要叠加另一个根命名空间的 MoveIt 或重复启动驱动。
切换到实验室已验证的双臂驱动环境后，确保两臂与夹爪分别发布实测状态。
不使用关节状态模拟器、零值或历史录包代替真机状态。

| 输入 | 默认话题 | 更改方式 |
|---|---|---|
| 左臂 | /left_fr3/franka/joint_states | 启动参数 left_fr3 |
| 右臂 | /right_fr3/franka/joint_states | 启动参数 right_fr3 |
| 左夹爪 | /left_fr3_gripper/joint_states | 启动参数 left_fr3_gripper |
| 右夹爪 | /right_fr3_gripper/joint_states | 启动参数 right_fr3_gripper |
| 右臂 FrankaRobotState | /right_fr3/franka_robot_state_broadcaster/robot_state | 复位参数 --state-topic |

## 双臂模型预览

在只有驱动、尚未启动全局 move_group 和全局 robot_state_publisher 时，终端一运行

```bash
ros2 launch safe_mpc_franka mr1000_return.launch.py
```

此文件不连接硬件。它加载底盘、两臂、两套 Franka Hand 和 MoveIt，
仅在此规划模型内固定四个车轮于 URDF 零角，保留碰撞网格，要求底盘静止。
统一 URDF/SRDF 名称，移除与底盘固定安装冲突的单臂虚拟根关节。
按实际话题传入参数，例如 `left_fr3_gripper:=/left_fr3/franka_gripper/joint_states`。
不得将同名、无法区分来源的左右夹爪数据用于复位。
`return_states.py` 要求 14 个臂关节和 4 个手指关节均有实测值，
样本年龄不超过 300 ms，各路时间差不超过 150 ms。缺项时停止发布。

终端二检查输出并启动 RViz，终端三运行最后一行。

```bash
ros2 topic echo /return_joint_states --once
bash src/safe_mpc_franka/scripts/preview_rviz.sh
ros2 run safe_mpc_franka return_to_start
```

按需用 `--pose` 指定其他示教文件。RViz 的轨迹话题是 `/display_planned_path`。
规划时间参数使用 0.1 的速度和加速度缩放。检查全身各轨迹点及目标约束，
不自动修复碰撞起点。逐点检查不等于连续碰撞检测。
规划场景沿用 MR1000 的碰撞几何及 SRDF 忽略对，不自动建模杯子、人员、线缆或周围设施。
没有深度传感器插件时不会自动生成障碍物地图。

## 可选执行接口

默认禁用。现场已完成一次右臂运动，但该次未通过重复回位验收。真机使用前由现场人员确认侧装受支持、
重力方向和工具负载正确、空夹爪、周围净空、底盘和左臂静止、急停可用。
先核对实际控制器和机型的速度与加速度限制，禁止并行运行其他运动指令源。
本机测试中 MoveIt 缺省关节加速度为 1 rad/s²，不能当作设备标定数据。

只有在独立验证后，才在启动上述规划环境时明确传入 `allow_execution:=true`。
这会向 ROS 图开放 MoveIt 的执行功能，其他客户端也可能请求运动。
MoveIt 仅配置 `/right_fr3/right_fr3_arm_controller/follow_joint_trajectory`。
复位客户端另需 `--execute` 和交互式确认。每次调用重新规划，先检查**本次**预览，
回车取消。确认后复查模型、轨迹、关节漂移和工具偏移，提交同一条预览轨迹。
执行中状态丢失、左臂或手指移动、超时会请求取消。取消请求不能保证物理停机，
通信失败、进程异常或未收到执行回执时须立即按现场安全流程处理。
完成后报告实测 EE 误差，超过 5 mm 或 0.02 rad 报错且不自动重试。

离线测试可运行 `python3 src/safe_mpc_franka/real_robot/test_return_to_start.py`。

## 本机验证限制

在 ROS 2 Humble 的隔离测试中，模拟实测输入可完成 MoveIt 规划和轨迹发布。
关闭启动器时出现过 move_group 在释放控制器插件时崩溃（退出码 -11）。
如出现异常退出，先按现场流程确认设备静止并排查。不要依赖关闭节点来停机。

## 重复回到同一起点

在上述双臂规划环境中，运行 `ros2 run safe_mpc_franka return_to_start --repeatable`
预览。默认使用包内的 `pose/right_start.yaml`，与 `pose/start_pose.yaml` 配套。
本工作区通过 `--symlink-install` 将这两个文件链接到源码目录。原先在
`~/.ros/safe_mpc_franka/` 下的副本仅作备份。默认参考文件缺失时程序会报错。
起点或法兰工具变换不匹配时拒绝复用。

仅在需要另建参考时，用 `--reference` 指定新的可写文件路径。路径不存在时，
首次按示教末端位姿求解，预览不写文件。首次执行通过验收后保存实测七关节角，
后续使用该参考时继续显式指定同一路径。已有文件不会覆盖。

程序每次重新规划，在终点同时核对关节与末端约束。执行后按五次测量检查
位置误差 ≤ 2 mm、姿态角误差 ≤ 0.01 rad、各关节速度 ≤ 0.005 rad/s，
有记录时还检查各关节角误差 ≤ 0.001 rad。这些是软件验收阈值，实际重复性须实测。

## 没有双臂状态发布者时

若只有规划环境运行，/return_joint_states 会显示一个发布者，但没有上游数据时不会发消息。
可用 `ros2 topic info /right_fr3/franka_robot_state_broadcaster/robot_state` 检查真实发布者数量。

`mr1000_state_drivers.launch.py` 是可选的双臂硬件状态入口，使用当前实验室左右 IP 和独立夹爪命名空间。
它会连接两台真实机械臂和夹爪，启动控制器管理器及状态广播器，夹爪驱动也会提供操作接口。
不启动手臂运动控制器，不发送夹爪动作。仅用于现场已确认侧装和负载配置、无重复驱动时的预览。
使用现有驱动时不要重复启动。运行前可用 `ros2 launch safe_mpc_franka mr1000_state_drivers.launch.py --show-args` 仅查看配置。
