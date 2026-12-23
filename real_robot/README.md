
## 回到示教起点的轨迹预览

`return_to_start` 只调用 MoveIt 的 GetMotionPlan 服务，不执行轨迹。打开 RViz 的
MotionPlanning 插件并将 Planned Path 的话题设为 `/display_planned_path`，再运行脚本。
需要已有的 MoveIt 规划场景和右臂状态广播器，避免重复启动硬件驱动。

```bash
cd ~/franka_ros2_ws
source install/setup.bash
ros2 service list | grep plan_kinematic_path
ros2 topic list -t | grep FrankaRobotState
ros2 run safe_mpc_franka return_to_start
```

默认使用双臂模型的 right_fr3_arm。仅在单臂模型确实对应右臂时使用
`--arm fr3`。有命名空间时可用 `--state-topic` 和 `--service` 指定实际名称。
默认读取安装包中的 pose/start_pose.yaml，可用 `--pose` 指定其他文件。

示教文件必须为同一右臂的原始 O_T_EE（frame_id 为 base），其参考系按右臂
link0 解释。保持示教时的工具配置，脚本用当前 F_T_EE 计算 link8 目标。
位置容差为 2 mm，姿态各轴容差为 0.01 rad。未保存示教关节角时，规划的肘部
构型可能不同。RViz 预览仅反映 MoveIt 当前模型和场景，不验证真实环境。
