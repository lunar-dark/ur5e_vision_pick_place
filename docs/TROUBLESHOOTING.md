# 问题记录

1.轨迹规划成功但执行失败，提示 Time between points 0 and 1 is not strictly increasing, it is 0.000000 and 0.000000 respectively
> OMPL 规划器给所有轨迹点的时间都是0，换成其他规划器不出现该问题。这是由于 OMPL 无法获取外部传入的速度和加速度限制参数导致的。
> 解决方法参考 [moveit issues](https://github.com/moveit/moveit_task_constructor/issues/578#issuecomment-2276997444)
> 该函数设置参数为 true 时，会允许 ROS 2 节点自动声明从外部（如 YAML 配置文件、Launch 文件或命令行参数）传入的所有参数。未调用该函数或者设置为 false，导致节点不会自动声明外部传入的参数，忽略了从 yaml 文件里配置的机器人速度和加速度限制参数，进而导致无法计算出每个规划点所需要的到达时间

2.rviz2 中显示机械臂底座为红色
> 在设置机械臂位姿时，需要与其放置的桌面不能完全贴合（因为桌面是碰撞物体），可以留有 1mm 空间。

3.在规划过程中，机械臂或者夹爪总是与桌面或者方块碰撞
> 检查方块摆放位置是否合理，可以在 rviz2 中拖动机械臂到抓取位姿，然后进行规划执行，检查过程中是否存在碰撞或者奇异角。
> 对于方块的碰撞，需要检查在抓取过程中，需要设置机械臂末端执行器（tool0）与方块之间的距离，即 `grasp_frame_transform.translation().z()` 这个值，需要考虑夹爪和连接适配器的高度，如果设置过低会导致夹爪与方块或者桌面发生碰撞，进而导致规划失败。

4.规划失败，日志中显示 "Deviation in joint ur_robotiq_robotiq_85_left_inner_knuckle_joint: [0] != [0.000551956]"
> 夹爪在打开的过程中角度存在一定的波动，如果 urdf 中设置 open 值为 0，夹爪可能波动到负值，从而低于关节限位，导致规划失败。

5.规划失败，日志中显示 "[moveit.ompl_planning.model_based_planning_context]: Unable to solve the planning problem"
> 可是尝试调整 OMPL 碰撞检测的分辨率，避免检测粒度过粗导致与物体或者自身发生碰撞，但注意分辨率过高也会影响规划时间，建议调整为 0.01 或 0.005

6.在使用 moveit setup assistant 导入现有的 urdf 文件时，urdf 中不需要包含 gazebo 相关属性
> urdf 中不应包含 gazebo 相关属性，因为 moveit setup assistant 会自动生成。

7.在使用 moveit setup assistant 导入现有的 urdf 文件时，urdf 中不需要包含 ros2_control 相关属性
> urdf 中不应包含 ros2_control 相关属性，因为 moveit setup assistant 会自动生成。ur_macro.xacro 可以设置参数 generate_ros2_control_tag 为 false 来屏蔽 ros2_control 相关属性。

8.moveit setup assistant 生成的默认 ros2_controllers.yaml 不包含 command_interfaces 和 state_interfaces 值
> 需要手动添加 command_interfaces 和 state_interfaces 配置。

9.moveit setup assistant 配置机械臂后没有生成 ompl 配置文件
> 可以参考[该文章](https://blog.csdn.net/2402_86267761/article/details/146000089)的方法手动创建 ompl 文件。

10.RViz 警告 "Detected jump back in time. Clearing TF buffer"
> 启动后 RViz 和 TF buffer 持续打印：
> ```
> [rviz2] [WARN] [tf2_buffer]: Detected jump back in time. Clearing TF buffer.
> [rviz2] [WARN] [rviz2]: Detected jump back in time. Resetting RViz.
> ```
> 导致 RViz 中机器人模型不断重置、TF 树不稳定。原因是 Gazebo 仿真时间与部分节点使用的系统时间不同步。常见原因有：
> 1. 之前启动的 `parameter_bridge /clock` 进程残留，仍在向 `/clock` 话题发送旧的时钟消息。
> 2. 部分节点（如 `camera_bridge`、`object_detector`）未设置 `use_sim_time: True`，使用系统时间戳导致与模拟时钟冲突。
> 解决方法：先杀掉所有残留的 clock bridge 进程（`pkill -f "parameter_bridge /clock"`），然后检查所有仿真相关节点是否都设置了 `use_sim_time: True`。
