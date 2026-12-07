# 作业 3 PiPER-L 末端画圆设计

## 模型来源

采用 AgileX 官方 PiPER-L 六轴机械臂及其平行夹爪。保留官方的 URDF、夹爪 Xacro、相应的 DAE 和 STL 网格以及 MIT 许可证。模型文件逐个与上游 Git tree `680fa925cd00db7e2628563d2edc5540963045de` 的 blob 哈希核对。[官方带夹爪的 PiPER-L 模型](https://github.com/agilexrobotics/agx_arm_urdf/blob/680fa925cd00db7e2628563d2edc5540963045de/piper_l/urdf/piper_l_with_gripper_description.xacro) · [上游文件清单](https://api.github.com/repos/agilexrobotics/agx_arm_urdf/git/trees/680fa925cd00db7e2628563d2edc5540963045de?recursive=1) · [MIT 许可证](../Assignment3/models/agx_arm_urdf/LICENSE)

`piper_model.py` 在加载时将 URDF 的资源 URI 指向随作业保存的同一批网格，并给 Gazebo 版本附加控制器和状态发布插件。机械臂沿用 URDF 的世界固定关节，保留原始几何、关节、限位和惯性参数。夹爪保持 60 mm 的张开指令量，两指按官方 mimic 关系各移动 30 mm。Gazebo 提高了环境光和地面亮度并补充侧光，RViz 改为浅色背景。蓝色目标点、橙色反馈点及轨迹线由作业节点发布。

## 轨迹和逆运动学

坐标系为 `base_link`，控制点 `gripper_tcp` 位于两指尖之间，沿法兰 `link6` 的 +z 方向偏移 142.5 mm。该距离由官方 Xacro 中基座偏移 4.5 mm 和指尖所在平面 138 mm 相加得到。参考位置为 `(0.350 + 0.050 cos θ, 0.010 + 0.050 sin θ, 0.430)` m，起点是 `(0.400, 0.010, 0.430)` m，默认在 24 个仿真秒内令 θ 从 0 增至 2π。以关节角 `(0, 1.3, -1.2, 0.2, 0.6, 0)` rad 对应的夹爪姿态作为固定参考姿态。

正运动学按 URDF 的关节原点平移、RPY 旋转及转轴逐节累乘。SciPy 有界最小二乘同时最小化位置差和姿态旋转向量，姿态分量的权重为 0.2 m/rad。每隔约 1° 求一个路点，上一路点的解用作下一点初值。程序检查首尾逆解属于同一分支，并在路点间对各关节线性插值，限制目标速度不超过 0.8 rad/s。

## 执行和测量

ROS 将六个关节位置指令通过 `ros_gz_bridge` 发给 Gazebo。Gazebo 的 JointPositionController 使用速度指令模式跟踪目标角度，并由 JointStatePublisher 回传关节状态。ROS 节点用反馈消息的仿真时间以约 50 Hz 采样，依次执行起点定位、画圆和终点驻留。起点与终点分别要求末端位置误差在 2 mm 内连续保持 0.25 个仿真秒。RViz 的 RobotModel 使用同一反馈驱动 TF。

在默认重力下试跑时，第 2、3 轴的反馈停在零位限位。作业场景因此关闭重力，两轴可从零位到达起点，实验范围是末端运动学跟踪。

运动阶段的 CSV 保留参考点、反馈关节角和通过正运动学计算的反馈末端位置。径向误差为平面内半径偏差的绝对值，高度偏差为 z 与设定值之差的绝对值。跟踪误差比较同一仿真时刻的参考点和反馈点。反馈扫角是将平面圆心角解包后的累积变化，闭合误差是起笔时与收笔稳定后的末端距离。

## 验证

- `python3 Assignment3/circle.py --check`，默认 361 个圆周路点，计入路点间中点的最大位置误差约 0.0027 mm，默认轨迹的最大关节命令速度约 0.124 rad/s。
- 加载 Jazzy 后运行 `gz sdf -k Assignment3/arm.sdf` 验证仿真世界。
- 带夹爪的 PiPER-L 在 Gazebo 中完成了 35°、4 个仿真秒的短弧联调。运动阶段采得 202 点，反馈扫角约 35.00°，径向误差 RMSE 约 0.0012 mm，时间对齐的跟踪误差 RMSE 约 0.152 mm。终点的 TF 平移 (0.391, 0.039, 0.430) m 与目标相符。可按 README 的短弧命令复查。
- 正式整圈运行按 [运行与录屏说明](../Assignment3/README.md) 执行，以反馈 CSV 和 `summary.json` 作为位置跟踪与闭合的依据。

Gazebo 接口见 [关节位置控制器](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointPositionController.html) 和 [ROS 2 互操作教程](https://gazebosim.org/docs/harmonic/ros2_interop/)。
