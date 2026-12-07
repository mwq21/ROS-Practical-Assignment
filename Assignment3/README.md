# 作业 3 机械臂末端画圆

在 Gazebo Harmonic 中驱动 AgileX 官方 PiPER-L 六轴机械臂。实验场景关闭重力，验证末端运动学跟踪。末端装有保持张开的 AgileX 官方夹爪，以两指尖之间的 `gripper_tcp` 为末端，默认在水平面用 24 个仿真秒逆时针画一整圈，圆心为 (0.350, 0.010, 0.430) m，半径为 0.050 m。RViz 显示官方网格和从 Gazebo 关节反馈重建的末端轨迹。[模型来源与设计记录](../docs/assignment3-circle.md)

## 正式运行

使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、RViz、NumPy 和 SciPy。官方 URDF、网格及 MIT 许可证随作业保存在 `models/agx_arm_urdf/`，运行时无需编译或下载模型。缺少依赖时可安装：

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-robot-state-publisher python3-numpy python3-scipy
```

终端 1 启动仿真和 RViz。需要同时打开 Gazebo 图形窗口时，在命令末尾加 `gazebo_gui:=true`。

```bash
cd /home/qmw/ROS-Practical-Assignment/Assignment3
source /opt/ros/jazzy/setup.bash
ros2 launch ./circle.launch.py
```

先开始录制 RViz 窗口，再在终端 2 启动轨迹。

```bash
cd /home/qmw/ROS-Practical-Assignment/Assignment3
source /opt/ros/jazzy/setup.bash
python3 circle.py --output-dir results
```

RViz 中灰线是规划圆，绿线是反馈轨迹，橙点是夹爪末端，蓝点是当前目标。保留从到达起点、进度经过 180° 到 360° 后稳定在起点的画面。终端出现 `Saved results` 后停止录屏，再按 Ctrl+C 退出轨迹节点。节点在退出前会保留完整轨迹，便于截图。

- `results/trajectory.csv` 记录仿真时间、路点角度、关节反馈、参考末端和反馈末端坐标。
- `results/summary.json` 给出采样数、反馈扫角、径向误差、高度偏差、跟踪误差、稳定后的终点误差和闭合误差。

## 报告和视频

在 [作业 3 报告](作业3_ROS机械臂仿真报告.docx) 中填写班级、学号、姓名，替换三张图的占位文字，再把 `summary.json` 的整圈结果填入第三节。三张图分别选到达起点、约半圈和完整一圈的 RViz 画面。可直接截屏，也可从录制视频中抽帧，例如 `ffmpeg -ss 00:00:16 -i results/作业3.mp4 -frames:v 1 results/图2.png`，时间按实际画面调整。插入模板表格时建议图片宽度不超过 14 cm。

将录屏保存为 `results/recording.webm`，或者把以下输入文件名改为实际录屏文件名。作业要求视频少于 3 分钟且小于 20 MB。

```bash
ffmpeg -i results/recording.webm -vf 'scale=-2:720' -r 30 -an \
  -c:v libx264 -pix_fmt yuv420p -b:v 750k -maxrate 800k -bufsize 1600k \
  -movflags +faststart results/作业3.mp4
ffprobe -v error -show_entries format=duration,size -of default=noprint_wrappers=1 results/作业3.mp4
```

## 最小复查

在 `Assignment3` 下运行 `python3 circle.py --check`，检查 361 个整圈路点的数值逆解、关节限位和插值误差。载入 Jazzy 后运行 `gz sdf -k arm.sdf` 检查仿真世界。若只需联调，先启动 `ros2 launch ./circle.launch.py rviz:=false`，再在另一个终端运行短弧，避免覆盖正式输出。

```bash
python3 circle.py --sweep-deg 35 --duration 4 --exit-on-complete --output-dir /tmp/arm-circle-smoke
```
