# ROS 2 MW Navigation

基于 ROS 2、Nav2 和 Gazebo 的 TurtleBot3 字母路线导航项目。机器人依次经过 10 个路点，绘制姓名缩写 `MW`。

## 环境

- Ubuntu 24.04
- ROS 2 Jazzy
- Nav2
- Gazebo Sim 8

## 运行

终端 1：

```bash
cd /home/qmw/ros2_hw2
source /opt/ros/jazzy/setup.bash

ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=False use_rviz:=True \
  x_pose:=-5.0 y_pose:=-2.5 yaw:=1.5708 \
  world:=$PWD/arena/mw_arena.sdf.xacro \
  map:=$PWD/arena/mw_arena.yaml \
  rviz_config_file:=$PWD/arena/mw_nav.rviz
```

终端 2：

```bash
cd /home/qmw/ros2_hw2
source /opt/ros/jazzy/setup.bash
python3 name_route.py run
```

成功后终端输出：

```text
Navigation completed: SUCCESS
```

## 项目结构

```text
arena/                  地图、Gazebo world 和 RViz 配置
name_route.py           路点导航程序
mw_points.json          MW 路点
actual_trajectory.json  实际轨迹
video/                  演示视频
```

## 其他命令

```bash
python3 name_route.py preview
python3 name_route.py record
```

## License

仅用于课程学习与交流。
