#!/usr/bin/env python3
"""ROS 2 Jazzy / Nav2 homework: record, display and navigate an M-W route.

Record:  python3 name_route.py record
Preview: python3 name_route.py preview
Run:     python3 name_route.py run

Route points are captured from RViz's "Publish Point" tool in map frame.
"""

import json
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

ROUTE_FILE = Path(__file__).with_name('mw_points.json')
TRAJECTORY_FILE = Path(__file__).with_name('actual_trajectory.json')
NUM_POINTS = 10  # M1-M5 + W1-W5
STUDENT_LABEL = 'QMW'
# Keep this synchronized with x_pose/y_pose/yaw in the launch command. Starting
# directly at M1 avoids recording a non-letter approach path before the M.
INITIAL_POSE = (-5.0, -2.5, math.pi / 2)


def load_route():
    if not ROUTE_FILE.exists():
        return []
    data = json.loads(ROUTE_FILE.read_text(encoding='utf-8'))
    return [(float(x), float(y)) for x, y in data]


def save_route(points):
    ROUTE_FILE.write_text(json.dumps(points, ensure_ascii=False, indent=2), encoding='utf-8')


def xyz(x, y, z=0.06):
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


def waypoint_label(index):
    return f'M{index + 1}' if index < 5 else f'W{index - 4}'


class RouteDisplay(Node):
    def __init__(self, points=None, recording=False, background_spin=False):
        super().__init__('mw_homework_route')
        self.points = list(points or [])
        self.actual = []
        self.recording = recording
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(MarkerArray, '/mw_route/markers', qos)
        self.create_timer(0.5, self.publish_route)
        self.tf_buffer = Buffer()
        if background_spin:
            # Sampling in the executor thread prevents gaps while BasicNavigator spins
            # its own node waiting for action feedback.
            self.create_timer(0.1, self.sample_robot_pose)
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=background_spin)
        if recording:
            self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)

    def stop_background_spin(self):
        if hasattr(self.tf_listener, 'executor'):
            self.tf_listener.executor.shutdown()
            self.tf_listener.dedicated_listener_thread.join(timeout=2.0)

    def on_click(self, msg):
        if msg.header.frame_id != 'map':
            self.get_logger().warn('请先把 RViz Fixed Frame 设置为 map。')
            return
        if len(self.points) >= NUM_POINTS:
            return
        x, y = round(msg.point.x, 3), round(msg.point.y, 3)
        self.points.append((x, y))
        save_route(self.points)
        print(f'  已保存 {waypoint_label(len(self.points) - 1)}: ({x:.3f}, {y:.3f})', flush=True)
        self.publish_route()
        if len(self.points) == NUM_POINTS:
            print('\n10 个点收集完成！按 Ctrl+C 退出，然后运行 preview 或 run。', flush=True)

    def marker(self, kind, number, style, color, width=0.08):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = kind
        m.id = number
        m.type = style
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.scale.y = width
        m.scale.z = width
        m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
        return m

    def publish_route(self):
        array = MarkerArray()
        delete = Marker()
        delete.action = Marker.DELETEALL
        array.markers.append(delete)

        # Blue: M, orange: W, gray: transfer between letters.
        for name, subset, color in (
            ('M', self.points[:5], (0.1, 0.4, 1.0)),
            ('W', self.points[5:10], (1.0, 0.45, 0.08)),
        ):
            if len(subset) >= 2:
                line = self.marker(name, 0, Marker.LINE_STRIP, color, width=0.065)
                line.points = [xyz(x, y) for x, y in subset]
                array.markers.append(line)

        if len(self.points) >= 6:
            transfer = self.marker('transfer', 0, Marker.LINE_STRIP, (0.6, 0.6, 0.6), 0.045)
            transfer.points = [xyz(*self.points[4]), xyz(*self.points[5])]
            array.markers.append(transfer)

        for idx, (x, y) in enumerate(self.points):
            dot = self.marker('waypoint', idx, Marker.SPHERE, (0.15, 0.9, 0.25), 0.12)
            dot.pose.position = xyz(x, y)
            array.markers.append(dot)
            label = self.marker('labels', idx, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), 0.12)
            label.pose.position = xyz(x, y, 0.25)
            label.scale.z = 0.20
            label.text = waypoint_label(idx)
            array.markers.append(label)

        if self.points:
            for text, index, no in [('START', 0, 0), ('END', len(self.points) - 1, 1)]:
                tag = self.marker('endpoints', no, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 0.0), 0.12)
                tag.pose.position = xyz(*self.points[index], z=0.52)
                tag.scale.z = 0.24
                tag.text = text
                array.markers.append(tag)

        if len(self.actual) >= 2:
            trail = self.marker('actual_trajectory', 0, Marker.LINE_STRIP, (0.0, 1.0, 0.9), 0.045)
            trail.points = [xyz(x, y, 0.10) for x, y in self.actual]
            array.markers.append(trail)
        # SIGINT invalidates the ROS context before the background listener
        # thread is joined.  Ignore that one expected shutdown race so a
        # finished classroom demo exits without an alarming traceback.
        try:
            self.publisher.publish(array)
        except RCLError:
            if rclpy.ok():
                raise

    def sample_robot_pose(self):
        for base_frame in ('base_footprint', 'base_link'):
            try:
                tf = self.tf_buffer.lookup_transform('map', base_frame, Time())
                x, y = tf.transform.translation.x, tf.transform.translation.y
                if not self.actual or math.hypot(x-self.actual[-1][0], y-self.actual[-1][1]) >= 0.045:
                    self.actual.append((round(x, 3), round(y, 3)))
                return True
            except TransformException:
                continue
        return False


def make_initial_pose(nav):
    x, y, yaw = INITIAL_POSE
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def make_goals(nav, points):
    goals = []
    for i, (x, y) in enumerate(points):
        # Heading follows the next stroke; last heading follows the preceding stroke.
        other = points[i+1] if i < len(points)-1 else points[i-1]
        yaw = math.atan2(other[1]-y, other[0]-x) if i < len(points)-1 else math.atan2(y-other[1], x-other[0])
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = nav.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        goals.append(pose)
    return goals


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ('record', 'preview', 'run'):
        print('用法: python3 name_route.py {record|preview|run}')
        return 2
    mode = sys.argv[1]
    rclpy.init()
    display = None
    nav = None
    try:
        if mode == 'record':
            if ROUTE_FILE.exists():
                print('已有的 mw_points.json 将从第一个新点击开始被替换。')
            display = RouteDisplay(recording=True)
            print('RViz -> Publish Point；按 M1~M5、W1~W5 的顺序点击 10 个安全位置。')
            print('每点自动写入 mw_points.json；Ctrl+C 结束录制。')
            rclpy.spin(display)
        elif mode == 'preview':
            points = load_route()
            if not points:
                print('没有路点，请先运行 record。')
                return 2
            display = RouteDisplay(points)
            print(f'预览 {len(points)} 个点。RViz -> Add -> MarkerArray，话题 /mw_route/markers。')
            print('确认路点均在白色可通行区域，且远离黑色墙壁/圆柱；Ctrl+C 退出。')
            rclpy.spin(display)
        else:
            points = load_route()
            if len(points) != NUM_POINTS:
                print(f'需要 10 个点，当前只有 {len(points)} 个；请先 record。')
                return 2
            display = RouteDisplay(points, background_spin=True)
            nav = BasicNavigator()
            print(f'Student: {STUDENT_LABEL}', flush=True)
            print('自动设置仿真初始位姿 M1 (-5.0, -2.5, 1.57)，等待 Localization 和 Navigation active。')
            nav.setInitialPose(make_initial_pose(nav))
            nav.waitUntilNav2Active()
            print('Nav2 navigation: active')
            print('检查 map -> base_footprint/base_link 的定位 TF ...')
            valid_pose = False
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline and not valid_pose:
                valid_pose = display.sample_robot_pose()
                time.sleep(0.1)
            if not valid_pose:
                print('没有 map -> 机器人 的 TF。请在 RViz 使用 2D Pose Estimate 初始化实际位置后重试。')
                return 2
            goals = make_goals(nav, points)
            print('MW Navigation started: 共 10 个路点。', flush=True)
            completed = True
            for idx, goal in enumerate(goals):
                reached = False
                for attempt in (1, 2):
                    suffix = '' if attempt == 1 else '（重试）'
                    print(
                        f'前往路点 {idx + 1}/10 ({waypoint_label(idx)}){suffix}',
                        flush=True)
                    if not nav.goToPose(goal):
                        print('导航 Action 请求被拒绝。')
                        continue
                    while not nav.isTaskComplete():
                        pass
                    if nav.getResult() == TaskResult.SUCCEEDED:
                        reached = True
                        break
                    if attempt == 1:
                        print(f'{waypoint_label(idx)} 首次未到达，清理代价地图后重试。')
                        nav.clearAllCostmaps()
                        time.sleep(1.0)
                if not reached:
                    completed = False
                    print(f'Navigation FAILED：{waypoint_label(idx)} 两次均未到达。')
                    break
            time.sleep(0.5)
            display.sample_robot_pose()
            TRAJECTORY_FILE.write_text(json.dumps(display.actual, indent=2), encoding='utf-8')
            if completed:
                print(f'Student: {STUDENT_LABEL}', flush=True)
                print('Navigation completed: SUCCESS（所有路点成功）', flush=True)
            print('轨迹已保存 actual_trajectory.json。保持本终端运行方便 RViz 截图，Ctrl+C 结束。')
            while rclpy.ok():
                time.sleep(0.25)
    except KeyboardInterrupt:
        print('\n已停止。')
        if nav is not None and not nav.isTaskComplete():
            nav.cancelTask()
    finally:
        if display is not None:
            display.stop_background_spin()
        if nav is not None:
            nav.destroyNode()
        if display is not None:
            display.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
