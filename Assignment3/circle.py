"""Send a planar circle to Gazebo and record the measured end-effector path."""

import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np

from piper_model import BASE, JOINTS, TCP, TOPIC, Piper

CX, CY, Z, RADIUS = 0.35, 0.01, 0.43, 0.05
IK_SEED = (0.0, 1.3, -1.2, 0.2, 0.6, 0.0)
PERIOD = 0.02
POSITION_TOLERANCE = 0.002


def circle_point(theta):
    return CX + RADIUS * math.cos(theta), CY + RADIUS * math.sin(theta), Z


def save_results(output_dir, samples, final_tip, duration, sweep):
    output_dir.mkdir(parents=True, exist_ok=True)
    with (output_dir / "trajectory.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([
            "t_sim_s", "theta_rad", *(f"q{i}_rad" for i in range(1, len(JOINTS) + 1)),
            "ref_x_m", "ref_y_m", "ref_z_m", "tip_x_m", "tip_y_m", "tip_z_m",
        ])
        writer.writerows(samples)

    measured = [row[-3:] for row in samples]
    radial_errors = [abs(math.hypot(x - CX, y - CY) - RADIUS) for x, y, _ in measured]
    tracking_errors = [math.dist(row[-6:-3], tip) for row, tip in zip(samples, measured)]
    angles = [math.atan2(y - CY, x - CX) for x, y, _ in measured]
    actual_sweep = sum(math.remainder(b - a, math.tau) for a, b in zip(angles, angles[1:]))
    summary = {
        "robot": "AgileX PiPER-L",
        "tool_frame": TCP,
        "target_sweep_deg": math.degrees(sweep),
        "target_duration_sim_s": duration,
        "sample_count": len(samples),
        "actual_sweep_during_motion_deg": math.degrees(actual_sweep),
        "radial_rmse_mm": 1000 * math.sqrt(sum(e * e for e in radial_errors) / len(samples)),
        "radial_max_mm": 1000 * max(radial_errors),
        "height_max_mm": 1000 * max(abs(p[2] - Z) for p in measured),
        "tracking_rmse_mm": 1000 * math.sqrt(sum(e * e for e in tracking_errors) / len(samples)),
        "settled_endpoint_error_mm": 1000 * math.dist(final_tip, circle_point(sweep)),
    }
    if math.isclose(sweep, math.tau):
        summary["closure_error_mm"] = 1000 * math.dist(measured[0], final_tip)
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)


def run(args, model, sweep, angles, waypoints):
    import rclpy
    from geometry_msgs.msg import Point
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from visualization_msgs.msg import Marker, MarkerArray

    class Circle(Node):
        def __init__(self):
            super().__init__("arm_circle")
            self.sweep = sweep
            self.joint_curves = waypoints.T
            self.reference = [circle_point(self.sweep * i / 180) for i in range(181)]
            self.commands = [
                self.create_publisher(Float64, f"{TOPIC}/{joint}/command", 10)
                for joint in JOINTS
            ]
            marker_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.markers = self.create_publisher(MarkerArray, f"{TOPIC}/markers", marker_qos)
            self.create_subscription(
                JointState, f"{TOPIC}/joint_states", self.on_state, qos_profile_sensor_data,
            )
            self.last_feedback = time.monotonic()
            self.last_step = None
            self.phase = "approach"
            self.phase_start = None
            self.near_since = None
            self.samples = []
            self.trace = []
            self.done = False
            self.goal = None
            self.get_logger().info("Waiting for Gazebo joint feedback and command bridge.")

        def send(self, target):
            for publisher, value in zip(self.commands, target):
                publisher.publish(Float64(data=value))

        def draw(self, tip, goal, progress):
            def marker(index, kind, points, size, color, height_offset=0.0):
                value = Marker()
                value.header.frame_id = BASE
                value.ns = "circle"
                value.id = index
                value.type = kind
                value.pose.orientation.w = 1.0
                value.scale.x = value.scale.y = value.scale.z = size
                value.color.r, value.color.g, value.color.b, value.color.a = color
                value.points = [Point(x=x, y=y, z=z + height_offset) for x, y, z in points]
                return value

            label = marker(7, Marker.TEXT_VIEW_FACING, [], 0.027, (0.13, 0.19, 0.27, 1.0))
            label.pose.position = Point(x=0.26, y=-0.16, z=Z + 0.015)
            label.text = f"Command   {progress:05.1f} / {args.sweep_deg:g} deg"
            self.markers.publish(MarkerArray(markers=[
                marker(0, Marker.LINE_STRIP, self.reference, 0.004, (0.47, 0.52, 0.58, 1.0)),
                marker(1, Marker.LINE_STRIP, self.trace, 0.006, (0.01, 0.53, 0.31, 1.0), 0.002),
                marker(5, Marker.SPHERE_LIST, [tip], 0.017, (1.0, 0.57, 0.06, 1.0)),
                marker(6, Marker.SPHERE_LIST, [goal], 0.010, (0.07, 0.32, 0.79, 1.0)),
                label,
            ]))

        def on_state(self, msg):
            if self.done:
                return
            positions = dict(zip(msg.name, msg.position))
            if any(name not in positions for name in JOINTS):
                return
            joints = tuple(positions[name] for name in JOINTS)
            if not all(math.isfinite(q) for q in joints):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.last_step is not None and stamp < self.last_step - PERIOD:
                raise RuntimeError("Gazebo simulation time reset during execution")
            if self.last_step is not None and stamp - self.last_step < PERIOD - 1e-8:
                return
            if any(pub.get_subscription_count() == 0 for pub in self.commands):
                return
            self.last_feedback = time.monotonic()
            delta = PERIOD if self.last_step is None else stamp - self.last_step
            self.last_step = stamp
            if self.phase_start is None:
                self.phase_start = stamp
            tip, _ = model.forward(joints)
            elapsed = stamp - self.phase_start

            theta = 0.0
            if self.phase == "approach":
                start = circle_point(0)
                goal_joints = tuple(waypoints[0])
                previous = joints if self.goal is None else self.goal
                step = 0.65 * min(delta, 0.1)
                self.goal = tuple(
                    target if abs(target - q) <= step else q + math.copysign(step, target - q)
                    for q, target in zip(previous, goal_joints)
                )
                self.send(self.goal)
                if self.settled(stamp, tip, start) and self.goal == goal_joints:
                    self.phase, self.phase_start, self.near_since = "trace", stamp, None
                    self.add_sample(0.0, 0.0, joints, start, tip)
                    self.get_logger().info("At start. Drawing the trajectory.")
                elif elapsed > 15.0:
                    detail = ", ".join(f"{actual:.3f}/{goal:.3f}" for actual, goal in zip(joints, goal_joints))
                    raise RuntimeError(
                        f"Failed to settle at the start within 15 simulated seconds "
                        f"(tip error {math.dist(tip, start) * 1000:.1f} mm; actual/target rad {detail})"
                    )
            elif self.phase == "trace":
                theta = self.sweep * min(1.0, elapsed / args.duration)
                target = circle_point(theta)
                self.send(tuple(np.interp(theta, angles, curve) for curve in self.joint_curves))
                self.add_sample(elapsed, theta, joints, target, tip)
                if elapsed >= args.duration:
                    self.phase, self.phase_start = "finish", stamp
            else:
                theta = self.sweep
                target = circle_point(theta)
                self.send(waypoints[-1])
                if self.settled(stamp, tip, target):
                    self.trace.append(tip)
                    save_results(args.output_dir, self.samples, tip, args.duration, self.sweep)
                    self.get_logger().info(f"Saved results to {args.output_dir.resolve()}")
                    self.done = True
                elif elapsed > 8.0:
                    raise RuntimeError("Failed to settle at the end within 8 simulated seconds")
            self.draw(tip, circle_point(theta), math.degrees(theta))

        def settled(self, stamp, tip, target):
            if math.dist(tip, target) > POSITION_TOLERANCE:
                self.near_since = None
            elif self.near_since is None:
                self.near_since = stamp
            return self.near_since is not None and stamp - self.near_since >= 0.25

        def add_sample(self, elapsed, theta, joints, target, tip):
            self.samples.append((elapsed, theta, *joints, *target, *tip))
            self.trace.append(tip)

    rclpy.init()
    node = Circle()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.done:
                if args.exit_on_complete:
                    break
                continue
            if time.monotonic() - node.last_feedback > 10:
                raise RuntimeError("No advancing joint feedback with the command bridge connected")
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0 if node.done else 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify kinematics without ROS")
    parser.add_argument("--duration", type=float, default=24.0, help="motion duration in sim seconds")
    parser.add_argument("--sweep-deg", type=float, default=360.0, help="use a shorter arc for smoke tests")
    parser.add_argument("--output-dir", type=Path, default=Path("results"))
    parser.add_argument("--exit-on-complete", action="store_true", help="exit instead of retaining RViz markers")
    args = parser.parse_args()
    if not math.isfinite(args.sweep_deg) or not 0 < args.sweep_deg <= 360:
        parser.error("--sweep-deg must be in (0, 360]")
    if not math.isfinite(args.duration) or args.duration < max(1.0, args.sweep_deg / 30):
        parser.error("--duration must be at least max(1, sweep-deg / 30)")
    sweep = math.radians(args.sweep_deg)
    try:
        model = Piper()
        angles, waypoints, speed, error = model.plan(circle_point, IK_SEED, args.duration, sweep)
        print(f"PiPER-L: {len(angles)} waypoints, max joint speed {speed:.3f} rad/s, "
              f"max sampled position error {error * 1000:.4f} mm.", flush=True)
        if args.check:
            return 0
        return run(args, model, sweep, angles, waypoints)
    except (RuntimeError, ValueError, OSError) as exc:
        parser.exit(1, f"{exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
