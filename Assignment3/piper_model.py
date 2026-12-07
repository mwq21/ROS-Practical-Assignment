"""Official PiPER-L description, kinematics and Gazebo adapters."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


MODEL_ROOT = Path(__file__).resolve().parent / "models" / "agx_arm_urdf"
URDF = MODEL_ROOT / "piper_l" / "urdf" / "piper_l_description.urdf"
GRIPPER_XACRO = URDF.with_name("piper_l_with_gripper_description.xacro")
JOINTS = tuple(f"joint{i}" for i in range(1, 7))
BASE, FLANGE, TCP = "base_link", "link6", "gripper_tcp"
GRIPPER_OPENING = 0.06  # m, evaluated with the official mimic multipliers
TCP_OFFSET = (0.0, 0.0, 0.1425)  # flange to the midpoint between the fingertips, in m
TOPIC = "/arm_circle"
MAX_SPEED = 0.8  # rad/s, also used by the Gazebo position controllers


class Piper:
    def __init__(self):
        root = ET.parse(URDF).getroot()
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        self.offsets, self.rotations, self.axes, self.lower, self.upper = [], [], [], [], []
        parent = BASE
        for name in JOINTS:
            joint = joints[name]
            if joint.get("type") != "revolute" or joint.find("parent").get("link") != parent:
                raise ValueError(f"Unexpected PiPER-L joint chain at {name}")
            origin = joint.find("origin")
            self.offsets.append(np.fromstring(origin.get("xyz"), sep=" "))
            self.rotations.append(Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix())
            self.axes.append(np.fromstring(joint.find("axis").get("xyz"), sep=" "))
            limit = joint.find("limit")
            self.lower.append(float(limit.get("lower")))
            self.upper.append(float(limit.get("upper")))
            parent = joint.find("child").get("link")
        if parent != FLANGE:
            raise ValueError(f"Unexpected PiPER-L flange link: {parent}")

    def forward(self, joints):
        position = np.zeros(3)
        orientation = np.eye(3)
        for q, offset, rotation, axis in zip(joints, self.offsets, self.rotations, self.axes):
            position += orientation @ offset
            orientation = orientation @ rotation @ Rotation.from_rotvec(q * axis).as_matrix()
        return position + orientation @ TCP_OFFSET, orientation

    def plan(self, point, seed, duration, sweep):
        _, orientation = self.forward(seed)

        def residual(joints, target):
            position, rotation = self.forward(joints)
            angle = Rotation.from_matrix(orientation.T @ rotation).as_rotvec()
            return np.concatenate((position - target, 0.2 * angle))

        angles = np.linspace(0.0, sweep, math.ceil(math.degrees(sweep)) + 1)
        waypoints = []
        for angle in angles:
            target = point(angle)
            solution = least_squares(
                residual, seed, args=(target,), bounds=(self.lower, self.upper),
                gtol=1e-11, max_nfev=60,
            )
            if np.linalg.norm(solution.fun[:3]) > 1e-5 or np.linalg.norm(solution.fun[3:]) > 2e-6:
                raise ValueError(f"No continuous PiPER-L IK solution at {math.degrees(angle):.1f}°")
            seed = solution.x
            waypoints.append(seed)
        if math.isclose(sweep, math.tau):
            if np.max(np.abs(waypoints[-1] - waypoints[0])) > 1e-4:
                raise ValueError("PiPER-L IK branches differ at the circle endpoints")
            waypoints[-1] = waypoints[0]

        waypoints = np.array(waypoints)
        max_speed = np.max(np.abs(np.diff(waypoints, axis=0))) * (len(angles) - 1) / duration
        if max_speed > MAX_SPEED:
            raise ValueError(f"Joint speed {max_speed:.3f} rad/s exceeds {MAX_SPEED:g}; increase --duration")
        samples = [(angle, q) for angle, q in zip(angles, waypoints)]
        samples.extend(zip((angles[:-1] + angles[1:]) / 2, (waypoints[:-1] + waypoints[1:]) / 2))
        max_error = max(np.linalg.norm(self.forward(q)[0] - point(angle)) for angle, q in samples)
        return angles, waypoints, max_speed, max_error


def robot_description(simulated=False):
    root = ET.parse(URDF).getroot()
    # The upstream Xacro includes the bare arm followed by the flange and gripper.
    gripper = ET.parse(GRIPPER_XACRO).getroot()
    for joint in gripper.findall("joint[@type='prismatic']"):
        # Bake the open pose into fixed joints for Gazebo and robot_state_publisher.
        mimic = joint.find("mimic")
        opening = GRIPPER_OPENING
        if mimic is not None:
            opening = opening * float(mimic.get("multiplier")) + float(mimic.get("offset"))
            joint.remove(mimic)
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ")
        rotation = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" "))
        axis = joint.find("axis")
        xyz += rotation.apply(np.fromstring(axis.get("xyz"), sep=" ") * opening)
        origin.set("xyz", " ".join(f"{value:.9g}" for value in xyz))
        joint.set("type", "fixed")
        joint.remove(axis)
        joint.remove(joint.find("limit"))
    root.extend(element for element in gripper if element.tag in {"link", "joint"})
    ET.SubElement(root, "link", name=TCP)
    tcp_joint = ET.SubElement(root, "joint", name="gripper_tcp_joint", type="fixed")
    ET.SubElement(tcp_joint, "parent", link=FLANGE)
    ET.SubElement(tcp_joint, "child", link=TCP)
    ET.SubElement(tcp_joint, "origin", xyz=" ".join(str(value) for value in TCP_OFFSET), rpy="0 0 0")
    prefix = "package://agx_arm_description/agx_arm_urdf/"
    for mesh in root.iter("mesh"):
        filename = mesh.get("filename")
        if not filename.startswith(prefix):
            raise ValueError(f"Unexpected PiPER-L mesh path: {filename}")
        path = MODEL_ROOT / filename.removeprefix(prefix)
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set("filename", path.as_uri())
    if simulated:
        gazebo = ET.SubElement(root, "gazebo")
        for joint in JOINTS:
            plugin(
                gazebo, "joint-position-controller", "JointPositionController",
                joint_name=joint, topic=f"{TOPIC}/{joint}/command",
                use_velocity_commands="true", cmd_max=str(MAX_SPEED), cmd_min=str(-MAX_SPEED),
            )
        state = plugin(gazebo, "joint-state-publisher", "JointStatePublisher", topic=f"{TOPIC}/joint_states")
        for joint in JOINTS:
            ET.SubElement(state, "joint_name").text = joint
    return ET.tostring(root, encoding="unicode")


def plugin(gazebo, filename, name, **parameters):
    element = ET.SubElement(gazebo, "plugin", {
        "filename": f"gz-sim-{filename}-system", "name": f"gz::sim::systems::{name}",
    })
    for key, value in parameters.items():
        ET.SubElement(element, key).text = value
    return element
