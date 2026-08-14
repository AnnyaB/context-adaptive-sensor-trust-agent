#!/usr/bin/env python3
"""Physical Webots execution demo for the shared context-adaptive trust agent."""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

from controller import Supervisor

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from agent import Decision, load_scenarios, run_scenario  # noqa: E402
from manipulator_kinematics import forward_kinematics, solve_cartesian  # noqa: E402
from view_math import look_at_axis_angle  # noqa: E402

TIMESTEP_MS = 32
MOTOR_NAMES = ["base_yaw", "shoulder_pitch", "elbow_pitch", "wrist_pitch"]
HOME_POSE = [0.0, -1.00, 1.40, -0.40]

# Cartesian task geometry.  The arm uses analytical IK for these points rather
# than hand-tuned joint poses, so the physical pick/place locations are explicit
# and unit-testable.
PICK_X = -8.90
PICK_Y = -4.00
BIN_X = -8.92
BIN_Y = -4.38
PICK_CONTACT_Z = 1.015
INSPECT_Z = 1.12
TRANSFER_Z = 1.14
BIN_RELEASE_Z = 1.10

CAMERA_POSITION = [-6.90, -5.60, 1.78]
CAMERA_FOCUS = [-8.56, -4.17, 0.96]
CAMERA_FOV = 0.92
BIN_CENTER = (BIN_X, BIN_Y)


@dataclass(frozen=True)
class TargetSpec:
    def_name: str
    label: str
    node_name: str
    pick_position: tuple[float, float, float]
    park_position: tuple[float, float, float]


TARGETS = {
    1: TargetSpec(
        "TARGET_BOX",
        "transparent storage box",
        "assessment transparent storage box",
        (PICK_X, PICK_Y, 0.87),
        (-8.08, -3.88, 0.87),
    ),
    2: TargetSpec(
        "TARGET_JAR",
        "opaque ceramic jar",
        "assessment opaque ceramic jar",
        (PICK_X, PICK_Y, 0.87),
        (-8.08, -4.15, 0.87),
    ),
    3: TargetSpec(
        "TARGET_APPLE",
        "apple",
        "assessment apple",
        (PICK_X, PICK_Y, 0.832),
        (-8.08, -4.42, 0.832),
    ),
}


def _ascii(text: str) -> str:
    return text.replace("—", "-").replace("→", "->")


class HouseholdSensorTrustDemo:
    def __init__(self) -> None:
        self.sim = Supervisor()
        self.timestep = int(self.sim.getBasicTimeStep()) or TIMESTEP_MS

        task_light = self.sim.getFromDef("TASK_LIGHT")
        picker_node = self.sim.getFromDef("PICKER")
        viewpoint = self.sim.getFromDef("DEMO_VIEWPOINT")
        if any(node is None for node in (task_light, picker_node, viewpoint)):
            raise RuntimeError("generated apartment world missing TASK_LIGHT/PICKER/DEMO_VIEWPOINT")

        self.target_nodes = {}
        self.target_translation = {}
        self.target_rotation = {}
        for number, spec in TARGETS.items():
            node = self.sim.getFromDef(spec.def_name)
            if node is None:
                raise RuntimeError(f"generated apartment world missing {spec.def_name}")
            self.target_nodes[number] = node
            self.target_translation[number] = node.getField("translation")
            self.target_rotation[number] = node.getField("rotation")

        self.light_intensity = task_light.getField("intensity")
        self.picker_node = picker_node
        self.viewpoint_position = viewpoint.getField("position")
        self.viewpoint_orientation = viewpoint.getField("orientation")
        self.viewpoint_fov = viewpoint.getField("fieldOfView")
        self.viewpoint_near = viewpoint.getField("near")
        self.viewpoint_far = viewpoint.getField("far")
        self.viewpoint_exposure = viewpoint.getField("exposure")
        self.viewpoint_follow = viewpoint.getField("follow")
        self.original_view_position = list(self.viewpoint_position.getSFVec3f())
        self.original_view_orientation = list(self.viewpoint_orientation.getSFRotation())

        self.motors = []
        self.sensors = []
        for name in MOTOR_NAMES:
            motor = self.sim.getDevice(name)
            sensor = self.sim.getDevice(f"{name}_sensor")
            if motor is None or sensor is None:
                raise RuntimeError(f"household manipulator motor/sensor not found: {name}")
            motor.setVelocity(1.05)
            sensor.enable(self.timestep)
            self.motors.append(motor)
            self.sensors.append(sensor)

        self.gripper = self.sim.getDevice("vacuum gripper")
        if self.gripper is None:
            raise RuntimeError("vacuum gripper device not found")
        self.gripper.enablePresence(self.timestep)
        self.gripper.turnOff()

        scenarios = load_scenarios(REPO_ROOT / "scenarios.json")
        decisions = [run_scenario(raw) for raw in scenarios]
        requested = os.environ.get("LEC_DEMO_SCENARIOS", "all").strip().lower()
        if requested in {"", "all"}:
            numbers = list(range(1, len(decisions) + 1))
        else:
            try:
                numbers = [int(token.strip()) for token in requested.split(",") if token.strip()]
            except ValueError as exc:
                raise RuntimeError("LEC_DEMO_SCENARIOS must be 'all' or comma-separated scenario numbers") from exc
            if not numbers or any(number < 1 or number > len(decisions) for number in numbers):
                raise RuntimeError(f"scenario selection {requested!r} is outside 1..{len(decisions)}")
        self.runs = [(number, decisions[number - 1]) for number in numbers]
        self.active_number = numbers[0]

    @property
    def active_spec(self) -> TargetSpec:
        return TARGETS[self.active_number]

    @property
    def active_target(self):
        return self.target_nodes[self.active_number]

    def frame_camera(self) -> None:
        # Fixed recording camera: no follow target means the viewer never jumps to
        # a different same-named household object or moves into a wall.
        self.viewpoint_follow.setSFString("")
        self.viewpoint_position.setSFVec3f(CAMERA_POSITION)
        self.viewpoint_orientation.setSFRotation(look_at_axis_angle(CAMERA_POSITION, CAMERA_FOCUS))
        self.viewpoint_fov.setSFFloat(CAMERA_FOV)
        self.viewpoint_near.setSFFloat(0.08)
        self.viewpoint_far.setSFFloat(18.0)
        self.viewpoint_exposure.setSFFloat(1.12)

    def establishing_view(self) -> bool:
        self.viewpoint_follow.setSFString("")
        self.viewpoint_position.setSFVec3f(self.original_view_position)
        self.viewpoint_orientation.setSFRotation(self.original_view_orientation)
        self.viewpoint_fov.setSFFloat(0.785398)
        self.viewpoint_near.setSFFloat(0.05)
        self.viewpoint_far.setSFFloat(0.0)
        self.viewpoint_exposure.setSFFloat(0.72)
        self.sim.setLabel(0, "HOUSEHOLD SENSOR TRUST - COMPLETE APARTMENT", 0.020, 0.025, 0.026, 0x111827, 0.0, "Arial Black")
        self.sim.setLabel(1, "Cyberbotics R2025a environment -> physical sensor arbitration demo", 0.020, 0.062, 0.017, 0xE7F6FF, 0.0, "Arial")
        return self.step_for(0.80)

    def step_for(self, seconds: float) -> bool:
        steps = max(1, math.ceil(seconds * 1000.0 / self.timestep))
        for _ in range(steps):
            if self.sim.step(self.timestep) == -1:
                return False
        return True

    def command_arm(self, pose: list[float], timeout_seconds: float = 4.0) -> bool:
        """Command all joints and wait for measured PositionSensor convergence."""

        for motor, value in zip(self.motors, pose):
            motor.setPosition(value)

        max_steps = max(1, math.ceil(timeout_seconds * 1000.0 / self.timestep))
        settled_steps = 0
        for _ in range(max_steps):
            if self.sim.step(self.timestep) == -1:
                return False
            errors = [abs(sensor.getValue() - target) for sensor, target in zip(self.sensors, pose)]
            if max(errors) < 0.018:
                settled_steps += 1
                if settled_steps >= 5:
                    return True
            else:
                settled_steps = 0

        actual = [round(sensor.getValue(), 3) for sensor in self.sensors]
        expected = [round(value, 3) for value in pose]
        print(f"[webots] arm_timeout expected={expected} actual={actual}")
        return False

    def move_cartesian(self, x: float, y: float, z: float, phase: str, decision: Decision) -> bool:
        pose = solve_cartesian(x, y, z)
        predicted = forward_kinematics(pose)
        print(
            f"[webots] waypoint={phase!r} xyz=({x:.3f},{y:.3f},{z:.3f}) "
            f"fk=({predicted[0]:.3f},{predicted[1]:.3f},{predicted[2]:.3f})"
        )
        self.labels(decision, phase)
        return self.command_arm(pose)

    def reset_targets(self) -> bool:
        self.gripper.turnOff()
        for number, spec in TARGETS.items():
            self.target_translation[number].setSFVec3f(list(spec.park_position))
            self.target_rotation[number].setSFRotation([0.0, 0.0, 1.0, 0.0])
            self.target_nodes[number].resetPhysics()
        spec = self.active_spec
        self.target_translation[self.active_number].setSFVec3f(list(spec.pick_position))
        self.target_rotation[self.active_number].setSFRotation([0.0, 0.0, 1.0, 0.0])
        self.active_target.resetPhysics()
        return self.step_for(0.30)

    def set_context(self, decision: Decision) -> None:
        self.light_intensity.setSFFloat(0.28 + 1.55 * decision.context.lighting)

    def labels(self, decision: Decision, phase: str, grasp: str = "-") -> None:
        force_state = "SAFE" if decision.force.predicts_safe else "UNSAFE"
        vision_state = "SAFE" if decision.vision.predicts_safe else "UNSAFE"
        selected = str(decision.selected_source).upper()
        action_color = 0x16A36A if decision.action == "LIFT" else 0xD94D4D

        self.sim.setLabel(0, "CONTEXT-ADAPTIVE SENSOR TRUST", 0.018, 0.025, 0.030, 0x111827, 0.0, "Arial Black")
        self.sim.setLabel(1, f"object={self.active_spec.label} | {_ascii(decision.scenario)}", 0.018, 0.064, 0.018, 0x1F2937, 0.0, "Arial")
        self.sim.setLabel(2, f"{phase:<18} material={decision.context.material:<11} light={decision.context.lighting:.0%}", 0.018, 0.102, 0.020, 0x087F8C, 0.0, "Courier New")
        self.sim.setLabel(3, f"FORCE  {force_state:<6} p={decision.force.safe_probability:.3f} trust={decision.force.trust:.3f} noise={decision.force.noise:.3f}", 0.018, 0.138, 0.019, 0x111827, 0.0, "Courier New")
        self.sim.setLabel(4, f"VISION {vision_state:<6} p={decision.vision.safe_probability:.3f} trust={decision.vision.trust:.3f} noise={decision.vision.noise:.3f}", 0.018, 0.170, 0.019, 0x111827, 0.0, "Courier New")
        self.sim.setLabel(5, f"CONFLICT={'YES' if decision.disagreement else 'NO':<3} selected={selected:<6} margin={decision.trust_margin:.3f} grasp={grasp}", 0.018, 0.207, 0.020, 0x9A6700, 0.0, "Arial")
        self.sim.setLabel(6, f"ACTION  {decision.action}", 0.018, 0.248, 0.032, action_color, 0.0, "Arial Black")
        reason = _ascii(decision.justification)
        if len(reason) > 112:
            reason = reason[:109] + "..."
        self.sim.setLabel(7, reason, 0.018, 0.298, 0.016, 0x374151, 0.0, "Arial")

    def reset_scene(self, scenario_number: int, decision: Decision) -> bool:
        self.active_number = scenario_number
        if not self.reset_targets():
            return False
        self.set_context(decision)
        self.frame_camera()
        self.labels(decision, "RESET")
        return self.command_arm(HOME_POSE)

    def placed_in_bin(self) -> bool:
        x, y, z = self.target_translation[self.active_number].getSFVec3f()
        return abs(x - BIN_CENTER[0]) < 0.19 and abs(y - BIN_CENTER[1]) < 0.19 and 0.78 < z < 1.02

    def grasp_still_present(self, decision: Decision, phase: str) -> bool:
        present = bool(self.gripper.getPresence())
        print(f"[webots] grasp_check phase={phase!r} present={present}")
        if not present:
            self.labels(decision, f"GRASP LOST: {phase}", "LOST")
        return present

    def execute_lift(self, decision: Decision) -> bool:
        # Approach from above, then descend vertically onto the box.  The
        # downward tool orientation makes the grasp offset predominantly vertical,
        # so transfer yaw does not swing the payload sideways.
        if not self.move_cartesian(PICK_X, PICK_Y, INSPECT_Z, "APPROACH ABOVE", decision):
            return False

        self.gripper.turnOn()
        if not self.move_cartesian(PICK_X, PICK_Y, PICK_CONTACT_Z, "DESCEND TO GRASP", decision):
            return False
        if not self.step_for(0.35):
            return False

        grasped = bool(self.gripper.getPresence())
        print(f"[webots] grasp_presence={grasped} action=LIFT")
        if not grasped:
            self.labels(decision, "GRASP FAILED", "NO CONTACT")
            print("[webots] physical grasp failed; holding position instead of faking object motion")
            return self.step_for(2.0)

        self.labels(decision, "PHYSICAL GRASP", "LOCKED")
        if not self.move_cartesian(PICK_X, PICK_Y, TRANSFER_Z, "VERTICAL LIFT", decision):
            return False
        if not self.grasp_still_present(decision, "vertical lift"):
            return self.step_for(2.0)

        # Use short Cartesian segments instead of one large joint-space swing.
        # This keeps the payload clear of the countertop while the base yaws.
        for index, alpha in enumerate((0.33, 0.66, 1.0), start=1):
            x = PICK_X + (BIN_X - PICK_X) * alpha
            y = PICK_Y + (BIN_Y - PICK_Y) * alpha
            if not self.move_cartesian(x, y, TRANSFER_Z, f"TRANSFER {index}/3", decision):
                return False
            if not self.grasp_still_present(decision, f"transfer {index}/3"):
                return self.step_for(2.0)

        if not self.move_cartesian(BIN_X, BIN_Y, BIN_RELEASE_Z, "LOWER INTO BIN", decision):
            return False
        if not self.grasp_still_present(decision, "lower into bin"):
            return self.step_for(2.0)

        self.gripper.turnOff()
        if not self.step_for(1.0):
            return False

        position = tuple(round(value, 3) for value in self.target_translation[self.active_number].getSFVec3f())
        placed = self.placed_in_bin()
        print(f"[webots] placed_in_bin={placed} target_position={position}")
        self.labels(decision, "PLACED IN SAFE BIN" if placed else "PLACEMENT FAILED", "OFF")
        if not self.step_for(2.0):
            return False

        # Retract vertically before returning home so the tool cannot knock the
        # released object back out of the tray.
        if not self.move_cartesian(BIN_X, BIN_Y, TRANSFER_Z, "RETRACT", decision):
            return False
        if not self.command_arm(HOME_POSE):
            return False
        self.labels(decision, "LIFT COMPLETE" if placed else "PHYSICAL CHECK FAILED", "OFF")
        return self.step_for(2.5)

    def execute_no_lift(self, decision: Decision) -> bool:
        self.gripper.turnOff()
        if not self.move_cartesian(PICK_X, PICK_Y, INSPECT_Z, "INSPECT - NO CONTACT", decision):
            return False
        contact = bool(self.gripper.getPresence())
        print(f"[webots] no_lift_clearance_ok={not contact} contact_detected={contact}")
        if contact:
            self.labels(decision, "CLEARANCE VIOLATION", "OFF")
            self.command_arm(HOME_POSE)
            return self.step_for(2.0)

        print("[webots] grasp_presence=False action=NO_LIFT")
        self.labels(decision, "REFUSE LIFT - UNTOUCHED", "OFF")
        if not self.step_for(2.3):
            return False
        if not self.command_arm(HOME_POSE):
            return False
        self.labels(decision, "NO LIFT COMPLETE", "OFF")
        return self.step_for(2.5)

    def run_decision(self, scenario_number: int, decision: Decision) -> bool:
        if not self.reset_scene(scenario_number, decision):
            return False
        self.labels(decision, "READY")
        if not self.step_for(1.0):
            return False

        for phase, seconds in (
            ("OBSERVE CONTEXT", 0.55),
            ("QUERY FORCE", 0.48),
            ("QUERY VISION", 0.48),
            ("DETECT CONFLICT", 0.48),
            ("ARBITRATE TRUST", 0.72),
        ):
            self.labels(decision, phase)
            if not self.step_for(seconds):
                return False

        if decision.action == "LIFT":
            return self.execute_lift(decision)
        return self.execute_no_lift(decision)

    def run(self) -> None:
        print("[webots] base_world=Cyberbotics R2025a complete_apartment.wbt")
        print("[webots] loaded shared agent.py kernel")
        print("[webots] motion=analytical Cartesian IK + joint-position feedback")
        print("[webots] physical end-effector=VacuumGripper; targets=3 dynamic household objects")
        if not self.establishing_view():
            return
        for scenario_number, decision in self.runs:
            print(
                f"[webots] scenario={scenario_number} object={TARGETS[scenario_number].label!r} "
                f"selected={decision.selected_source} action={decision.action} margin={decision.trust_margin:.3f}"
            )
            if not self.run_decision(scenario_number, decision):
                return
        self.gripper.turnOff()
        self.sim.setLabel(0, "DEMO COMPLETE - final physical state held", 0.018, 0.025, 0.030, 0x16A36A, 0.0, "Arial Black")
        while self.sim.step(self.timestep) != -1:
            pass


if __name__ == "__main__":
    HouseholdSensorTrustDemo().run()
