"""SO-101 angle stream and joint mapping for R1-7A teleoperation."""
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np


MOTORS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper')
R1_AXES = np.array([0, 1, 3, 5, 4])
# Positive SO-101 elbow flexion folds the arm; positive R1 J4 opens it.
DEFAULT_SIGNS = (1, 1, -1, -1, 1)
HELD_AXES = np.setdiff1d(np.arange(7), R1_AXES)
DEFAULT_TRAVEL_DEG = 12.
MAX_LEAD_RAD = np.deg2rad(5)
STALE_SECONDS = .25
# Two angle references per axis. The elbow's straight references are
# approximated from the shoulder-to-elbow and elbow-to-wrist model geometry.
ABSOLUTE_POINTS_DEG = {
    'shoulder_pan': ((-105, 105), (-105, 105)),
    'shoulder_lift': ((-90, 90), (0, 180)),
    'elbow_flex': ((-74, 86), (160, 0)),
    'wrist_flex': ((-95, 95), (30, -30)),
    'wrist_roll': ((-180, 180), (-90, 90)),
}


def load_absolute_points(path=None):
    entries = ABSOLUTE_POINTS_DEG if path is None else json.loads(path.read_text())
    if not isinstance(entries, dict) or set(entries) != set(MOTORS[:5]):
        raise ValueError('绝对映射必须为五个主臂关节分别提供 [[主臂角1, 主臂角2], [从臂角1, 从臂角2]]')
    points = np.asarray([entries[name] for name in MOTORS[:5]], dtype=float)
    if (points.shape != (5, 2, 2) or not np.isfinite(points).all() or
            np.any(points[:, 0, 0] >= points[:, 0, 1])):
        raise ValueError('映射角度必须为有限数值，且各轴主臂角1必须小于主臂角2')
    return np.deg2rad(points)


def stream_angles(port, calibration_file, use_file_calib=False):
    # Only the reader subprocess needs the LeRobot environment.
    from lerobot.motors import Motor, MotorCalibration, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    entries = json.loads(Path(calibration_file).read_text())
    if set(entries) != set(MOTORS) or any(entries[name]['id'] != i for i, name in enumerate(MOTORS, 1)):
        raise ValueError('expected an SO-101 calibration with the six standard motor names and IDs')
    calibration = {name: MotorCalibration(**entries[name]) for name in MOTORS}
    bus = FeetechMotorsBus(port=port, motors={
        name: Motor(i, 'sts3215', MotorNormMode.DEGREES) for i, name in enumerate(MOTORS, 1)
    }, calibration=calibration)
    try:
        bus.connect()
        if not bus.is_calibrated:
            if not use_file_calib:
                raise RuntimeError('leader motor calibration differs from the supplied file')
            print('主臂电机标定与文件不一致，已显式选择按指定文件解释读数，请核对方向与角度。',
                  file=sys.stderr, flush=True)
        for name in MOTORS:
            bus.write('Torque_Enable', name, 0)
        while True:
            angles = bus.sync_read('Present_Position', num_retry=2)
            gripper = entries['gripper']
            span_deg = (gripper['range_max'] - gripper['range_min']) * 360 / 4095
            if span_deg <= 0:
                raise ValueError('主臂夹爪标定行程无效')
            opening = float(np.clip(.5 + angles['gripper'] / span_deg, 0, 1))
            print(json.dumps([float(angles[name]) for name in MOTORS[:5]] + [opening]), flush=True)
            time.sleep(.02)
    finally:
        if bus.is_connected:
            bus.disconnect(disable_torque=False)


class LeaderReader:
    def __init__(self, python, port, calibration, use_file_calib=False):
        command = [python, '-u', str(Path(__file__).resolve()), port, str(calibration)]
        if use_file_calib:
            command.append('--use-file-calib')
        self.process = subprocess.Popen(command,
                                        stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True)
        self.latest = None
        self.thread = threading.Thread(target=self._read, daemon=True, name='so101-feedback')
        self.thread.start()

    def _read(self):
        for line in self.process.stdout:
            try:
                q = np.asarray(json.loads(line), dtype=float)
                if q.shape in ((5,), (6,)) and np.isfinite(q).all():
                    opening = float(q[5]) if len(q) == 6 else None
                    if opening is None or 0 <= opening <= 1:
                        self.latest = time.monotonic(), np.deg2rad(q[:5]), opening
            except (ValueError, TypeError):
                continue

    def sample(self):
        latest = self.latest
        if latest is not None and self.process.poll() is None and time.monotonic() - latest[0] < STALE_SECONDS:
            return latest[1]
        return None

    def gripper_sample(self):
        if self.sample() is not None:
            return self.latest[2]
        return None

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.thread.join(timeout=1)
        self.process.stdout.close()


def joint_target(env, base, leader_delta, scale, speed_rad_s, signs=DEFAULT_SIGNS, travel_deg=DEFAULT_TRAVEL_DEG):
    """Map five leader rotations, holding R1 J3/J7 at the clutch pose."""
    requested = base.copy()
    travel = np.deg2rad(travel_deg)
    requested[R1_AXES] += np.clip(scale * np.asarray(signs) * leader_delta, -travel, travel)
    return guard_joint_target(env, requested, speed_rad_s)


def absolute_joint_target(env, base, angles, points, speed_rad_s):
    """Map the leader's current pose, using the clutch pose only for J3/J7."""
    leader, follower = points[:, 0], points[:, 1]
    fraction = np.clip((angles - leader[:, 0]) / (leader[:, 1] - leader[:, 0]), 0, 1)
    requested = base.copy()
    requested[R1_AXES] = follower[:, 0] + fraction * (follower[:, 1] - follower[:, 0])
    return guard_joint_target(env, requested, speed_rad_s)


def guard_joint_target(env, requested, speed_rad_s):
    measured = env.data.qpos[env.qids]
    lo = np.maximum(env.limits[:, 0], measured - MAX_LEAD_RAD)
    hi = np.minimum(env.limits[:, 1], measured + MAX_LEAD_RAD)
    step = speed_rad_s * env.motors.command_period
    # A startup reading can be slightly outside a model limit. The reference
    # filter already clips it before sending, so rate-limit from the legal target.
    previous = np.clip(env.q_command, env.limits[:, 0], env.limits[:, 1])
    lo = np.maximum(lo, previous - step)
    hi = np.minimum(hi, previous + step)
    if np.any(lo > hi):
        return None
    if np.any((requested < lo)[HELD_AXES] | (requested > hi)[HELD_AXES]):
        return None
    target = np.clip(requested, lo, hi)
    if (env.tool_motion_collision(previous, target) is not None or
            env.tool_motion_collision(measured, target) is not None):
        return None
    return target


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('calibration')
    parser.add_argument('--use-file-calib', action='store_true')
    options = parser.parse_args()
    stream_angles(options.port, options.calibration, options.use_file_calib)
