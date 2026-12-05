"""Single Feetech gripper transport, isolated from the arm control thread."""
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import threading
import time

REFERENCE_SPEED_TICKS_S = 700.


def load_calibration(path):
    values = json.loads(Path(path).read_text())
    for key in ('id', 'closed_raw', 'open_raw', 'homing_offset'):
        value = values.get(key)
        if not isinstance(value, int):
            raise ValueError(f'夹爪标定缺少有效整数 {key}')
    if not 0 <= values['id'] <= 253 or values.get('model') != 'sts3215':
        raise ValueError('夹爪标定需要 STS3215 型号与有效 ID')
    closed, opened = values['closed_raw'], values['open_raw']
    if not 0 <= min(closed, opened) < max(closed, opened) <= 4095:
        raise ValueError('夹爪张开、闭合端必须是不同的 0～4095 原始位置')
    return values


class GripperBridge:
    def __init__(self, python, port, calibration):
        load_calibration(calibration)
        self.process = subprocess.Popen(
            [python, '-u', str(Path(__file__).resolve()), port, str(calibration)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        os.set_blocking(self.process.stdin.fileno(), False)
        self.latest = None
        self.thread = threading.Thread(target=self._read, name='gripper-feedback', daemon=True)
        self.thread.start()

    def _read(self):
        for line in self.process.stdout:
            try:
                state = json.loads(line)
                fraction = float(state['fraction'])
                if math.isfinite(fraction) and 0 <= fraction <= 1:
                    self.latest = time.monotonic(), fraction
            except (ValueError, KeyError, TypeError):
                continue

    def sample(self):
        latest = self.latest
        if latest is not None and self.process.poll() is None and time.monotonic() - latest[0] < .25:
            return latest[1]
        return None

    def command(self, fraction, follow):
        message = json.dumps(dict(target=float(fraction), follow=bool(follow))) + '\n'
        try:
            os.write(self.process.stdin.fileno(), message.encode())
        except BlockingIOError:
            # The worker stops driving if input has been stale for 250 ms.
            pass

    def close(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.thread.join(timeout=1)
        self.process.stdin.close()
        self.process.stdout.close()


def run(port, calibration):
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.feetech import FeetechMotorsBus

    values = load_calibration(calibration)
    closed, opened = values['closed_raw'], values['open_raw']
    lower, upper = sorted((closed, opened))
    bus = FeetechMotorsBus(port=port, motors={
        'gripper': Motor(values['id'], 'sts3215', MotorNormMode.RANGE_0_100)})
    stopped = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopped.set())
    signal.signal(signal.SIGINT, lambda *_: stopped.set())
    os.set_blocking(sys.stdin.fileno(), False)
    buffer = b''
    requested = None
    following = False
    enabled = False
    holding = False
    updated = None
    previous = time.monotonic()
    previous_settings = {}
    try:
        bus.connect()
        offset = bus.read('Homing_Offset', 'gripper', normalize=False)
        if offset != values['homing_offset']:
            raise RuntimeError('夹爪 Homing_Offset 与端点标定不同，请重新采集')
        bus.write('Torque_Enable', 'gripper', 0, num_retry=2)
        if bus.read('Operating_Mode', 'gripper', normalize=False) != 0:
            raise RuntimeError('夹爪需要位置控制模式')
        # STS3215 can retain an internal turn after manual wrap crossing.
        # RESET (0x0A) clears that state; this is not a factory reset.
        _, result, error = bus.packet_handler.txRxPacket(
            bus.port_handler, [0, 0, values['id'], 2, 0x0A, 0])
        if result != 0 or error != 0:
            raise RuntimeError('夹爪内部圈数复位失败')
        stopped.wait(.2)
        if (bus.read('Homing_Offset', 'gripper', normalize=False) != values['homing_offset'] or
                bus.read('Operating_Mode', 'gripper', normalize=False) != 0 or
                bus.read('Torque_Enable', 'gripper', normalize=False) != 0):
            raise RuntimeError('夹爪复位后的标定、模式或力矩状态异常')
        # These are RAM settings. A zero Goal_Velocity means unrestricted
        # speed on STS3215, even when the host streams small position steps.
        for register, value in (('Goal_Velocity', 900), ('Acceleration', 30), ('Torque_Limit', 400)):
            previous_settings[register] = bus.read(register, 'gripper', normalize=False)
            bus.write(register, 'gripper', value, normalize=False, num_retry=2)
        reference = float(bus.read('Present_Position', 'gripper', normalize=False))
        while not stopped.is_set():
            began = time.monotonic()
            dt = min(began - previous, .04)
            previous = began
            while select.select([sys.stdin], [], [], 0)[0]:
                chunk = os.read(sys.stdin.fileno(), 4096)
                if not chunk:
                    stopped.set()
                    break
                buffer += chunk
                if len(buffer) > 65536:
                    raise RuntimeError('夹爪输入缓存过长')
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                request = json.loads(line)
                fraction = float(request['target'])
                if not math.isfinite(fraction) or not 0 <= fraction <= 1:
                    raise ValueError('无效夹爪目标开度')
                requested = closed + fraction * (opened - closed)
                following = bool(request['follow'])
                updated = began
            position = int(bus.read('Present_Position', 'gripper', normalize=False, num_retry=2))
            if position < lower - 114 or position > upper + 114:
                raise RuntimeError(f'夹爪反馈超出标定行程，原始位置 {position}')
            if enabled and abs(position - reference) > 114:
                raise RuntimeError(f'夹爪跟踪异常，参考 {reference:.0f}，实测 {position}')
            fresh = updated is not None and began - updated < .25
            if not fresh:
                if enabled:
                    bus.write('Torque_Enable', 'gripper', 0, num_retry=2)
                    enabled = False
                reference = float(position)
            elif following:
                holding = False
                if not enabled:
                    reference = float(position)
                    bus.write('Goal_Position', 'gripper', round(reference), normalize=False, num_retry=2)
                    bus.write('Torque_Enable', 'gripper', 1, num_retry=2)
                    enabled = True
                step = REFERENCE_SPEED_TICKS_S * dt
                reference += max(-step, min(step, requested - reference))
                bus.write('Goal_Position', 'gripper', round(reference), normalize=False, num_retry=2)
            elif enabled:
                # Release/paused means hold the measured opening.
                if not holding:
                    reference = float(position)
                    holding = True
                bus.write('Goal_Position', 'gripper', round(reference), normalize=False, num_retry=2)
            print(json.dumps(dict(raw=position, fraction=max(0., min(1., (position-closed)/(opened-closed))))),
                  flush=True)
            stopped.wait(max(0., .02 - (time.monotonic() - began)))
    finally:
        if bus.is_connected:
            try:
                bus.write('Torque_Enable', 'gripper', 0, num_retry=2)
                for register, value in previous_settings.items():
                    bus.write(register, 'gripper', value, normalize=False, num_retry=2)
            finally:
                bus.disconnect(disable_torque=False)


if __name__ == '__main__':
    run(*sys.argv[1:])
