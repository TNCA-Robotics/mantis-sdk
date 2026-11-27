"""json-v1 伪终端设备夹具，按固件端点向量模拟反馈和串口带宽。"""
import json
import math
import os
import pty
import select
import threading
import time


class Firmware:
    def __init__(self, legacy=False, pending=True, sample_period=0.02):
        self.sample_period = sample_period
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.legacy = legacy
        self.pending = pending
        self.stopped = False
        self.startup = 2
        self.source = 'serial'
        self.task_phase = 5
        self.torque = True
        self.n = 1
        self.sample_ms = 1
        self.q = [0., 0., 2.618, 0.]
        self.target = self.q[:]
        self.commands = []
        self.freeze = False
        self.silent = False
        self.invalid = False
        self.drop_handshake = False
        self.malformed = False
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)

    def info(self):
        pi = math.pi
        return dict(T=606, ok=True, code='OK', product='Mantis', firmware='1.0.0',
                    protocol='json-v1', mapping='mantis-urdf-v1', build='fixture',
                    startup=self.startup, host_init_pending=self.pending,
                    active_gripper_profile='LEGACY_GRIPPER_V1' if self.legacy else 'GRIPPER_A_V1',
                    stored_gripper_profile=None, restart_required=False, source=self.source,
                    capabilities=['joint_rad', 'raw5', 'host_init_handshake'],
                    joint_limits=[[-pi, pi], [-pi/2, pi/2], [-pi/4, pi], [0, 1.5 if self.legacy else 2.15]],
                    raw_limits=[[0, 4095], [1023, 3071], [1023, 3071], [512, 3071], [1070, 2048] if self.legacy else [1699, 3200]],
                    max_frame=768, baud=115200, speed_max=4096, acc_max=254, jog_timeout_ms=250)

    def detailed(self):
        now = self.sample_ms
        # 夹具中的 raw 只用于检查解析和单位；生产库的换算权威始终在固件。
        tick = 2*math.pi/4096
        raw = [round(2047-self.q[0]/tick), round(2047+self.q[1]/tick), round(2047-self.q[1]/tick), round(1024+self.q[2]/tick), round(2048-self.q[3]/tick) if self.legacy else round(3200-self.q[3]*1501/2.15)]
        servos = [dict(id=i+11, online=not self.invalid, position=raw[i], speed=0,
                       load=0, current_raw=10, current_ma=65, voltage_raw=120,
                       temperature_c=32, mode=0, torque=int(self.torque), sample_ms=now,
                       diagnostic_ms=now, diagnostics_ok=True) for i in range(5)]
        return dict(T=1041, ok=True, code='OK', product='Mantis', mapping='mantis-urdf-v1',
                    active_gripper_profile=self.info()['active_gripper_profile'],
                    sample_start_ms=now, sample_end_ms=now, age_ms=0,
                    startup=self.startup, phase='ready', fault='none', fault_servo=0,
                    source=self.source, stopped=self.stopped, restarting=False, storage_busy=False,
                    storage_code='OK', storage_command=0,
                    task=dict(name='boot', phase=self.task_phase, step=0, code='OK', boot=True),
                    servos=servos, torque_enabled=[self.torque]*4, replay_joints=self.q[:],
                    power_ok=True, voltage_v=12, current_ma=100, power_age_ms=0)

    def fast(self):
        q = ','.join('null' if self.invalid else f'{q:.4f}' for q in self.q)
        return f'{{"T":1051,"n":{self.n},"age":0,"v":{0 if self.invalid else 1},"q":[{q}],"on":{27 if self.invalid else 31},"se":{"null" if self.invalid else 0},"g":0}}\r\n'.encode()

    def handle(self, c):
        self.commands.append(c)
        t = c['T']
        if self.silent:
            return b''
        response = dict(T=t, ok=True, code='OK')
        if t == 606:
            response = self.info()
        elif t == 104:
            response = self.detailed()
        elif t == 105:
            return b'{"T":1051,"n":"bad"}\r\n' if self.malformed else self.fast()
        elif t == 102:
            if self.stopped or self.source != 'serial' or self.task_phase in (1, 2, 3):
                response.update(ok=False, code='E_STOPPED' if self.stopped else 'E_CONTROL_SOURCE')
            else:
                self.target = [c[k] for k in ('base', 'shoulder', 'elbow', 'hand')]
                return b''
        elif t == 608:
            self.pending = False
            if self.drop_handshake:
                return b''
            response['host_init_pending'] = False
        elif t == 0:
            self.stopped = True
            self.target = self.q[:]
        elif t == 999:
            self.stopped = False
        elif t == 210:
            self.torque = bool(c['cmd'])
        elif t == 607:
            response.update(stored_gripper_profile=c['gripper_profile'], restart_required=True)
        elif t == 409:
            self.source = 'web' if c['cmd'] else 'serial'
        else:
            response.update(ok=False, code='E_UNSUPPORTED')
        return json.dumps(response, separators=(',', ':')).encode()+b'\r\n'

    def run(self):
        os.set_blocking(self.master, False)
        buffer = b''
        output = bytearray(b'ets ESP32 ROM startup\r\n')
        last_sample = time.monotonic()
        last_output = last_sample
        credit = 0
        while self.running:
            now = time.monotonic()
            if now-last_sample >= self.sample_period:
                if not self.freeze:
                    self.n = (self.n+1) & 0xffffffff
                    self.sample_ms += round(self.sample_period * 1000)
                    self.q = [p+max(-.04, min(.04, t-p)) for p, t in zip(self.q, self.target)]
                last_sample = now
            credit = min(256, credit+(now-last_output)*11520)
            last_output = now
            readable, _, _ = select.select([self.master], [], [], .001)
            if readable:
                try:
                    data = os.read(self.master, 4096)
                    buffer += data
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        try:
                            c = json.loads(line)
                            if isinstance(c, dict) and 'T' in c:
                                output.extend(self.handle(c))
                        except (ValueError, KeyError):
                            pass
                except OSError:
                    pass
            if output and credit >= 1:
                try:
                    count = os.write(self.master, output[:min(int(credit), 64)])
                    del output[:count]
                    credit -= count
                except OSError:
                    pass


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy', action='store_true')
    args = parser.parse_args()
    firmware = Firmware(legacy=args.legacy)
    print(firmware.path, flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        firmware.close()
