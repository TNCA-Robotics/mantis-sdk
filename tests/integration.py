"""通过真实 UDS、伪终端和公共 C++ 客户端检查设备契约。"""
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from fake_firmware import Firmware

sys.path.insert(0, sys.argv[3])
import hardware_pb2 as pb


def check(condition, message):
    if not condition:
        raise AssertionError(message)


class Client:
    def __init__(self, path):
        self.socket = socket.socket(socket.AF_UNIX)
        self.socket.settimeout(4)
        self.socket.connect(str(path))
        self.n = 0

    def close(self):
        self.socket.close()

    def exact(self, n):
        data = b''
        while len(data) < n:
            more = self.socket.recv(n-len(data))
            if not more:
                raise EOFError()
            data += more
        return data

    def call(self, operation, **fields):
        self.n += 1
        envelope = pb.Envelope(schema_version=1, request_id=self.n)
        getattr(envelope.request, operation).CopyFrom(getattr(pb.Request(), operation).__class__(**fields))
        data = envelope.SerializeToString()
        # 分片头部覆盖流式 IPC 边界。
        encoded = struct.pack('!I', len(data))+data
        self.socket.sendall(encoded[:2])
        self.socket.sendall(encoded[2:])
        while True:
            size = struct.unpack('!I', self.exact(4))[0]
            reply = pb.Envelope.FromString(self.exact(size))
            if reply.HasField('response') and reply.request_id == self.n:
                return reply.response

    def state(self):
        return self.call('get_state').state


def wait_for(function, seconds=7):
    end = time.monotonic()+seconds
    last = None
    while time.monotonic() < end:
        last = function()
        if last:
            return last
        time.sleep(.02)
    raise AssertionError(f'等待条件超时，最后结果：{last}')


def wait_socket(path, process):
    def ready():
        check(process.poll() is None, 'hardwared 提前退出')
        if path.exists():
            return True
    wait_for(ready)


def main():
    daemon, cpp = sys.argv[1:3]
    firmware = Firmware()
    process = None
    with tempfile.TemporaryDirectory(prefix='mantis-', dir=Path(sys.argv[3])) as directory:
        folder = Path(directory)
        hardware = folder/'hardware.yaml'
        hardware.write_text('schema_version: 1\nlink3: 200\ngripper: gripper_a\ncamera: realsense_d405\nstartup_ready_pose_enabled: false\nsimulation: true\n')
        path = folder/'hardware.sock'
        args = [daemon, '--socket', str(path), '--serial', firmware.path, '--hardware', str(hardware)]
        try:
            process = subprocess.Popen(args)
            wait_socket(path, process)
            a, b = Client(path), Client(path)
            wait_for(lambda: a.state().phase == pb.READY)
            check(not firmware.pending, 'T608 未确认')
            info = a.call('get_device_info').device_info
            check(info.firmware == '1.0.0' and len(info.joint_limits) == 4, 'T606 类型不匹配')
            check(a.call('get_configuration_state').configuration.matches, '配置未匹配')
            check(a.call('get_activation_status').activation.state == pb.DISABLED, '激活状态错误')
            check(a.call('install_activation_authorization', authorization=b'a').result.code == pb.UNSUPPORTED, '激活接口结果错误')
            session = a.call('acquire_session', client='test', mode=pb.TRAJECTORY, ttl_ms=3000).session
            check(session, '未获取会话')
            check(b.call('acquire_session', client='other', mode=pb.SERVO, ttl_ms=500).result.code == pb.BUSY, '第二写会话未被拒绝')
            control = dict(session=session, sequence=1)
            check(b.call('write_joint_targets', control=control, mode=pb.TRAJECTORY, position=[0, 0, 1, 0], deadline_mono_ns=time.monotonic_ns()+200000000, speed_native=600, acceleration_native=20).result.code == pb.INVALID_SESSION, '会话未绑定连接')
            check(a.call('write_joint_targets', control=control, mode=pb.SERVO, position=[0, 0, 1, 0], deadline_mono_ns=time.monotonic_ns()+200000000).result.code == pb.MODE_MISMATCH, '模式不匹配未拒绝')
            control['sequence'] = 2
            check(a.call('write_joint_targets', control=control, mode=pb.TRAJECTORY, position=[99, 0, 1, 0], deadline_mono_ns=time.monotonic_ns()+200000000).result.code == pb.OUT_OF_RANGE, '越界目标未拒绝')
            control['sequence'] = 3
            check(a.call('write_joint_targets', control=control, mode=pb.TRAJECTORY, position=[0, 0, 2.618, 0], deadline_mono_ns=time.monotonic_ns()+200000000, speed_native=600, acceleration_native=20).result.code == pb.OK, '正常目标未接受')
            wait_for(lambda: any(c['T'] == 102 for c in firmware.commands))
            wait_for(lambda: any(c['T'] == 0 for c in firmware.commands))
            wait_for(lambda: a.state().phase == pb.CONTROLLED and a.state().fault.code == pb.OK)
            check(sum(c['T'] == 102 for c in firmware.commands) == 1, '恢复不得补发过期目标')
            check(a.call('release_session', session=session, sequence=4).result.code == pb.OK, '释放失败')
            # 只读客户端持续存在，控制会话结束不会关闭 hardwared。
            check(b.state().fresh, '只读客户端状态不新鲜')
            maintenance = a.call('acquire_session', client='maintenance', mode=pb.MAINTENANCE, ttl_ms=5000).session
            nonce = a.state().fault_nonce
            seq = 0
            def resume():
                nonlocal seq
                seq += 1
                result = a.call('reset_fault', control=dict(session=maintenance, sequence=seq), fault_nonce=nonce)
                return result.result.code == pb.OK
            wait_for(resume)
            a.call('release_session', session=maintenance, sequence=seq+1)
            wait_for(lambda: a.state().phase == pb.READY)
            result = subprocess.run([cpp, str(path)], timeout=10)
            check(result.returncode == 0, '公共 C++ 客户端检查失败')
            # 实例锁和串口独占覆盖同 socket 与不同 socket 的两个进程。
            second = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=3)
            check(second.returncode != 0, '实例锁未排他')
            other = folder/'other'
            other.mkdir(mode=0o700)
            contender = subprocess.Popen([daemon, '--socket', str(other/'hardware.sock'), '--serial', firmware.path, '--hardware', str(hardware)])
            try:
                wait_socket(other/'hardware.sock', contender)
                c = Client(other/'hardware.sock')
                time.sleep(.2)
                check(c.state().phase == pb.DISCONNECTED, '第二实例取得串口')
                c.close()
            finally:
                contender.terminate(); contender.wait(timeout=3)
            firmware.freeze = True
            wait_for(lambda: not b.state().fresh)
            firmware.freeze = False
            a.close(); b.close()
            # 主机重连不重复主机启动姿态，固件的一次性确认保留。
            count = sum(c['T'] == 608 for c in firmware.commands)
            process.terminate(); process.wait(timeout=3)
            firmware.stopped = False
            process = subprocess.Popen(args)
            wait_socket(path, process)
            c = Client(path)
            wait_for(lambda: c.state().phase == pb.READY)
            check(sum(c['T'] == 608 for c in firmware.commands) == count, '重连重复初始化握手')
            # 不兼容 schema 返回结构化错误。
            c.n += 1
            packet = pb.Envelope(schema_version=9, request_id=c.n)
            packet.request.get_state.SetInParent()
            data = packet.SerializeToString();c.socket.sendall(struct.pack('!I', len(data))+data)
            response = pb.Envelope.FromString(c.exact(struct.unpack('!I', c.exact(4))[0]))
            check(response.response.result.code == pb.INCOMPATIBLE, 'schema 未拒绝')
            c.close()
            process.terminate();process.wait(timeout=3);process = None
            firmware.stopped = False
            # SDK 启动并只回收自有实例。
            result = subprocess.run([cpp, str(path), daemon, str(hardware), firmware.path], timeout=12)
            check(result.returncode == 0 and not path.exists(), '按需子进程生命周期错误')
        finally:
            if process is not None and process.poll() is None:
                process.terminate(); process.wait(timeout=3)
            firmware.close()
    print('串口、IPC 与 C++ 客户端检查完成')


if __name__ == '__main__':
    main()
