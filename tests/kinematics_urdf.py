"""用当前 Xacro 展开的 URDF、独立齐次矩阵和标量方程交叉核对 C ABI。"""
import argparse
import ctypes as ct
import itertools
import math
import os
from pathlib import Path
import random
import subprocess
import tempfile
import xml.etree.ElementTree as ET


class Pose(ct.Structure):
    _fields_ = [('position', ct.c_double * 3), ('rotation', ct.c_double * 9)]


class Limits(ct.Structure):
    _fields_ = [('lower', ct.c_double * 3), ('upper', ct.c_double * 3)]


class Solutions(ct.Structure):
    _fields_ = [('count', ct.c_uint32), ('joints', (ct.c_double * 3) * 8)]


Vector = ct.c_double * 3


def multiply(a, b):
    return [[sum(x * y for x, y in zip(row, col)) for col in zip(*b)] for row in a]


def rotation(axis, angle):
    # Rodrigues 公式独立处理 URDF 中给出的旋转轴。
    norm = math.sqrt(sum(v * v for v in axis))
    x, y, z = (v / norm for v in axis)
    c, s, v = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [[c+x*x*v, x*y*v-z*s, x*z*v+y*s],
            [y*x*v+z*s, c+y*y*v, y*z*v-x*s],
            [z*x*v-y*s, z*y*v+x*s, c+z*z*v]]


def homogeneous(r, p):
    return [row + [v] for row, v in zip(r, p)] + [[0, 0, 0, 1]]


def origin(xyz, rpy):
    r = multiply(rotation([0, 0, 1], rpy[2]),
                 multiply(rotation([0, 1, 0], rpy[1]), rotation([1, 0, 0], rpy[0])))
    return homogeneous(r, xyz)


def chain_from_urdf(xml, prefix):
    root = ET.fromstring(xml)
    by_child = {j.find('child').attrib['link']: j for j in root.findall('joint')}
    chain, child = [], prefix + 'tool_0'
    while child != prefix + 'base_link':
        joint = by_child[child]
        chain.insert(0, joint)
        child = joint.find('parent').attrib['link']
    assert [j.attrib['name'][len(prefix):] for j in chain] == ['joint_1', 'joint_2', 'joint_3', 'tool_0_joint']
    result = []
    for joint in chain:
        attrs = joint.find('origin').attrib
        value = {'xyz': list(map(float, attrs.get('xyz', '0 0 0').split())),
                 'rpy': list(map(float, attrs.get('rpy', '0 0 0').split())),
                 'type': joint.attrib['type']}
        if value['type'] != 'fixed':
            assert value['type'] == 'revolute'
            value['axis'] = list(map(float, joint.find('axis').attrib['xyz'].split()))
            value['limits'] = [float(joint.find('limit').attrib[key]) for key in ('lower', 'upper')]
        result.append(value)
    return result


def urdf_forward(chain, joints):
    transform = origin([0, 0, 0], [0, 0, 0])
    movable = iter(joints)
    for joint in chain:
        transform = multiply(transform, origin(joint['xyz'], joint['rpy']))
        if joint['type'] != 'fixed':
            transform = multiply(transform, homogeneous(rotation(joint['axis'], next(movable)), [0, 0, 0]))
    return transform


def scalar_forward(chain, joints):
    # 从完整关节变换展开的独立标量方程，保留两个平面内偏移和 tool_0 的侧向偏移。
    q1, q2, q3 = joints
    ax, ay, _ = chain[2]['xyz']
    bx, by, d = chain[3]['xyz']
    phi = q2 + q3
    local_x = ax*math.cos(q2) - ay*math.sin(q2) - by*math.cos(phi) - bx*math.sin(phi)
    local_y = ax*math.sin(q2) + ay*math.cos(q2) - by*math.sin(phi) + bx*math.cos(phi)
    s, c = math.sin(q1), math.cos(q1)
    p = [c*local_y - s*d, s*local_y + c*d, chain[0]['xyz'][2]+local_x]
    r = [[-s, -c*math.cos(phi), c*math.sin(phi)],
         [c, -s*math.cos(phi), s*math.sin(phi)],
         [0, math.sin(phi), math.cos(phi)]]
    return homogeneous(r, p)


def near(a, b, tolerance=2e-11):
    assert abs(a-b) <= tolerance, (a, b, abs(a-b))


def bind(library):
    lib = ct.CDLL(str(library))
    lib.mantis_kinematics_joint_limits.argtypes = [ct.c_uint32, ct.POINTER(Limits)]
    lib.mantis_kinematics_fk_with_insertion.argtypes = [ct.c_uint32, ct.c_double, ct.POINTER(ct.c_double), ct.POINTER(Pose)]
    lib.mantis_kinematics_ik_all_with_insertion.argtypes = [ct.c_uint32, ct.c_double, ct.POINTER(ct.c_double), ct.POINTER(Solutions)]
    lib.mantis_kinematics_ik_with_insertion.argtypes = [ct.c_uint32, ct.c_double, ct.POINTER(ct.c_double), ct.POINTER(ct.c_double), ct.POINTER(ct.c_double)]
    for name in ('joint_limits', 'fk_with_insertion', 'ik_all_with_insertion', 'ik_with_insertion'):
        getattr(lib, 'mantis_kinematics_' + name).restype = ct.c_uint32
    return lib


def verify(lib, chain, mm, insertion):
    limits = Limits()
    assert lib.mantis_kinematics_joint_limits(mm, ct.byref(limits)) == 0
    for i, joint in enumerate(chain[:3]):
        near(limits.lower[i], joint['limits'][0], 1e-15)
        near(limits.upper[i], joint['limits'][1], 1e-15)
    rng = random.Random(mm)
    samples = list(itertools.product(*[[limits.lower[i], 0.0, limits.upper[i]] for i in range(3)]))
    samples += [tuple(rng.uniform(limits.lower[i], limits.upper[i]) for i in range(3)) for _ in range(500)]
    a = chain[2]['xyz']
    b = chain[3]['xyz']
    straight = math.atan2(a[1], a[0]) - math.atan2(b[0], -b[1])
    tangent = -math.atan2(a[1] + b[0], a[0] - b[1])
    samples += [(0.7, 0.2, straight), (0.7, tangent, 0.0)]
    max_position_error, max_rotation_error, solution_count = 0.0, 0.0, 0
    for joints in samples:
        urdf = urdf_forward(chain, joints)
        scalar = scalar_forward(chain, joints)
        pose, q = Pose(), Vector(*joints)
        assert lib.mantis_kinematics_fk_with_insertion(mm, insertion, q, ct.byref(pose)) == 0
        for i in range(3):
            near(pose.position[i], urdf[i][3])
            near(scalar[i][3], urdf[i][3])
            max_position_error = max(max_position_error, abs(pose.position[i]-urdf[i][3]))
            for j in range(3):
                near(pose.rotation[3*i+j], urdf[i][j])
                near(scalar[i][j], urdf[i][j])
                max_rotation_error = max(max_rotation_error, abs(pose.rotation[3*i+j]-urdf[i][j]))
        # 逆解目标来自独立 URDF 计算，不使用库内 FK 输出构造目标。
        target = Vector(*(urdf[i][3] for i in range(3)))
        solutions = Solutions()
        assert lib.mantis_kinematics_ik_all_with_insertion(mm, insertion, target, ct.byref(solutions)) == 0, (mm, joints)
        assert 1 <= solutions.count <= 8
        candidates = [list(solutions.joints[i]) for i in range(solutions.count)]
        assert candidates == sorted(candidates)
        for answer in candidates:
            solution_count += 1
            for i in range(3):
                assert limits.lower[i] <= answer[i] <= limits.upper[i]
            actual = urdf_forward(chain, answer)
            for i in range(3):
                near(actual[i][3], target[i], 2e-10)
        answer = Vector()
        assert lib.mantis_kinematics_ik_with_insertion(mm, insertion, target, q, answer) == 0
        for i in range(3):
            near(answer[i], joints[i], 2e-6)
        # 任意参考角下选择实际关节距离最小的可行分支。
        seed = [rng.uniform(limits.lower[i], limits.upper[i]) for i in range(3)]
        assert lib.mantis_kinematics_ik_with_insertion(mm, insertion, target, Vector(*seed), answer) == 0
        cost = lambda candidate: sum((s-v)**2 for s, v in zip(seed, candidate))
        near(cost(answer), min(map(cost, candidates)), 1e-12)
    print(f'Link3 {mm} mm，插入 {insertion} mm：{len(samples)} 组位姿、{solution_count} 个逆解；位置最大误差 {max_position_error:.3g} m，旋转元素最大误差 {max_rotation_error:.3g}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True, type=Path)
    parser.add_argument('--description', required=True, type=Path)
    parser.add_argument('--xacro', required=True)
    parser.add_argument('--work-dir', required=True, type=Path)
    args = parser.parse_args()
    description = args.description.resolve()
    lib = bind(args.library.resolve())
    # 临时 ament 索引确保 $(find mantis_description) 指向当前源码，而非其他工作区的安装副本。
    with tempfile.TemporaryDirectory(prefix='kinematics-urdf-', dir=args.work_dir.resolve()) as folder:
        prefix = Path(folder)
        packages = prefix / 'share/ament_index/resource_index/packages'
        packages.mkdir(parents=True)
        (packages / 'mantis_description').touch()
        (prefix / 'share/mantis_description').symlink_to(description, target_is_directory=True)
        environment = os.environ.copy()
        environment['AMENT_PREFIX_PATH'] = str(prefix) + os.pathsep + environment.get('AMENT_PREFIX_PATH', '')
        for mm, insertion in itertools.product((140, 200), (0.0, 7.5, 13.25)):
            chains = []
            for gripper in ('gripper_a', 'legacy_gripper'):
                command = [args.xacro, str(description / 'urdf/mantis.urdf.xacro'), 'prefix:=verify_', f'link3:={mm}', f'link3_insertion_mm:={insertion}', f'gripper:={gripper}', 'camera:=none']
                expanded = subprocess.run(command, env=environment, check=True, stdout=subprocess.PIPE, text=True).stdout
                root = ET.fromstring(expanded)
                tube = root.find("link[@name='verify_link_3_tube_visual']/visual")
                length = (mm - insertion) / 1000.0
                near(float(tube.find('geometry/cylinder').attrib['length']), length)
                near(float(tube.find('origin').attrib['xyz'].split()[1]) + length / 2, -0.035623088)
                chains.append(chain_from_urdf(expanded, 'verify_'))
            assert chains[0] == chains[1], 'tool_0 主链随夹爪分支改变'
            verify(lib, chains[0], mm, insertion)


if __name__ == '__main__':
    main()
