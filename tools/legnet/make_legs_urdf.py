#!/usr/bin/env python3
# 다리 로봇 URDF 두 개(정답 = 회색, 신경망 = 파랑)와 바닥(60 m, 1 m 눈금)을 만든다: python3 make_legs_urdf.py ../../Data/Object/legnet
# 좌표: x 앞, y 왼쪽, z 위. 치수는 Core/src/CSimul/LegWalk.cpp 와 같아야 한다.
# 관절 축은 표의 부호(엉덩이 앞뒤 + = 앞으로, 무릎 + = 굽힘, 발목 앞뒤 + = 발끝 위로)와 같게 잡는다.
# 한계는 넓게(±180도) 둔다: 신경망이 내는 이상한 각도(거꾸로 꺾인 무릎 등)를 잘라 내지 않고 그대로 보기 위해서다.
import os, sys

LINK = '''  <link name="{n}">
    <inertial><origin xyz="{x} 0 {z}"/><mass value="1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
{v}  </link>
'''
def vis(geo, xyz='0 0 0', mat='body', rpy='0 0 0'):
    return f'    <visual><origin xyz="{xyz}" rpy="{rpy}"/><geometry>{geo}</geometry><material name="{mat}"/></visual>\n'
box = lambda a, b, c: f'<box size="{a} {b} {c}"/>'
cyl = lambda r, l: f'<cylinder radius="{r}" length="{l}"/>'
def joint(n, p, c, xyz, axis):
    return f'  <joint name="{n}" type="revolute"><parent link="{p}"/><child link="{c}"/><origin xyz="{xyz}"/><axis xyz="{axis}"/><limit lower="-3.1416" upper="3.1416" effort="100" velocity="30"/></joint>\n'
SIDE = '1.5707963 0 0'   # 옆으로 누운 원통 (y 축 관절 모양)

def robot(name, colors):
    o = f'<?xml version="1.0"?>\n<!-- tools/legnet/make_legs_urdf.py 가 만든다. 직접 고치지 말 것 -->\n<robot name="{name}">\n'
    for m, c in zip((f'{name}_body', f'{name}_joint', f'{name}_right'), colors): o += f'  <material name="{m}"><color rgba="{c} 1"/></material>\n'
    B, J, R = f'{name}_body', f'{name}_joint', f'{name}_right'
    o += LINK.format(n='pelvis', x=0, z=0.03, v=vis(box(0.14, 0.26, 0.1), '0 0 0.05', B))
    for s, y, M in (('l', 0.1, B), ('r', -0.1, R)):
        o += LINK.format(n=s + '_hip1', x=0, z=0, v=vis(cyl(0.035, 0.03), '0 0 0.015', J)) + joint(s + '_hip_yaw', 'pelvis', s + '_hip1', f'0 {y} -0.03', '0 0 1')
        o += LINK.format(n=s + '_hip2', x=0, z=0, v=vis('<sphere radius="0.05"/>', mat=J)) + joint(s + '_hip_roll', s + '_hip1', s + '_hip2', '0 0 0', '1 0 0')
        o += LINK.format(n=s + '_thigh', x=0, z=-0.21, v=vis(box(0.08, 0.07, 0.34), '0 0 -0.21', M)) + joint(s + '_hip_pitch', s + '_hip2', s + '_thigh', '0 0 0', '0 -1 0')
        o += LINK.format(n=s + '_shin', x=0, z=-0.21, v=vis(cyl(0.045, 0.09), mat=J, rpy=SIDE) + vis(box(0.06, 0.055, 0.34), '0 0 -0.21', M)) + joint(s + '_knee', s + '_thigh', s + '_shin', '0 0 -0.42', '0 1 0')
        o += LINK.format(n=s + '_ankle', x=0, z=0, v=vis(cyl(0.032, 0.075), mat=J, rpy=SIDE)) + joint(s + '_ankle_pitch', s + '_shin', s + '_ankle', '0 0 -0.42', '0 -1 0')
        o += LINK.format(n=s + '_foot', x=0.05, z=-0.06, v=vis(box(0.22, 0.09, 0.045), '0.05 0 -0.0575', M)) + joint(s + '_ankle_roll', s + '_ankle', s + '_foot', '0 0 0', '1 0 0')
    return o + '</robot>\n'

for name, colors in (('legs_truth', ('0.62 0.64 0.68', '0.25 0.26 0.3', '0.42 0.44 0.48')), ('legs_net', ('0.15 0.49 0.88', '0.25 0.26 0.3', '0.96 0.45 0.19'))):
    with open(os.path.join(sys.argv[1], name + '.urdf'), 'w', encoding='utf-8') as f: f.write(robot(name, colors))

half = 30
o = '<?xml version="1.0"?>\n<!-- tools/legnet/make_legs_urdf.py 가 만든다. 직접 고치지 말 것 -->\n<robot name="legs_floor">\n  <material name="floor_plate"><color rgba="0.30 0.32 0.36 1"/></material>\n  <material name="floor_line"><color rgba="0.62 0.65 0.70 1"/></material>\n  <link name="floor">\n'
o += vis(box(2 * half, 2 * half, 0.02), '0 0 -0.012', 'floor_plate')
for i in range(-half, half + 1):
    o += vis(box(0.02, 2 * half, 0.004), f'{i} 0 -0.003', 'floor_line') + vis(box(2 * half, 0.02, 0.004), f'0 {i} -0.003', 'floor_line')
with open(os.path.join(sys.argv[1], 'floor.urdf'), 'w', encoding='utf-8') as f: f.write(o + '  </link>\n</robot>\n')
