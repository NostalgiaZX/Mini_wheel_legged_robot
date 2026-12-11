"""由 SolidWorks 导出的 URDF 的右侧链镜像生成 MJCF。

用法: python -I gen_mjcf.py <urdf_extract 目录> <输出 mjcf 目录>

坐标变换(URDF -> MJCF): 新 = (旧z, 旧x, 旧y), 即 X 朝前、Y 朝左、Z 朝上。
左侧 = 右侧沿旧 x 取反(镜像); 铰链轴为赝矢量, 镜像后轴向量不变,
这样"左右同样的关节值 = 镜像姿态", 且正方向 = 内角增大(已按右前/右后几何验证)。
"""
import sys
from pathlib import Path

import numpy as np
import trimesh

src, out = Path(sys.argv[1]), Path(sys.argv[2])
(out / "assets").mkdir(parents=True, exist_ok=True)

P = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)  # new = P @ old
MIR = np.diag([-1.0, 1, 1])


def tv(v, mirror=False):
    v = np.asarray(v, float)
    if mirror:
        v = MIR @ v
    return P @ v


def tinertia(I, mirror=False):
    I = np.asarray(I, float)
    if mirror:
        I = MIR @ I @ MIR.T
    return P @ I @ P.T


def fmt(v):
    return " ".join(f"{x:.8g}" for x in v)


# (urdf link 名前缀, 英文名, 父, 关节名, 关节 pos(旧), 轴(旧), 是否有 mesh 在自身原点)
# 右侧链数据: 质量/惯量/质心从 URDF 读取
import xml.etree.ElementTree as ET

root = ET.parse(src / "robot.urdf").getroot()
links = {}
for l in root.findall("link"):
    inn = l.find("inertial")
    if inn is None:
        continue
    o = [float(x) for x in inn.find("origin").get("xyz").split()]
    m = float(inn.find("mass").get("value"))
    i = inn.find("inertia")
    g = {k: float(i.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}
    I = np.array([[g["ixx"], g["ixy"], g["ixz"]],
                  [g["ixy"], g["iyy"], g["iyz"]],
                  [g["ixz"], g["iyz"], g["izz"]]])
    links[l.get("name")] = (o, m, I)
joints = {}
for j in root.findall("joint"):
    joints[j.get("name")] = (
        [float(x) for x in j.find("origin").get("xyz").split()],
        [float(x) for x in j.find("axis").get("xyz").split()] if j.find("axis") is not None else None,
    )


def L(prefix):
    for k in links:
        if k.startswith(prefix + "_"):
            return k
    raise KeyError(prefix)


def J(prefix):
    for k in joints:
        if k.startswith(prefix + "_"):
            return joints[k]
    raise KeyError(prefix)


# 右侧链: (名, link 前缀, 父名, joint 前缀)
CHAIN = [
    ("front_active", "link6", "base", "joint6"),
    ("front_follower", "link8", "front_active", "joint8"),
    ("wheel", "link10", "front_follower", "joint10"),
    ("back_active", "link7", "base", "joint7"),
    ("back_follower", "link9", "back_active", "joint9"),
]


def save_mesh(prefix, name, mirror):
    f = next(src.joinpath("meshes").glob(prefix + "_*.stl"))
    m = trimesh.load(f)
    A = P @ (MIR if mirror else np.eye(3))
    m.vertices = m.vertices @ A.T
    if np.linalg.det(A) < 0:
        m.invert()
    m.export(out / "assets" / f"{name}.stl")


# base mesh
save_mesh("base", "base", False)
bo, bm, bI = links[L("base")]

assets = ['    <mesh name="base" file="base.stl"/>']
for side, mirror in (("r", False), ("l", True)):
    for name, lp, _, _ in CHAIN:
        save_mesh(lp, f"{side}_{name}", mirror)
        assets.append(f'    <mesh name="{side}_{name}" file="{side}_{name}.stl"/>')


def body_xml(side, mirror, name, lp, jp, depth):
    ind = "  " * depth
    lo, m, I = links[L(lp)]
    jo, ax = J(jp)
    full = f"{side}_{name}"
    jname = {
        "front_active": f"leg_{side}_front",
        "back_active": f"leg_{side}_back",
        "front_follower": f"leg_{side}_front_passive",
        "back_follower": f"leg_{side}_back_passive",
        "wheel": f"wheel_{side}",
    }[name]
    Ii = tinertia(I, mirror)
    fi = [Ii[0, 0], Ii[1, 1], Ii[2, 2], Ii[0, 1], Ii[0, 2], Ii[1, 2]]
    s = [f'{ind}<body name="{full}" pos="{fmt(tv(jo, mirror))}">']
    jattr = 'damping="0.0005" armature="0.0001"'
    if name == "wheel":
        jattr = 'damping="0.001" armature="0.0005"'
    if name.endswith("_active"):
        # 舵机限位(注意 compiler angle="degree", range 单位是度): 实测几何内角 = 120° + q(q=0 时主动杆自 URDF 零位外张 30°); 内角 90°~150° => q ∈ [-30°, +30°]
        jattr += ' range="-30 30"'
    s.append(f'{ind}  <joint name="{jname}" type="hinge" axis="{fmt(tv(ax))}" {jattr}/>')
    s.append(f'{ind}  <inertial pos="{fmt(tv(lo, mirror))}" mass="{m:.8g}" fullinertia="{fmt(fi)}"/>')
    s.append(f'{ind}  <geom type="mesh" mesh="{full}" contype="0" conaffinity="0" group="1" rgba="0.8 0.8 0.85 1"/>')
    if name == "wheel":
        # 轮盘: 半径 28mm, 宽 44mm, 圆心在旧 x = -0.033 (右) / +0.033 (左)
        c = tv([0.0 - 0.033, 0, 0], mirror)
        s.append(f'{ind}  <geom name="{full}_col" type="cylinder" size="0.028 0.022" pos="{fmt(c)}" '
                 f'euler="90 0 0" friction="1.2 0.005 0.0001" condim="3" group="3" rgba="0.2 0.2 0.2 1"/>')
    return s


def emit_chain(side, mirror):
    byname = {c[0]: c for c in CHAIN}
    lines = []

    def rec(parent, depth):
        for name, lp, par, jp in CHAIN:
            if par != parent:
                continue
            b = body_xml(side, mirror, name, lp, jp, depth)
            lines.extend(b)
            rec(name, depth + 1)
            lines.append("  " * depth + "</body>")

    rec("base", 3)
    return lines


body = []
for side, mirror in (("r", False), ("l", True)):
    body += emit_chain(side, mirror)

# 闭环: 后从动杆末端 = 轮心。link9 坐标系下的轮心(旧)
wo, _ = J("joint10")[0], None
f6, f8 = J("joint6")[0], J("joint8")[0]
j7, j9 = J("joint7")[0], J("joint9")[0]
wheel_world = np.array(f6) + np.array(f8) + np.array(wo)
link9_world = np.array(j7) + np.array(j9)
anchor_old = wheel_world - link9_world
eq = []
for side, mirror in (("r", False), ("l", True)):
    eq.append(f'    <connect name="{side}_loop" body1="{side}_back_follower" body2="{side}_wheel" '
              f'anchor="{fmt(tv(anchor_old, mirror))}"/>')

# 轮的 connect: body2 anchor 自动由 qpos0 推出; 同时要保证 anchor 是轮心(轮原点)
base_inertia = tinertia(bI)
bfi = [base_inertia[0, 0], base_inertia[1, 1], base_inertia[2, 2],
       base_inertia[0, 1], base_inertia[0, 2], base_inertia[1, 2]]

xml = f"""<mujoco model="mini_wheel_legged">
  <compiler angle="degree" meshdir="assets" autolimits="true"/>
  <option timestep="0.002" integrator="implicit"/>
  <asset>
{chr(10).join(assets)}
  </asset>
  <worldbody>
    <body name="base" pos="0 0 0.12">
      <freejoint name="root"/>
      <inertial pos="{fmt(tv(bo))}" mass="{bm:.8g}" fullinertia="{fmt(bfi)}"/>
      <geom type="mesh" mesh="base" contype="1" conaffinity="1" group="1" rgba="0.9 0.9 0.9 1"/>
      <site name="imu" pos="0 0 0"/>
{chr(10).join(body)}
    </body>
  </worldbody>
  <!-- 五连杆闭环: 轮(r_wheel/l_wheel)挂在前从动杆下(关节 wheel_*); 后从动杆通过 connect 钉在轮心, 闭合后每侧只剩 2 个自由度 -->
  <equality>
{chr(10).join(eq)}
  </equality>
</mujoco>
"""
(out / "robot.xml").write_text(xml)
print("wrote", out / "robot.xml", "anchor(old, link9 frame)=", anchor_old)
