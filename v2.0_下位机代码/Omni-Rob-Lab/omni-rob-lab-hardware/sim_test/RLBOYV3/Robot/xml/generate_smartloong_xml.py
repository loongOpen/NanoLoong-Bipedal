#!/usr/bin/env python3
"""将 SmartLoong_mini URDF 转换为 rl_boy 风格的 MuJoCo MJCF。

运行方式：
    cd resources/robots/SmartLoong_mini/xml
    python generate_smartloong_xml.py

输出（与 RL_BOY 目录结构对齐）：
    - smartloong_full.xml : MuJoCo 自动保存的完整模型（含地板）
    - smartloong_o.xml    : 仅机器人本体，可被 world.xml include
    - dependencies.xml    : SmartLoong 网格依赖
    - scene.xml           : 场景（地板、灯光、视觉参数）
    - world.xml           : 平地验证场景
    - world_stairs.xml    : 楼梯地形验证场景
    - world_terrain.xml   : 渐进式训练地形（起伏、障碍、坡道）
"""

from __future__ import annotations

import os
import re
import sys


# ── 关节配置 ────────────────────────────────────────────────────────────────
# sim2sim_smartloong.py 与训练环境只控制这 10 个腿部关节
LEG_JOINTS: tuple[str, ...] = (
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_foot_pitch_link",      # URDF 中左踝 joint 名比较特殊
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_foot_pitch_joint",
)

# 电机扭矩限制（与训练 config 中 PD 刚度大致匹配）
LEG_TORQUE_LIMITS: tuple[float, ...] = (
    20.0, 18.0, 18.0, 20.0, 15.0,
    20.0, 18.0, 18.0, 20.0, 15.0,
)


def import_official_mujoco():
    """Import the site-packages MuJoCo module, not a local ./mujoco folder."""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(script_dir))))
    removed_paths: list[str] = []
    for path in ("", script_dir, project_root):
        if path in sys.path:
            sys.path.remove(path)
            removed_paths.append(path)
    try:
        import mujoco
    finally:
        for path in reversed(removed_paths):
            sys.path.insert(0, path)
    return mujoco


mujoco = import_official_mujoco()


def extract_base_body(xml: str) -> str:
    """从 MuJoCo 自动保存的完整 XML 中，提取 base_link 机器人本体。"""
    start = xml.find('<body name="base_link"')
    if start < 0:
        raise ValueError("Cannot find base_link body in generated XML")

    # 从 <body name="base_link" 开始，匹配到对应 </body>
    depth = 0
    i = start
    end = -1
    while i < len(xml):
        if xml.startswith("<body", i):
            depth += 1
            i += 5
        elif xml.startswith("</body>", i):
            depth -= 1
            if depth == 0:
                end = i + len("</body>")
                break
            i += 7
        else:
            i += 1
    if end < 0:
        raise ValueError("Cannot find matching </body> for base_link")

    body_xml = xml[start:end]
    # 去掉 worldbody 缩进（保留 body 内部结构）
    lines = body_xml.splitlines()
    return "\n".join(lines)


def build_robot_include(base_body_xml: str) -> str:
    """把 base_link body 包装成 <mujocoinclude> 文件，并加入 imu site。"""
    # 在 base_link 第一行末尾插入 imu site（紧跟在 base_link 开标签后）
    first_newline = base_body_xml.find("\n")
    if first_newline < 0:
        raise ValueError("base_link body has no newline")

    head = base_body_xml[:first_newline]
    tail = base_body_xml[first_newline:]
    imu_site = '        <site name="imu" size="0.01" pos="0 0 0"/>'
    return f'''<mujocoinclude>
{head}
{imu_site}{tail}
</mujocoinclude>
'''


def build_dependencies_xml(mesh_names: list[str]) -> str:
    """生成 dependencies.xml，列出 SmartLoong 所有 mesh。"""
    mesh_entries = "\n".join(
        f'        <mesh name="{name}" file="{name}.STL" />' for name in mesh_names
    )
    return f'''<mujocoinclude>
    <compiler angle="radian" inertiafromgeom="auto" inertiagrouprange="4 5" meshdir="../meshes/"/>
    <asset>
{mesh_entries}

        <texture name="texplane" type="2d" builtin="checker" rgb1=".2 .3 .4" rgb2=".1 0.15 0.2"
        width="512" height="512" mark="cross" markrgb=".8 .8 .8"/>
        <texture name="texplane2" type="2d" builtin="checker" rgb1="1 0.3137 0.1843" rgb2="0.0 0.30196 0.38039"
        width="512" height="512" mark="cross" markrgb=".8 .8 .8"/>

        <material name="matplane" reflectance="0." texture="texplane" texrepeat="1 1" texuniform="true"/>
        <material name="matplane2" reflectance="0.1" texture="texplane2" texrepeat="1 1" texuniform="true"/>
    </asset>

</mujocoinclude>
'''


def build_scene_xml() -> str:
    """生成 scene.xml（地板在 z=0，与 URDF 导出时的默认地平面对齐）。"""
    return '''<mujocoinclude>
    <option timestep='0.001' iterations="50" tolerance="1e-10" solver="Newton" jacobian="dense" cone="elliptic"/>

    <asset>
        <texture type="skybox" builtin="gradient" rgb1=".3 .5 .7" rgb2="0 0 0" width="512" height="512"/>
        <texture name="grid" type="2d" builtin="checker" width="512" height="512" rgb1=".1 .2 .3" rgb2=".2 .3 .4"/>
        <material name="grid" texture="grid" texrepeat="1 1" texuniform="true" reflectance=".2"/>
    </asset>

    <visual>
        <map fogstart="1.5" fogend="5" force="0.1" znear="0.1"/>
        <quality shadowsize="4096" offsamples="4"/>
        <headlight ambient="0.4 0.4 0.4"/>
    </visual>

    <worldbody>
        <geom name="floor" pos="0 0 0" size="0 0 0.05" type="plane" material="grid" condim="3"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>

        <light castshadow="false" directional='true' diffuse='.3 .3 .3' specular='0.3 0.3 0.3' pos='-1 -1 1'
               dir='1 1 -1'/>
        <light directional='true' diffuse='.3 .3 .3' specular='0.3 0.3 0.3' pos='1 -1 1' dir='-1 1 -1'/>
        <light castshadow="false" directional='true' diffuse='.3 .3 .3' specular='0.3 0.3 0.3' pos='0 1 1'
               dir='0 -1 -1'/>
    </worldbody>
</mujocoinclude>
'''


def build_actuators_and_sensors() -> str:
    """生成 10 个腿部电机与传感器。"""
    motors = "\n".join(
        f'\t\t<motor name="{joint}" joint="{joint}" gear="1" ctrllimited="true" ctrlrange="-{torque:.0f} {torque:.0f}"/>'
        for joint, torque in zip(LEG_JOINTS, LEG_TORQUE_LIMITS)
    )

    pos_sensors = "\n".join(
        f"\t\t<actuatorpos name='{joint}_p' actuator='{joint}' user='13'/>"
        for joint in LEG_JOINTS
    )
    vel_sensors = "\n".join(
        f"\t\t<actuatorvel name='{joint}_v' actuator='{joint}' user='13'/>"
        for joint in LEG_JOINTS
    )
    frc_sensors = "\n".join(
        f"\t\t<actuatorfrc name='{joint}_f' actuator='{joint}' user='13' noise='1e-3'/>"
        for joint in LEG_JOINTS
    )

    return f'''\t<actuator>
{motors}
    </actuator>

    <sensor>
\t\t<!-- position -->
{pos_sensors}

\t\t<!-- velocity -->
{vel_sensors}

\t\t<!-- force -->
{frc_sensors}

        <framequat     name='orientation' objtype='site' noise='0.001' objname='imu'/>
        <framepos      name='position' objtype='site' noise='0.001' objname='imu'/>
        <gyro          name='angular-velocity'    site='imu' noise='0.005' cutoff='34.9'/>
        <velocimeter   name='linear-velocity'     site='imu' noise='0.001' cutoff='30'/>
        <accelerometer name='linear-acceleration' site='imu' noise='0.005' cutoff='157'/>
        <magnetometer  name='magnetometer'        site='imu'/>
    </sensor>
'''


def build_world_xml(extra_worldbody: str = "", model_name: str = "smartloong") -> str:
    """生成 world.xml 模板。"""
    actuators_sensors = build_actuators_and_sensors()
    return f'''<mujoco model="{model_name}">
    <include file="scene.xml"/>
    <include file="dependencies.xml"/>

    <worldbody>
\t\t<include file="smartloong_o.xml" />
{extra_worldbody}
    </worldbody>

{actuators_sensors}</mujoco>
'''


def build_stairs_worldbody() -> str:
    return '''
        <!-- 上楼梯：步高 4cm，步深 35cm，5 级，横向宽度 2m，适合 SmartLoong 长腿 -->
        <geom name="stair_up_1"  type="box" pos="2.50 0.0 0.02"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_up_2"  type="box" pos="2.85 0.0 0.06"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_up_3"  type="box" pos="3.20 0.0 0.10"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_up_4"  type="box" pos="3.55 0.0 0.14"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_up_5"  type="box" pos="3.90 0.0 0.18"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_top"   type="box" pos="4.45 0.0 0.20"  size="0.375 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>

        <!-- 下楼梯：与上楼梯对称 -->
        <geom name="stair_down_1" type="box" pos="5.00 0.0 0.18"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_down_2" type="box" pos="5.35 0.0 0.14"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_down_3" type="box" pos="5.70 0.0 0.10"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_down_4" type="box" pos="6.05 0.0 0.06"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
        <geom name="stair_down_5" type="box" pos="6.40 0.0 0.02"  size="0.175 1.0 0.02"  material="matplane2" friction="1.0 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"/>
'''


def build_terrain_worldbody() -> str:
    return '''
        <!-- 渐进式训练地形：轻缓起伏、低矮障碍、缓坡 -->
        <!-- 1. 轻微起伏地面: 2cm 高的小缓坡, 坡度 < 3° -->
        <geom name="bump_01" type="box" pos="2.0 0.0 0.01" size="0.3 1.2 0.01"
              quat="0.9986 0.0 -0.0523 0.0" material="matplane"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>
        <geom name="bump_02" type="box" pos="3.0 0.0 0.01" size="0.3 1.2 0.01"
              quat="0.9986 0.0 0.0523 0.0" material="matplane"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>

        <!-- 2. 极低矮障碍物: 高度 1.5cm, 间距 1m, 单体窄 -->
        <geom name="low_obstacle_01" type="box" pos="4.5 0.0 0.008" size="0.04 0.4 0.008"
              material="matplane2"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>
        <geom name="low_obstacle_02" type="box" pos="6.0 0.0 0.008" size="0.04 0.4 0.008"
              material="matplane2"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>
        <geom name="low_obstacle_03" type="box" pos="7.5 0.0 0.008" size="0.04 0.4 0.008"
              material="matplane2"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>

        <!-- 3. 缓坡: ~4°, 长度 1m, 过渡平滑 -->
        <geom name="gentle_ramp_up" type="box" pos="9.5 0.0 0.025" size="0.5 1.2 0.025"
              quat="0.9994 0.0 -0.0349 0.0" material="matplane"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>
        <geom name="gentle_ramp_down" type="box" pos="10.6 0.0 0.025" size="0.5 1.2 0.025"
              quat="0.9994 0.0 0.0349 0.0" material="matplane"
              friction="1.0 0.005 0.0001"
              solref="0.004 1"
              solimp="0.95 0.99 0.001"/>
'''


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    # 默认使用 qinglongmini.urdf：腰/手臂关节为 fixed，只保留腿部 10 个活动关节
    # 如需全部关节可动，可改为 qinglongmini_full.urdf
    urdf_path = os.path.join(script_dir, "../urdf/qinglongmini.urdf")

    if not os.path.exists(urdf_path):
        # 回退：完整版 URDF（所有关节 revolute）
        alt_path = os.path.join(script_dir, "../urdf/qinglongmini_full.urdf")
        if os.path.exists(alt_path):
            urdf_path = alt_path
        else:
            raise FileNotFoundError(f"URDF not found: {urdf_path}")

    # 1. 加载 URDF 并保存完整 MJCF
    print(f"Loading URDF: {urdf_path}")
    model = mujoco.MjModel.from_xml_path(urdf_path)
    _ = mujoco.MjData(model)

    full_xml_path = os.path.join(script_dir, "smartloong_full.xml")
    mujoco.mj_saveLastXML(full_xml_path, model)
    print(f"Saved full MJCF: {full_xml_path}")

    with open(full_xml_path, "r", encoding="utf-8") as f:
        full_xml = f.read()

    # 2. 提取机器人本体并保存为 smartloong_o.xml
    base_body_xml = extract_base_body(full_xml)
    robot_include_xml = build_robot_include(base_body_xml)
    robot_o_path = os.path.join(script_dir, "smartloong_o.xml")
    with open(robot_o_path, "w", encoding="utf-8") as f:
        f.write(robot_include_xml)
    print(f"Saved robot-only MJCF: {robot_o_path}")

    # 3. 从完整 XML 中提取 mesh 名
    mesh_names = sorted(set(re.findall(r'<mesh name="([^"]+)"', full_xml)))

    # 4. 生成 dependencies.xml
    deps_path = os.path.join(script_dir, "dependencies.xml")
    with open(deps_path, "w", encoding="utf-8") as f:
        f.write(build_dependencies_xml(mesh_names))
    print(f"Saved dependencies: {deps_path}")

    # 5. 生成 scene.xml
    scene_path = os.path.join(script_dir, "scene.xml")
    with open(scene_path, "w", encoding="utf-8") as f:
        f.write(build_scene_xml())
    print(f"Saved scene: {scene_path}")

    # 6. 生成 world.xml
    world_path = os.path.join(script_dir, "world.xml")
    with open(world_path, "w", encoding="utf-8") as f:
        f.write(build_world_xml())
    print(f"Saved world: {world_path}")

    # 7. 生成 world_stairs.xml
    world_stairs_path = os.path.join(script_dir, "world_stairs.xml")
    with open(world_stairs_path, "w", encoding="utf-8") as f:
        f.write(build_world_xml(build_stairs_worldbody(), "smartloong_stairs"))
    print(f"Saved stairs world: {world_stairs_path}")

    # 8. 生成 world_terrain.xml
    world_terrain_path = os.path.join(script_dir, "world_terrain.xml")
    with open(world_terrain_path, "w", encoding="utf-8") as f:
        f.write(build_world_xml(build_terrain_worldbody(), "smartloong_terrain"))
    print(f"Saved terrain world: {world_terrain_path}")

    print("\nDone. You can now run sim2sim with:")
    print(f"  python sim2sim/sim2sim_smartloong.py --model {world_stairs_path} --policy <your_policy.pt> --keyboard")


if __name__ == "__main__":
    main()
