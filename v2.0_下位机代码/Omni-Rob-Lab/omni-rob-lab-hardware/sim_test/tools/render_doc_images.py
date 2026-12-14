#!/usr/bin/env python3
"""生成 README 文档配图: 各仿真机器人模型图 + Parkour 地形图

用法:
    python3 sim_test/tools/render_doc_images.py
    python3 sim_test/tools/render_doc_images.py tinkerv4w_pano,tinkerv4w_rugged   # 仅渲染指定 tag

输出:
    docs/images/{robot}_model.png        机器人模型图 (隐藏地面与地形)
    docs/images/{robot}_terrain.png      地形全景图
    docs/images/{robot}_terrain_close.png 地形近景图

依赖:
    pip3 install mujoco numpy
    无头环境使用 OSMesa 软件渲染 (自动设置 MUJOCO_GL=osmesa)
"""

import os

os.environ.setdefault("MUJOCO_GL", "osmesa")

import numpy as np  # noqa: E402
import mujoco  # noqa: E402

# ── 路径 ─────────────────────────────────────────────────────────────
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OUT_DIR = os.path.join(ROOT, "docs", "images")

XML_RLBOYV2 = "sim_test/RLBOYV2/Robot/xmls/rl_boyv2.xml"
XML_RLBOYV3 = "sim_test/RLBOYV3/Robot/xmls/rl_boyv3_verify.xml"
XML_LINGLOONG = "sim_test/Lingloong/Robot/LingLong_v2.xml"
XML_TINKERV32 = "sim_test/TinkerV32/Robot/xmls/tinkerv32_head.xml"
XML_TINKERV4 = "sim_test/TinkerV4/Robot/xmls/tinker_v4.xml"
XML_TINKERV4W = "sim_test/TinkerV4W/Robot/xmls/tinker_v4w.xml"
XML_MINI = "sim_test/Mini/Robot/xmls/mini.xml"

# ── 机器人模型图配置 ─────────────────────────────────────────────────
# 相机自动按机器人包围盒计算, azimuth/elevation 固定为 3/4 前视
MODEL_SHOTS = [
    dict(tag="rlboyv2", xml=XML_RLBOYV2),
    dict(tag="rlboyv3", xml=XML_RLBOYV3),
    dict(tag="lingloong", xml=XML_LINGLOONG),
    dict(tag="tinkerv32", xml=XML_TINKERV32),
    dict(tag="tinkerv4", xml=XML_TINKERV4),
    dict(tag="tinkerv4w", xml=XML_TINKERV4W),
    dict(tag="mini", xml=XML_MINI),
]

# ── 地形图配置 ─────────────────────────────────────────────
# 全景图用「长焦窄视场」(fovy=20°) + 宽画幅: 地形是 11:1 的长条,
# 用较远的相机距离 + 小视场角, 既能把整条赛道收进画面,
# 又能避免广角透视的「近大远小」把关卡压得看不清。
# (不用正交投影: MuJoCo 正交模式的缩放取决于 stat.extent 而非相机距离, 无法取景)
TERRAIN_SHOTS = [
    dict(tag="rlboyv2_pano", xml=XML_RLBOYV2, fovy=20.0,
         lookat=(8.60, 0.0, 0.25), dist=13.0, azim=95.0, elev=-14.0, res=(1600, 360)),
    dict(tag="rlboyv2_close", xml=XML_RLBOYV2,
         lookat=(3.00, 0.0, 0.15), dist=5.50, azim=112.0, elev=-20.0, res=(1280, 720)),
    dict(tag="lingloong_pano", xml=XML_LINGLOONG, fovy=20.0,
         lookat=(22.0, 0.0, 0.45), dist=32.0, azim=95.0, elev=-14.0, res=(1600, 360)),
    dict(tag="lingloong_close", xml=XML_LINGLOONG,
         lookat=(7.50, 0.0, 0.40), dist=13.0, azim=112.0, elev=-20.0, res=(1280, 720)),
    # TinkerV4W: 5 组地形 x=0.45~12.58m, 全景 + 崎岖段近景
    dict(tag="tinkerv4w_pano", xml=XML_TINKERV4W, fovy=20.0,
         lookat=(6.50, 0.0, 0.18), dist=15.0, azim=95.0, elev=-13.0, res=(1600, 360)),
    dict(tag="tinkerv4w_close", xml=XML_TINKERV4W,
         lookat=(0.95, 0.0, 0.12), dist=1.90, azim=112.0, elev=-18.0, res=(1280, 720)),
    dict(tag="tinkerv4w_rugged", xml=XML_TINKERV4W,
         lookat=(10.85, 0.0, 0.05), dist=2.10, azim=128.0, elev=-21.0, res=(1280, 720)),
]

# 地形几何统计 (供参考/调试)
_geom_stat_cache = {}


def load_model(xml_rel):
    """加载模型, 返回 (model, data)"""
    path = os.path.join(ROOT, xml_rel)
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def geom_world_aabb(model, data, i):
    """单个 geom 的世界坐标 AABB (对 mesh 也精确, 依据编译期 geom_aabb)"""
    box = model.geom_aabb[i].reshape(2, 3)
    corners = np.array([[x, y, z] for x in box[:, 0]
                        for y in box[:, 1] for z in box[:, 2]])
    rot = data.geom_xmat[i].reshape(3, 3)
    pts = corners @ rot.T + data.geom_xpos[i]
    return pts.min(axis=0), pts.max(axis=0)


def robot_bbox(model, data):
    """机器人本体包围盒

    必须排除 group 0 地面/地形 geom —— 否则 17m 长的 Parkour 地形
    会把机器人尺寸放大数十倍, 导致相机距离过远, 机器人缩成几个像素。
    """
    lo = np.array([1e9] * 3)
    hi = np.array([-1e9] * 3)
    for i in range(model.ngeom):
        if model.geom_group[i] == 0:
            continue
        if model.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        g_lo, g_hi = geom_world_aabb(model, data, i)
        lo = np.minimum(lo, g_lo)
        hi = np.maximum(hi, g_hi)
    return lo, hi


def drop_to_ground(model, data):
    """把机器人落到地面上 (默认姿态, 使最低点贴合 z=0)"""
    lo, _ = robot_bbox(model, data)
    if lo[0] > 1e8:
        return
    for j in range(model.njnt):
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            data.qpos[model.jnt_qposadr[j] + 2] -= lo[2]
            break
    mujoco.mj_forward(model, data)


def render(model, data, lookat, dist, azim, elev, res, geomgroup=None, fovy=None):
    """渲染一帧, 返回 HxWx3 uint8"""
    # 扩大离屏帧缓冲 (MuJoCo 默认仅 640x480, 超出会报错)
    model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), res[0])
    model.vis.global_.offheight = max(int(model.vis.global_.offheight), res[1])
    if fovy is not None:
        model.vis.global_.fovy = fovy  # 窄视场 = 长焦, 减少透视畸变

    renderer = mujoco.Renderer(model, height=res[1], width=res[0])
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = azim
    cam.elevation = elev

    if geomgroup is None:
        renderer.update_scene(data, camera=cam)
    else:
        opt = mujoco.MjvOption()
        mujoco.mjv_defaultOption(opt)
        for g, vis in enumerate(geomgroup):
            opt.geomgroup[g] = vis
        renderer.update_scene(data, camera=cam, scene_option=opt)

    img = renderer.render()
    renderer.close()
    return img.copy()


def save_image(arr, name):
    """保存 PNG (无第三方依赖, 使用 mujoco 自带 image 写入)"""
    path = os.path.join(OUT_DIR, name)
    # 反转 BGR -> RGB (mujoco render 返回 RGB, 但 imageio 不可用时用 PNG 手写)
    try:
        import imageio.v2 as imageio
        imageio.imwrite(path, arr)
    except ImportError:
        _write_png(path, arr)
    size_kb = os.path.getsize(path) / 1024.0
    print("  已保存 %-34s (%dx%d, %.0f KB)" % (name, arr.shape[1], arr.shape[0], size_kb))


def _write_png(path, arr):
    """极简 PNG 写入 (zlib + struct), 避免额外依赖"""
    import struct
    import zlib

    h, w = arr.shape[:2]
    raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))

    def chunk(typ, data):
        c = struct.pack(">I", len(data)) + typ + data
        return c + struct.pack(">I", zlib.crc32(typ + data) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(raw, 9))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def main():
    import sys

    # 可选参数: 仅渲染指定 tag (逗号分隔), 不传则全部渲染
    only = set()
    if len(sys.argv) > 1:
        only = {t.strip() for t in sys.argv[1].split(",") if t.strip()}

    def keep(tag):
        return not only or tag in only

    os.makedirs(OUT_DIR, exist_ok=True)
    print("输出目录: %s\n" % OUT_DIR)

    # ---- 1. 机器人模型图 (隐藏 group 0 = 地面 + 地形) ----
    print("[1/2] 机器人模型图")
    for shot in MODEL_SHOTS:
        if not keep(shot["tag"]):
            continue
        model, data = load_model(shot["xml"])
        lo, hi = robot_bbox(model, data)
        center = (lo + hi) / 2.0
        max_dim = float(np.max(hi - lo))
        img = render(
            model, data,
            lookat=(float(center[0]), float(center[1]), float(center[2])),
            dist=max_dim * 2.0,
            azim=62.0, elev=-12.0,
            res=(900, 900),
            geomgroup=[0, 1, 1, 0, 0, 0],  # 关闭 group0(地面/地形) 与 group3(碰撞体)
        )
        save_image(img, "%s_model.png" % shot["tag"])

    # ---- 2. 地形图 ----
    print("\n[2/2] 地形图")
    for shot in TERRAIN_SHOTS:
        if not keep(shot["tag"]):
            continue
        model, data = load_model(shot["xml"])
        drop_to_ground(model, data)  # 机器人落到地面, 作为尺度参照
        img = render(
            model, data,
            lookat=shot["lookat"], dist=shot["dist"],
            azim=shot["azim"], elev=shot["elev"], res=shot["res"],
            fovy=shot.get("fovy"),
        )
        save_image(img, "%s.png" % shot["tag"])

    print("\n完成")


if __name__ == "__main__":
    main()
