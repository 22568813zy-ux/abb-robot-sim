# -*- coding: utf-8 -*-
"""
ABB 六轴机器人实训台 — Blender 5.3.1 后台渲染脚本（在已布好灯光/实训室/调好材质的 workcell_scene.blend 基础上，
删除旧模型 → 导入最新 workcell.glb → 复用已调材质 → 按机位渲染）
用法: blender.exe -b --factory-startup --python render_scene.py -- [preview|final] [view1,view2...]
"""
import bpy, sys, os, re, math
from mathutils import Vector

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GLB = os.path.join(ROOT, 'blender', 'workcell.glb')
BLEND = os.path.join(ROOT, 'blender', 'workcell_scene.blend')
OUT_DIR = os.path.join(ROOT, 'renders')
os.makedirs(OUT_DIR, exist_ok=True)

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
MODE = argv[0] if len(argv) > 0 else 'final'
VIEWS_FILTER = argv[1].split(',') if len(argv) > 1 and argv[1] else None

# ------------------------------------------------------------------ 打开布好光/材质的工程
bpy.ops.wm.open_mainfile(filepath=BLEND)
scene = bpy.context.scene

# 记录已调好的 Principled 材质（按名称）
def has_bsdf(m):
    return bool(m and m.node_tree and any(n.type == 'BSDF_PRINCIPLED' for n in m.node_tree.nodes))

tuned = {m.name: m for m in bpy.data.materials if has_bsdf(m)}

# 删除旧模型（保留 TrainingRoom 里的实训室、灯光、相机）
room_objs = set(bpy.data.collections['TrainingRoom'].objects)
for o in list(bpy.data.objects):
    if o in room_objs or o.type in ('LIGHT', 'CAMERA'):
        continue
    bpy.data.objects.remove(o, do_unlink=True)

# 导入最新 GLB
bpy.ops.import_scene.gltf(filepath=GLB)

# 新导入网格：把可复用材质槽替换为已调好的材质；未调过的（贴图自发光面板/新贴纸）保留导入材质
pat = re.compile(r'\.\d+$')
new_objs = [o for o in bpy.data.objects if o.type == 'MESH' and o not in room_objs]
for o in new_objs:
    for slot in o.material_slots:
        m = slot.material
        if not m:
            continue
        base = pat.sub('', m.name)
        if base in tuned and m is not tuned[base]:
            slot.material = tuned[base]
        elif m.name.startswith('Material_') and m.node_tree:
            for n in m.node_tree.nodes:
                if n.type == 'EMISSION':
                    n.inputs['Strength'].default_value = 0.85

# 同步最终料盘底板材质（拉丝铝 0.52/0.54/0.56，粗糙度 0.34）
tb = tuned.get('trayBase')
if tb:
    b = tb.node_tree.nodes.get('Principled BSDF')
    if b:
        b.inputs['Base Color'].default_value = (0.52, 0.54, 0.56, 1.0)
        b.inputs['Metallic'].default_value = 1.0
        b.inputs['Roughness'].default_value = 0.34

# ------------------------------------------------------------------ 相机机位（与网页一致）
cam = bpy.data.objects.get('RenderCam')
if cam is None:
    cam = bpy.data.objects.new('RenderCam', bpy.data.cameras.new('RenderCam'))
    scene.collection.objects.link(cam)
scene.camera = cam
cam.data.clip_start = 0.05
cam.data.clip_end = 100.0
VIEWS = {
    'overall': dict(pos=(1.80, -2.52, 1.60), tgt=(0.01, 0.00, 0.94), lens=32, dof=None),
    'tabletop': dict(pos=(1.02, -1.62, 2.12), tgt=(0.04, -0.06, 0.84), lens=34, dof=8.0),
    'feeder': dict(pos=(-1.72, -0.05, 1.52), tgt=(-0.60, 0.17, 0.97), lens=48, dof=6.3),
    'front': dict(pos=(0.95, -2.95, 1.38), tgt=(0.0, 0.0, 0.92), lens=42, dof=None),
}
def apply_view(name):
    v = VIEWS[name]
    cam.location = v['pos']
    d = Vector(v['tgt']) - Vector(v['pos'])
    cam.rotation_euler = d.to_track_quat('-Z', 'Y').to_euler()
    cam.data.lens = v['lens']
    if v.get('dof'):
        cam.data.dof.use_dof = True
        cam.data.dof.focus_distance = d.length
        cam.data.dof.aperture_fstop = v['dof']
    else:
        cam.data.dof.use_dof = False

# ------------------------------------------------------------------ 渲染设置（GPU OptiX）
scene.render.engine = 'CYCLES'
prefs = bpy.context.preferences.addons['cycles'].preferences
prefs.compute_device_type = 'OPTIX'
prefs.get_devices()
for d in prefs.devices:
    d.use = (d.type == 'OPTIX')
scene.cycles.device = 'GPU'
scene.cycles.samples = 24 if MODE == 'preview' else 160
scene.cycles.use_adaptive_sampling = True
scene.cycles.adaptive_threshold = 0.02 if MODE == 'preview' else 0.006
scene.cycles.use_denoising = True
try: scene.cycles.denoiser = 'OPTIX'
except Exception:
    try: scene.cycles.denoiser = 'OPENIMAGEDENOISE'
    except Exception: pass
scene.cycles.max_bounces = 12
scene.cycles.diffuse_bounces = 4
scene.cycles.glossy_bounces = 6
scene.cycles.transmission_bounces = 12
scene.cycles.transparent_max_bounces = 16
scene.cycles.caustics_reflective = False
scene.cycles.caustics_refractive = False
scene.cycles.sample_clamp_indirect = 8.0
scene.cycles.blur_glossy = 0.5
scene.cycles.use_light_tree = True
scene.render.resolution_x = 960 if MODE == 'preview' else 1920
scene.render.resolution_y = 540 if MODE == 'preview' else 1080
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = 'PNG'
scene.render.image_settings.color_mode = 'RGB'
scene.render.image_settings.color_depth = '8'
scene.render.image_settings.compression = 15
scene.view_settings.view_transform = 'AgX'
try: scene.view_settings.look = 'AgX - Medium High Contrast'
except Exception: pass
scene.view_settings.exposure = -0.22
scene.view_settings.gamma = 1.0

# ------------------------------------------------------------------ 输出
suffix = '_preview' if MODE == 'preview' else ''
for name in VIEWS:
    if VIEWS_FILTER and name not in VIEWS_FILTER:
        continue
    apply_view(name)
    scene.render.filepath = os.path.join(OUT_DIR, f'abb_{name}{suffix}.png')
    bpy.ops.render.render(write_still=True)
    print('RENDERED:', scene.render.filepath)

if MODE != 'preview':
    bpy.ops.wm.save_as_mainfile(filepath=BLEND)
    print('SAVED BLEND')
