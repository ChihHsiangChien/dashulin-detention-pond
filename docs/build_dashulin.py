#!/usr/bin/env python3
"""
大樹林滯洪池 B 池「水の秘密基地」Blender 參數化建模 (A 靜圖驗證版)
v3 平面: 使用者對照園區配置圖確認池體確實是凹多邊形 (v1 OSM 輪廓方向正確);
  參訪只到上半段、未過最凹處, 全景只見 5 座採光窗中的 3 座, v2 把局部梯形誤當全池.
  v3 恢復 OSM way 877567356 凹多邊形全池, 參訪棧道/平台限上半段 (腰部以北).
  柱數自洽解: 9m 格網套凹多邊形 = 30 根 (參訪區22/下半段8), 與多來源「30根」吻合.
查證值: 挑高 9m / 5 座八角採光井 / 30 個溢流孔(d=0.4m) / 12 台抽水機(6大6小) / 225 豆腐塊
推估值: 柱距 6.4m 柱徑 1.0m / 豆腐塊 4.13m 方格(225塊/3844m2 反推) / 水位與棧道高程 /
        棧道路線、抽水機牆(北端)、入口樓梯(南端西牆)位置
用法: blender --background --python build_dashulin.py -- --out dashulin.blend
"""
import bpy, json, math, os, sys, random
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
def arg(name, default=None):
    return argv[argv.index(name) + 1] if name in argv else default
BASE = os.path.dirname(os.path.abspath(__file__))
OUT = arg("--out", os.path.join(BASE, "dashulin_detention_pond.blend"))

# ================= 參數區 =================
P = dict(
    height=9.0,            # 查證: 挑高 9m
    col_spacing=9.0,       # v3: 9m格網套凹多邊形=30柱
    pool_length=99.0, pool_width=36.0,  # v2 梯形平均寬
    pool_width_south=44.0, pool_width_north=28.0,  # 平台端(南)寬/抽水機端(北)窄, 使用者現場印象: 梯形
    col_diameter=1.0,      # 推估 (與人物比例)
    beam_spacing=4.5,      # 使用者結構規則: 柱頂在兩樑交叉(田字四角), 相鄰柱2x2樑格 => 樑距=柱距/2=4.5
    beam_w=0.40, beam_depth=0.55,  # 樑格照為低角度仰拍, 尺寸判讀打折後取值
    tofu_spacing=3.7,      # v3: pitch3.7 套凹多邊形約228塊, 官方225
    tofu_size=3.3, tofu_h=0.30,
    water_z=0.40,          # 推估: 水面高程 (池底=0)
    deck_z=0.88,           # 推估: 棧道面 (高出水面約 0.48m, 照片支撐柱)
    deck_w=2.3,
    led_z=3.4,             # 推估: 柱上燈具高度
    skylights=5,           # 查證
    overflow_n=30, overflow_d=0.40, overflow_z=8.42,  # 近拍: 緊貼樑下 (官方稱高 9m)
    pumps=12,              # 查證 6大6小
)
random.seed(42)

# B 池輪廓: OSM way 877567356 凹多邊形 (相對質心公尺, x=東 y=北), 面積3844m2
POLY = [(-17.76,-44.01),(1.48,-58.54),(8.43,-55.87),(6.28,-34.25),(-1.36,-12.50),
        (-10.91,-2.99),(-12.31,7.10),(20.38,65.08),(45.44,93.50),(-21.92,86.49)]
WAIST_Y = 7.0   # 最凹處約 y=0..10 (寬僅約8m); 參訪區為腰部以北
print("POLY concave OSM 3844m2, waist y~7, visitor zone y>10")

def pip(pt, poly=POLY):
    x, y = pt; inside = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside

def dist_to_poly(pt, poly=POLY):
    x, y = pt; best = 1e9
    for i in range(len(poly)):
        ax, ay = poly[i]; bx, by = poly[(i + 1) % len(poly)]
        dx, dy = bx - ax, by - ay
        t = max(0, min(1, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy + 1e-9)))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best

# ================= scene =================
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'
scene.render.engine = 'CYCLES'
scene.cycles.samples = 128
scene.cycles.use_denoising = True
scene.cycles.device = 'CPU'  # GPU 由 render_stills.py 依名稱選 1080 Ti
scene.cycles.max_bounces = 6
scene.cycles.diffuse_bounces = 3
scene.cycles.glossy_bounces = 4
scene.cycles.transparent_max_bounces = 4
scene.cycles.volume_bounces = 0
scene.view_settings.view_transform = 'AgX'
try: scene.view_settings.look = 'AgX - Medium Contrast'
except Exception: pass
scene.view_settings.exposure = 0.12
world = bpy.data.worlds.new("World"); scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes["Background"]
bg.inputs[0].default_value = (0.015, 0.02, 0.025, 1)
bg.inputs[1].default_value = 0.6

def collection(name):
    c = bpy.data.collections.new(name); scene.collection.children.link(c); return c
COL = {n: collection(n) for n in
       ['Structure_結構', 'Ceiling_頂板樑格', 'Boardwalk_棧道', 'Water_水面豆腐塊',
        'Equipment_抽水機樓梯', 'Lights_燈光', 'Cameras_相機']}

# ================= materials =================
def principled(m):
    return m.node_tree.nodes["Principled BSDF"]

def concrete(name, base=(0.49, 0.47, 0.43), stain_z=1.35, rough=0.82):
    m = bpy.data.materials.new(name); m.use_nodes = True
    nt = m.node_tree; bsdf = principled(m)
    geo = nt.nodes.new('ShaderNodeNewGeometry')
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    nt.links.new(geo.outputs['Position'], sep.inputs[0])
    # 水漬帶: z 低 -> 深色
    ramp = nt.nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].position = 0.0
    ramp.color_ramp.elements[0].color = (0.055, 0.05, 0.04, 1)
    ramp.color_ramp.elements[1].position = 1.0
    ramp.color_ramp.elements[1].color = (*(c ** 2.2 for c in base), 1)
    e = ramp.color_ramp.elements.new(0.55); e.color = (0.16, 0.15, 0.13, 1)
    mr = nt.nodes.new('ShaderNodeMapRange')
    mr.inputs['From Min'].default_value = 0.1
    mr.inputs['From Max'].default_value = stain_z
    mr.inputs['To Min'].default_value = 0.0
    mr.inputs['To Max'].default_value = 1.0
    nt.links.new(sep.outputs['Z'], mr.inputs['Value'])
    nt.links.new(mr.outputs['Result'], ramp.inputs['Fac'])
    # 混凝土斑駁
    tex = nt.nodes.new('ShaderNodeTexCoord')
    noise = nt.nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 2.6
    noise.inputs['Detail'].default_value = 5.0
    noise.inputs['Roughness'].default_value = 0.75
    nt.links.new(tex.outputs['Object'], noise.inputs['Vector'])
    mix = nt.nodes.new('ShaderNodeMixRGB'); mix.blend_type = 'MULTIPLY'
    mix.inputs['Fac'].default_value = 0.52
    nt.links.new(ramp.outputs['Color'], mix.inputs[1])
    nt.links.new(noise.outputs['Color'], mix.inputs[2])
    brick = nt.nodes.new('ShaderNodeTexBrick')
    brick.inputs['Scale'].default_value = 0.55
    brick.inputs['Mortar Size'].default_value = 0.012
    brick.inputs['Brick Width'].default_value = 1.6
    brick.inputs['Row Height'].default_value = 0.85
    brick.inputs['Color1'].default_value = (1, 1, 1, 1)
    brick.inputs['Color2'].default_value = (0.92, 0.92, 0.92, 1)
    brick.inputs['Mortar'].default_value = (0.45, 0.45, 0.45, 1)
    nt.links.new(tex.outputs['Object'], brick.inputs['Vector'])
    mix2 = nt.nodes.new('ShaderNodeMixRGB'); mix2.blend_type = 'MULTIPLY'
    mix2.inputs['Fac'].default_value = 0.55
    nt.links.new(mix.outputs['Color'], mix2.inputs[1])
    nt.links.new(brick.outputs['Color'], mix2.inputs[2])
    nt.links.new(mix2.outputs['Color'], bsdf.inputs['Base Color'])
    bump = nt.nodes.new('ShaderNodeBump')
    bump.inputs['Strength'].default_value = 0.25; bump.inputs['Distance'].default_value = 0.05
    nt.links.new(noise.outputs['Fac'], bump.inputs['Height'])
    nt.links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    bsdf.inputs['Roughness'].default_value = rough
    return m

def simple(name, color, rough=0.8, metallic=0.0, emission=None, estr=0.0):
    m = bpy.data.materials.new(name); m.use_nodes = True
    b = principled(m)
    b.inputs['Base Color'].default_value = (*(c ** 2.2 for c in color), 1)
    b.inputs['Roughness'].default_value = rough
    b.inputs['Metallic'].default_value = metallic
    if emission:
        b.inputs['Emission Color'].default_value = (*emission, 1)
        b.inputs['Emission Strength'].default_value = estr
    return m

M_CONC = concrete('Concrete_柱牆')
M_CEIL = concrete('Concrete_頂板', base=(0.55, 0.52, 0.47), stain_z=0.01)
M_TOFU = concrete('Concrete_豆腐塊', base=(0.66, 0.63, 0.56), stain_z=0.03)
M_FLOOR = concrete('Gravel_卵礫石池底', base=(0.50, 0.48, 0.42), stain_z=0.05, rough=0.95)
M_DECK = simple('PlasticWood_塑木', (0.33, 0.29, 0.26), 0.48)
M_DECK2 = simple('PlasticWood_塑木深', (0.28, 0.23, 0.20), 0.62)
M_STEEL = simple('Steel_鋼構', (0.35, 0.37, 0.40), 0.42, 0.85)
M_DARK = simple('DarkMetal', (0.10, 0.10, 0.11), 0.55, 0.6)
M_PIPE = simple('Pipe_管線', (0.55, 0.57, 0.58), 0.38, 0.8)
M_SKY = simple('Skylight_採光井', (0.9, 0.95, 1.0), 0.3, emission=(0.85, 0.92, 1.0), estr=14.0)
LED_COLORS = {'warm': (1.0, 0.55, 0.20), 'red': (1.0, 0.13, 0.05),
              'green': (0.12, 1.0, 0.32), 'teal': (0.1, 0.85, 0.9), 'amber': (1.0, 0.68, 0.25)}
M_LED = {k: simple(f'LED_{k}', c, 0.4, emission=c, estr=4.5) for k, c in LED_COLORS.items()}

# 水面: Fresnel 混合透明 + 光澤反射 (倒影 + 看見水下豆腐塊)
m_water = bpy.data.materials.new('Water_水面'); m_water.use_nodes = True
nt = m_water.node_tree
nt.nodes.remove(principled(m_water))
out = nt.nodes['Material Output']
fres = nt.nodes.new('ShaderNodeFresnel'); fres.inputs['IOR'].default_value = 1.33
trans = nt.nodes.new('ShaderNodeBsdfTransparent')
trans.inputs['Color'].default_value = (0.58, 0.63, 0.55, 1)
gloss = nt.nodes.new('ShaderNodeBsdfGlossy')
gloss.inputs['Color'].default_value = (0.92, 0.90, 0.86, 1)
gloss.inputs['Roughness'].default_value = 0.035
noise = nt.nodes.new('ShaderNodeTexNoise')
noise.inputs['Scale'].default_value = 2.2; noise.inputs['Detail'].default_value = 3.0
bump = nt.nodes.new('ShaderNodeBump')
bump.inputs['Strength'].default_value = 0.06; bump.inputs['Distance'].default_value = 0.02
nt.links.new(noise.outputs['Fac'], bump.inputs['Height'])
nt.links.new(bump.outputs['Normal'], gloss.inputs['Normal'])
mixsh = nt.nodes.new('ShaderNodeMixShader')
# 提高反射權重讓倒影接近照片的鏡面感
mathn = nt.nodes.new('ShaderNodeMath'); mathn.operation = 'MULTIPLY_ADD'
mathn.inputs[1].default_value = 0.42; mathn.inputs[2].default_value = 0.34
nt.links.new(fres.outputs['Fac'], mathn.inputs[0])
nt.links.new(mathn.outputs['Value'], mixsh.inputs['Fac'])
nt.links.new(trans.outputs[0], mixsh.inputs[1])
nt.links.new(gloss.outputs[0], mixsh.inputs[2])
nt.links.new(mixsh.outputs[0], out.inputs['Surface'])

# 假體積光錐
m_cone = bpy.data.materials.new('LightCone_假耶穌光'); m_cone.use_nodes = True
nt = m_cone.node_tree; nt.nodes.remove(principled(m_cone))
out = nt.nodes['Material Output']
em = nt.nodes.new('ShaderNodeEmission')
em.inputs['Color'].default_value = (0.75, 0.85, 1.0, 1); em.inputs['Strength'].default_value = 0.55
tr = nt.nodes.new('ShaderNodeBsdfTransparent')
mx = nt.nodes.new('ShaderNodeMixShader'); mx.inputs['Fac'].default_value = 0.10
nt.links.new(tr.outputs[0], mx.inputs[1]); nt.links.new(em.outputs[0], mx.inputs[2])
nt.links.new(mx.outputs[0], out.inputs['Surface'])

# ================= geometry helpers =================
def link(obj, col):
    col.objects.link(obj); return obj

def box(name, loc, dims, mat, col, rot_z=0.0):
    bpy.ops.mesh.primitive_cube_add(location=loc)
    o = bpy.context.active_object; o.name = name
    o.dimensions = dims; o.rotation_euler[2] = rot_z
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if mat: o.data.materials.append(mat)
    for c in list(o.users_collection): c.objects.unlink(o)
    return link(o, col)

def cyl(name, loc, radius, depth, mat, col, vertices=24, rot=(0, 0, 0)):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth,
                                        location=loc, rotation=rot)
    o = bpy.context.active_object; o.name = name
    if mat: o.data.materials.append(mat)
    for c in list(o.users_collection): c.objects.unlink(o)
    return link(o, col)

def prism(name, poly, z0, z1, mat, col):
    n = len(poly)
    verts = [(x, y, z0) for x, y in poly] + [(x, y, z1) for x, y in poly]
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j, n + i))
    me = bpy.data.meshes.new(name); me.from_pydata(verts, [], faces); me.update()
    o = bpy.data.objects.new(name, me)
    if mat: me.materials.append(mat)
    return link(o, col)

def merged_boxes(name, boxes, mat, col):
    """boxes: list of (cx,cy,cz,dx,dy,dz,rot_z) -> single mesh"""
    verts, faces = [], []
    for cx, cy, cz, dx, dy, dz, rz in boxes:
        base = len(verts); c, s = math.cos(rz), math.sin(rz)
        for sx, sy, sz in [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),
                           (-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]:
            lx, ly = sx * dx / 2, sy * dy / 2
            verts.append((cx + lx * c - ly * s, cy + lx * s + ly * c, cz + sz * dz / 2))
        faces += [(base+a, base+b, base+c2, base+d) for a, b, c2, d in
                  [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]]
    me = bpy.data.meshes.new(name); me.from_pydata(verts, [], faces); me.update()
    o = bpy.data.objects.new(name, me)
    if mat: me.materials.append(mat)
    return link(o, col)

H = P['height']
xs = [p[0] for p in POLY]; ys = [p[1] for p in POLY]
X0, X1, Y0, Y1 = min(xs), max(xs), min(ys), max(ys)

# ================= 結構: 池底/牆/頂板 =================
prism('PoolFloor_池底', POLY, -0.35, 0.0, M_FLOOR, COL['Water_水面豆腐塊'])
for i in range(len(POLY)):
    ax, ay = POLY[i]; bx, by = POLY[(i + 1) % len(POLY)]
    mx, my = (ax + bx) / 2, (ay + by) / 2
    length = math.hypot(bx - ax, by - ay)
    ang = math.atan2(by - ay, bx - ax)
    # 牆體向外偏移 0.3 (法線方向依多邊形走向取外側)
    nx, ny = math.sin(ang), -math.cos(ang)
    if pip((mx + nx * 1.5, my + ny * 1.5)): nx, ny = -nx, -ny
    box(f'Wall_{i}', (mx + nx * 0.3, my + ny * 0.3, H / 2), (length + 0.6, 0.6, H),
        M_CONC, COL['Structure_結構'], rot_z=ang)
prism('CeilingSlab_頂板', POLY, H, H + 0.45, M_CEIL, COL['Ceiling_頂板樑格'])

# 頂板井字樑 (沿格線, 只保留在輪廓內的段)
beam_boxes = []
bs = P['beam_spacing']
# 樑格與柱網對齊: 樑線通過柱心 (x=-12.5+4.5k, y=-45.5+4.5k), 柱在田字四角
gx = -12.5 + bs * math.floor((X0 + 12.5) / bs)
while gx <= X1:
    y = Y0
    while y < Y1:
        if pip((gx, y + bs / 2)):
            beam_boxes.append((gx, y + bs / 2, H - P['beam_depth'] / 2,
                               P['beam_w'], bs + 0.02, P['beam_depth'], 0))
        y += bs
    gx += bs
gy = -45.5 + bs * math.floor((Y0 + 45.5) / bs)
while gy <= Y1:
    x = X0
    while x < X1:
        if pip((x + bs / 2, gy)):
            beam_boxes.append((x + bs / 2, gy, H - P['beam_depth'] / 2,
                               bs + 0.02, P['beam_w'], P['beam_depth'], 0))
        x += bs
    gy += bs
merged_boxes('CeilingBeams_井字樑', beam_boxes, M_CEIL, COL['Ceiling_頂板樑格'])
print(f"beams segments={len(beam_boxes)}")

# ================= 圓柱 + LED 燈具 =================
col_pts = [(x, y) for x in (-12.5,-3.5,5.5,14.5,23.5)
           for y in (-45.5+9.0*j for j in range(17))
           if pip((x,y)) and dist_to_poly((x,y)) > 3.0]  # 9m格網套凹多邊形=30根
print(f"columns={len(col_pts)}")
# 共用柱 mesh (linked duplicates)
bpy.ops.mesh.primitive_cylinder_add(vertices=28, radius=P['col_diameter'] / 2, depth=H,
                                    location=(0, 0, H / 2))
col_proto = bpy.context.active_object
col_proto.data.materials.append(M_CONC)
for c in list(col_proto.users_collection): c.objects.unlink(col_proto)
fixture_boxes = {k: [] for k in LED_COLORS}
housing_boxes = []
light_count = 0
for i, (cx, cy) in enumerate(col_pts):
    o = col_proto.copy(); o.name = f'Column_{i:03d}'
    o.location = (cx, cy, H / 2)
    link(o, COL['Structure_結構'])
    # 燈色分區: 南段綠/青, 中段暖黃, 北段紅橘 (依照片)
    if cy < 10: color = 'green' if i % 2 else 'warm'      # 下半段(未參訪)
    elif cy < 50: color = 'warm' if i % 2 else 'amber'    # 參訪區平台段
    else: color = 'red' if i % 2 else 'warm'              # 北段抽水機方向
    # 成對燈具: 柱兩側小圓筒近似為方盒 + 自發光底面盒
    for sgn in (-1, 1):
        housing_boxes.append((cx + sgn * 0.60, cy, P['led_z'], 0.26, 0.26, 0.40, 0))
        fixture_boxes[color].append((cx + sgn * 0.60, cy, P['led_z'] - 0.23, 0.20, 0.20, 0.06, 0))
    # 實際點光源只放一部分 (效能), 靠近主要視角區加密
    if i % 2 == 0:
        ld = bpy.data.lights.new(f'LEDlight_{i}', 'POINT')
        ld.energy = 850; ld.color = LED_COLORS[color]; ld.shadow_soft_size = 0.35
        lo = bpy.data.objects.new(f'LEDlight_{i}', ld)
        lo.location = (cx + 0.85, cy, P['led_z'] - 0.25)
        link(lo, COL['Lights_燈光']); light_count += 1
bpy.data.objects.remove(col_proto)
merged_boxes('LEDFixtureHousing_燈具外殼', housing_boxes, M_DARK, COL['Lights_燈光'])
for k, boxes in fixture_boxes.items():
    if boxes:
        merged_boxes(f'LEDFixtures_{k}', boxes, M_LED[k], COL['Lights_燈光'])
print(f"point lights={light_count}")

# ================= 豆腐塊 + 水面 =================
tofu_boxes = [(-19.0+3.7*i, -55.0+3.7*j, P['tofu_h']/2,
               P['tofu_size'], P['tofu_size'], P['tofu_h'], 0)
              for i in range(20) for j in range(42)
              if pip((-19.0+3.7*i, -55.0+3.7*j)) and dist_to_poly((-19.0+3.7*i, -55.0+3.7*j)) > 1.8]
merged_boxes('TofuBlocks_豆腐塊', tofu_boxes, M_TOFU, COL['Water_水面豆腐塊'])
print(f"tofu blocks={len(tofu_boxes)} (official 225)")
prism('Water_水面', POLY, P['water_z'] - 0.02, P['water_z'], m_water, COL['Water_水面豆腐塊'])

# ================= 棧道 =================
# 路線推估: 主脊沿西側南北向 + 北端大平台 + 橫向支線
# 參訪區限腰部以北: 大平台在參訪區南端(近腰部), 兩條棧道腿向北至抽水機/樓梯端
# 使用者現場佈局(2026-12-14): 樓梯自管控中心(北端)下去, 樓梯底分左右兩支,
# 先沿北端左右分開, 再各自轉向南直走, 兩支都通到大平台; 中間沒有其他橫向步道.
# 大平台約在四根柱子範圍內(2x2柱距, 柱(-12.5/-3.5, 35.5/44.5)), 約9x9m量級.
deck_rects = [
    (-15.0, 45.5, -15.0, 78.0),  # 西腿: 平台西北角向北
    (-2.0, 45.5, -2.0, 78.0),    # 東腿: 平台東北角向北
    (-15.0, 78.0, 4.0, 78.0),    # 北端橫向: 樓梯底左右分流 (唯一橫向段)
    # 平台接合圍裙 (2026-12-14 使用者指正: 雙腿南端與大平台未相連):
    # 西腿 x[-16.15,-13.85] 與平台西緣 x=-13.48 間有 0.37m 缺口;
    # 東腿僅 0.73m 寬與平台東緣重疊. 圍裙 y[43.35,45.65] 同高 deck_z,
    # 西圍裙 x[-16.03,-12.67]、東圍裙 x[-4.03,-0.87], 雙邊皆與平台重疊 >0.8m.
    (-15.9, 44.5, -12.8, 44.5),  # 西腿-平台接合圍裙
    (-3.9, 44.5, -1.0, 44.5),    # 東腿-平台接合圍裙
]
platform = (-13.5, 34.5, -2.5, 45.5)  # 大平台: 四柱(-12.5/-3.5,35.5/44.5)範圍, 11x11m
planks, supports = [], []
def deck_segment(x1, y1, x2, y2, width):
    length = math.hypot(x2 - x1, y2 - y1)
    ang = math.atan2(y2 - y1, x2 - x1)
    n = int(length / 0.30)
    for i in range(n + 1):
        t = i / max(n, 1)
        px, py = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
        if not pip((px, py)): continue
        planks.append((px, py, P['deck_z'] - 0.05, 0.26, width, 0.10, ang))
    m = int(length / 3.0)
    for i in range(m + 1):
        t = i / max(m, 1)
        px, py = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
        if not pip((px, py)): continue
        for sgn in (-1, 1):
            ox, oy = -math.sin(ang) * sgn * (width / 2 - 0.18), math.cos(ang) * sgn * (width / 2 - 0.18)
            supports.append((px + ox, py + oy, P['deck_z'] / 2 - 0.05, 0.14, 0.14, P['deck_z'] - 0.1, 0))
for r in deck_rects:
    deck_segment(*r, P['deck_w'])
# 平台: 沿 y 方向鋪板
px = platform[0] + 0.15
while px <= platform[2]:
    # 逐段鋪板並以 pip 裁切凹多邊形邊界
    py = platform[1] + 0.5
    while py <= platform[3]:
        if pip((px, py)):
            planks.append((px, py, P['deck_z'] - 0.05, 0.26, 1.02, 0.10, 0))
        py += 1.0
    px += 0.30
for px in range(int(platform[0]), int(platform[2]), 4):
    for py2 in range(int(platform[1]), int(platform[3]), 4):
        if pip((px, py2)):
            supports.append((px, py2, P['deck_z'] / 2 - 0.05, 0.16, 0.16, P['deck_z'] - 0.1, 0))
merged_boxes('BoardwalkPlanks_棧道板', planks, M_DECK, COL['Boardwalk_棧道'])
merged_boxes('BoardwalkSupports_棧道支撐', supports, M_DARK, COL['Boardwalk_棧道'])
print(f"planks={len(planks)} supports={len(supports)}")

# ================= 採光井 x5 =================
# 空拍圖校正(2026-12-14): 使用者確認5座=標註1,2,3,4,6 (5號誤標)
# 參訪區3座(3,4,6)對應全景可見3座, 南段2座(2,1)在腰部以南未參訪
# 使用者指正: 採光井須落在單一樑格內不跨樑, 中心吸附樑格格心 (樑距4.5, 格心=柱心+2.25)
sky_pos = [(-10.25, -32.75), (-5.75, -14.75), (-10.25, 28.75), (-1.25, 51.25), (12.25, 69.25)]  # 南2(1,2)+參訪區3(3,4,6), 吸附4.5m樑格格心
# 細部照片: 外框八角 + 鑽石切面鏡面斜環 + 內圈八角沖孔鋼板 + 十字框 + 放射框
M_MIRROR = simple('SkylightMirror_鏡面切面', (0.92, 0.95, 0.97), 0.12, 0.65,
                  emission=(0.85, 0.90, 0.96), estr=5.0)
M_PERF = bpy.data.materials.new('PerforatedSteel_沖孔鋼板'); M_PERF.use_nodes = True
_nt = M_PERF.node_tree; _b = principled(M_PERF)
_vor = _nt.nodes.new('ShaderNodeTexVoronoi')
_vor.feature = 'DISTANCE_TO_EDGE'
_vor.inputs['Scale'].default_value = 55.0
_ramp = _nt.nodes.new('ShaderNodeValToRGB')
_ramp.color_ramp.elements[0].position = 0.0
_ramp.color_ramp.elements[0].color = (0.75, 0.82, 0.88, 1)
_ramp.color_ramp.elements[1].position = 0.16
_ramp.color_ramp.elements[1].color = (0.05, 0.06, 0.07, 1)
_nt.links.new(_vor.outputs['Distance'], _ramp.inputs['Fac'])
_nt.links.new(_ramp.outputs['Color'], _b.inputs['Base Color'])
_b.inputs['Emission Color'].default_value = (0.7, 0.78, 0.86, 1)
_b.inputs['Emission Strength'].default_value = 0.7
_b.inputs['Roughness'].default_value = 0.5
M_FRAME = simple('SkylightFrame_採光井框', (0.45, 0.44, 0.40), 0.45, 0.7)

def oct_ring(name, cx, cy, r_out, z_out, r_in, z_in, mat, col):
    verts, faces = [], []
    for k in range(8):
        a = math.radians(22.5 + k * 45)
        verts.append((cx + r_out * math.cos(a), cy + r_out * math.sin(a), z_out))
    for k in range(8):
        a = math.radians(22.5 + k * 45)
        verts.append((cx + r_in * math.cos(a), cy + r_in * math.sin(a), z_in))
    for k in range(8):
        j = (k + 1) % 8
        faces.append((k, j, 8 + j, 8 + k))
    me = bpy.data.meshes.new(name); me.from_pydata(verts, [], faces); me.update()
    o = bpy.data.objects.new(name, me); me.materials.append(mat)
    return link(o, col)

for i, (sx, sy) in enumerate(sky_pos):
    # 鑽石切面鏡面斜環: 外八角 r1.05(直徑2.1<樑格淨寬2.6) -> 內八角 r0.64, 等比例縮放
    oct_ring(f'SkylightFacet_{i}', sx, sy, 1.05, H - 0.48, 0.64, H + 0.55, M_MIRROR, COL['Ceiling_頂板樑格'])
    # 內圈沖孔鋼板 (八角)
    cyl(f'SkylightPerf_{i}', (sx, sy, H + 0.55), 0.64, 0.06, M_PERF, COL['Ceiling_頂板樑格'], vertices=8)
    # 十字框 + 放射框
    frame_boxes = [(sx, sy, H + 0.48, 2.1, 0.07, 0.07, 0),
                   (sx, sy, H + 0.48, 0.07, 2.1, 0.07, 0)]
    for k in range(4):
        a = math.radians(45 + k * 90)
        frame_boxes.append((sx, sy, H + 0.48, 2.1, 0.06, 0.06, a))
    merged_boxes(f'SkylightCross_{i}', frame_boxes, M_FRAME, COL['Ceiling_頂板樑格'])
    ld = bpy.data.lights.new(f'SkySpot_{i}', 'SPOT')
    ld.energy = 2200; ld.color = (0.82, 0.90, 1.0)
    ld.spot_size = math.radians(52); ld.spot_blend = 0.65; ld.shadow_soft_size = 1.2
    lo = bpy.data.objects.new(f'SkySpot_{i}', ld)
    lo.location = (sx, sy, H - 0.3); lo.rotation_euler = (math.radians(8), math.radians(6), 0)
    link(lo, COL['Lights_燈光'])

# ================= 溢流孔 x30 (東側斜牆, 水道側) =================
# 導覽圖溢流孔沿一側長牆; 面向抽水機(北)時在右手側=東側斜牆(鄰藍色水道)
M_OVERFLOW = simple('OverflowGlow_溢流孔透光', (0.95, 0.78, 0.42), 0.6,
                    emission=(1.0, 0.66, 0.24), estr=5.0)
for i in range(P['overflow_n']):
    # 沿東側斜牆兩段折線佈置; 69990055照: 每樑格跨距一組3孔, 組內間距約1.15m
    d = 18.0 + (i // 3) * 6.9 + (i % 3) * 1.15   # 沿牆距離 (三孔一組)
    seg1 = math.hypot(20.38+12.31, 65.08-7.10)
    if d < seg1:
        t = d / seg1; ox = -12.31 + 32.69*t; oy = 7.10 + 57.98*t; nx, ny = -0.87, 0.49
    else:
        t = (d-seg1) / math.hypot(45.44-20.38, 93.50-65.08)
        ox = 20.38 + 25.06*t; oy = 65.08 + 28.42*t; nx, ny = -0.75, 0.66
    ox += nx * 0.18; oy += ny * 0.18   # 貼牆內側
    cyl(f'Overflow_{i:02d}', (ox, oy, P['overflow_z']), P['overflow_d'] / 2, 0.15,
        M_OVERFLOW, COL['Structure_結構'], vertices=20,
        rot=(0, math.radians(90), math.radians(-56)))

# ================= 抽水機 (東北角集中, 使用者2026-12-14指正) =================
# 參考照099e4478: 左側兩支粗立管(大泵出水管,頂部彎頭穿牆)+沉水泵圓筒列半浸水中
# +上方吊鏈電纜垂下+細立管成排; 抽水區頂板開口透光(管控中心下方吊裝孔)
# 12台沿北牆東段(東北角)集中, 牆線 y=86.49+0.104*(x+21.92)
for i in range(P['pumps']):
    px = 14.0 + i * 1.9
    wall_y = 86.49 + 0.104 * (px + 21.92)
    py = wall_y - 2.6
    big = (i % 2 == 0)
    r = 0.58 if big else 0.46
    # 沉水泵圓筒機身半浸水中 (水面0.40, 機身頂約1.15)
    cyl(f'PumpBody_{i:02d}', (px, py, 0.55), r, 1.2, M_PIPE, COL['Equipment_抽水機樓梯'], vertices=20)
    cyl(f'PumpCap_{i:02d}', (px, py, 1.22), r*0.72, 0.18, M_STEEL, COL['Equipment_抽水機樓梯'], vertices=16)
    # 細立管 (每台一支, 貼牆)
    cyl(f'PumpPipe_{i:02d}', (px, py + 1.15, H / 2), 0.10 if big else 0.08, H, M_PIPE, COL['Equipment_抽水機樓梯'], vertices=10)
    # 吊鏈 + 電纜垂下 (兩條細線, 略斜)
    cyl(f'PumpChain_{i:02d}', (px - 0.35, py + 0.55, H / 2 + 0.8), 0.022, H - 1.6, M_DARK, COL['Equipment_抽水機樓梯'], vertices=6, rot=(0.03, 0.02, 0))
    cyl(f'PumpCable_{i:02d}', (px + 0.38, py + 0.45, H / 2 + 0.5), 0.030, H - 1.0, M_DARK, COL['Equipment_抽水機樓梯'], vertices=6, rot=(-0.04, -0.03, 0))
# 兩支粗立管 (大泵出水管) 在抽水區西側, 頂部彎頭穿牆
for i, px in enumerate((11.2, 12.6)):
    wall_y = 86.49 + 0.104 * (px + 21.92); py = wall_y - 1.15
    cyl(f'PumpMainRiser_{i}', (px, py, H / 2 - 0.4), 0.44, H - 0.8, M_PIPE, COL['Equipment_抽水機樓梯'], vertices=24)
    cyl(f'PumpMainElbow_{i}', (px, py + 0.55, H - 0.85), 0.42, 1.3, M_PIPE, COL['Equipment_抽水機樓梯'], vertices=20, rot=(1.5708, 0, 0))
    for bz in (2.6, 5.4):
        cyl(f'PumpMainBand_{i}_{int(bz)}', (px, py, bz), 0.47, 0.16, M_STEEL, COL['Equipment_抽水機樓梯'], vertices=24)
# 頂板吊裝開口透光 (抽水區上方亮區)
box('PumpCeilingOpening', (24.0, 88.6, H - 0.12), (25, 3.4, 0.18),
    simple('PumpOpeningGlow', (0.92, 0.95, 0.98), 0.4, emission=(0.88, 0.93, 0.98), estr=3.2),
    COL['Equipment_抽水機樓梯'], rot_z=0.104)
box('PumpBacklight', (24.5, 90.6, 4.0), (27, 0.2, 6.8),
    simple('PumpGlow', (0.85, 0.90, 0.95), 0.5, emission=(0.8, 0.88, 0.95), estr=0.02),
    COL['Equipment_抽水機樓梯'], rot_z=0.104)

# ================= 入口樓梯 (北端中央管控中心正下方, 三段折返) =================
# 使用者指正: 樓梯在俯視圖正上(北端中央), 自管控中心下去.
# 造型參考照9...秘密基地.jpg: 鋼構三段折返(下段由步道平台起/中段折返/上段通頂板開口),
# 深色鋼樑梯樑+開放式格柵踏板(鏤空)+金屬網欄杆+扶手下連續LED燈條暖光,
# 梯底接木棧平台旁有紅色救生圈, 頂部開口透天光.
M_GRATE = simple('StairGrating_格柵踏板', (0.22, 0.22, 0.24), 0.55, 0.7)
M_MESH = bpy.data.materials.new('StairMeshRail_金屬網欄杆'); M_MESH.use_nodes = True
_mb = principled(M_MESH)
_mb.inputs['Base Color'].default_value = (0.35, 0.36, 0.38, 1)
_mb.inputs['Alpha'].default_value = 0.38; _mb.inputs['Roughness'].default_value = 0.5
_mb.inputs['Metallic'].default_value = 0.6
try: M_MESH.surface_render_method = 'DITHERED'
except Exception: pass
M_LEDSTRIP = simple('StairLEDStrip_扶手燈條', (1.0, 0.85, 0.62), 0.4,
                    emission=(1.0, 0.80, 0.52), estr=2.5)
def sloped_box(name, loc, dims, mat, rot_x):
    bpy.ops.mesh.primitive_cube_add(location=loc)
    o = bpy.context.active_object; o.name = name
    o.dimensions = dims; o.rotation_euler[0] = rot_x
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if mat: o.data.materials.append(mat)
    for c in list(o.users_collection): c.objects.unlink(o)
    return link(o, COL['Equipment_抽水機樓梯'])
# 三段: 每段 rise 2.7m, run 6.1m (18階), 梯寬1.4, 三跑並列 x=-0.6/1.1/2.8
flights = [(-0.6, 73.0, 1, P['deck_z']),          # 下段: 南->北上升
           (1.1, 79.1, -1, P['deck_z'] + 2.7),    # 中段: 北->南折返上升
           (2.8, 73.0, 1, P['deck_z'] + 5.4)]     # 上段: 南->北通頂板開口
stair_boxes = []
for fx, fy0, direction, fz0 in flights:
    for i in range(18):
        stair_boxes.append((fx, fy0 + direction * i * 0.34, fz0 + i * 0.15, 1.4, 0.26, 0.05, 0))
merged_boxes('EntranceStairs_格柵踏板', stair_boxes, M_GRATE, COL['Equipment_抽水機樓梯'])
for fx, fy0, direction, fz0 in flights:
    ang = math.atan2(2.7, 6.1) * direction
    cy = fy0 + direction * 3.05; cz = fz0 + 1.35
    for sx in (fx - 0.72, fx + 0.72):
        sloped_box('StairStringer_梯樑', (sx, cy, cz - 0.22), (0.09, 6.9, 0.42), M_DARK, ang)
        sloped_box('StairMeshRail_網欄杆', (sx, cy, cz + 0.48), (0.03, 6.9, 0.85), M_MESH, ang)
        sloped_box('StairHandrail_扶手', (sx, cy, cz + 0.95), (0.07, 6.9, 0.07), M_STEEL, ang)
        sloped_box('StairLEDStrip_燈條', (sx, cy, cz + 0.88), (0.04, 6.9, 0.04), M_LEDSTRIP, ang)
# 折返平台 (北端/南端各一)
box('StairLandingN', (0.25, 80.0, P['deck_z'] + 2.7), (3.4, 1.7, 0.14), M_GRATE, COL['Equipment_抽水機樓梯'])
box('StairLandingS', (1.95, 72.2, P['deck_z'] + 5.4), (3.4, 1.7, 0.14), M_GRATE, COL['Equipment_抽水機樓梯'])
# 頂板開口透天光 + 出口井道
box('StairTopOpening', (2.8, 79.8, H - 0.10), (2.2, 3.2, 0.16),
    simple('StairOpeningGlow', (0.92, 0.95, 0.98), 0.4, emission=(0.88, 0.93, 0.98), estr=3.0),
    COL['Equipment_抽水機樓梯'])
box('StairExitShaft', (1.1, 84.8, 7.2), (5.2, 2.6, 3.6), M_CONC, COL['Equipment_抽水機樓梯'])
# 紅色救生圈 (梯底木棧平台旁)
bpy.ops.mesh.primitive_torus_add(major_radius=0.34, minor_radius=0.11,
                                 major_segments=24, minor_segments=10,
                                 location=(5.08, 71.08, 1.35))
_lb = bpy.context.active_object; _lb.name = 'Lifebuoy_救生圈'
_lb.rotation_mode = 'QUATERNION'
_lb.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(Vector((-0.7071, -0.7071, 0)))  # 掛樓梯旁柱(5.5,71.5)西南面
_lb.data.materials.append(simple('LifebuoyRed', (0.85, 0.16, 0.10), 0.55))
for _c in list(_lb.users_collection): _c.objects.unlink(_lb)
link(_lb, COL['Equipment_抽水機樓梯'])
_ld = bpy.data.lights.new('StairLight', 'POINT'); _ld.energy = 900; _ld.color = (1.0, 0.82, 0.60)
_lo = bpy.data.objects.new('StairLight', _ld); _lo.location = (1.1, 77.5, 6.5)
link(_lo, COL['Lights_燈光'])

# 虛擬人物已依使用者指正全數刪除 (2026-12-14)

# 頂板暖色補光 (無陰影, 模擬 LED 上照漫射)
for i, (fx, fy) in enumerate([(-10,-32),(-11,-2),(-9,28),(-2,54),(8,76)]):
    ld = bpy.data.lights.new(f'CeilFill_{i}', 'POINT')
    ld.energy = 320; ld.color = (1.0, 0.80, 0.58); ld.use_shadow = False
    lo = bpy.data.objects.new(f'CeilFill_{i}', ld)
    lo.location = (fx, fy, 6.8)
    link(lo, COL['Lights_燈光'])

# ================= 相機 =================
def camera(name, loc, target, lens=24, ortho=None):
    cd = bpy.data.cameras.new(name); cd.lens = lens; cd.clip_end = 600
    if ortho:
        cd.type = 'ORTHO'; cd.ortho_scale = ortho
    o = bpy.data.objects.new(name, cd); o.location = loc
    direction = Vector(target) - Vector(loc)
    o.rotation_mode = 'QUATERNION'
    o.rotation_quaternion = direction.to_track_quat('-Z', 'Y')
    link(o, COL['Cameras_相機'])
    return o

# 1 全景站位: 大平台(參訪區南端)看向北邊長廊/抽水機端
camera('Cam1_PanoWide', (-8, 38, 2.7), (-4, 78, 2.0), lens=14)
# 2 橫式對位定稿: 平台北緣/西腿南端 (-10,46,2.5) yaw21deg(北偏東) pitch-10deg lens24, 對 PXL_20261212_031900467
camera('Cam2_Horizontal', (-10, 46, 2.5), (4.12, 82.78, -4.45), lens=24)
# 3 直式: 同區仰角含採光井(4號推測位置)
camera('Cam3_Vertical', (3.5, 38, 1.9), (-4, 78, 5.8), lens=20)
# 4 俯視全池平面 (渲染時隱藏頂板, 後製加註解)
camera('Cam4_Plan', (6, 17, 210), (6, 17, 0), ortho=168)
scene.camera = bpy.data.objects['Cam1_PanoWide']

print(f"objects={len(bpy.data.objects)} columns={len(col_pts)} tofu={len(tofu_boxes)}")
bpy.ops.wm.save_as_mainfile(filepath=OUT)
print(f"SAVED {OUT}")
