#!/usr/bin/env python3
"""
大樹林滯洪池 B池 v3.1 -> model.glb
幾何參數與 ../build_dashulin.py 完全一致 (同一參數化模型),
以純 Python 重建幾何寫出 glTF Binary, 不需 Blender / GPU.
座標: Blender (x東, y北, z上) -> glTF (x, z, -y)
物件依群組+材質合併; 混凝土以 vertex color 烘入水漬帶與斑駁.
"""
import json, math, os, random, struct, sys
import numpy as np

random.seed(42)
BASE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(BASE, "model.glb")

P = dict(height=9.0, col_diameter=1.0, beam_spacing=4.5, beam_w=0.40, beam_depth=0.55,
         tofu_spacing=3.0, tofu_size=1.9, tofu_h=0.08, tofu_offset=1.5, water_z=0.40, deck_z=0.88,
         deck_w=2.3, led_z=3.4, overflow_n=30, overflow_d=0.40, overflow_z=8.42, pumps=12)
H = P['height']
POLY = [(-17.76,-44.01),(1.48,-58.54),(8.43,-55.87),(6.28,-34.25),(-1.36,-12.50),
        (-10.91,-2.99),(-12.31,7.10),(20.38,65.08),(45.44,93.50),(-21.92,86.49)]

def pip(pt, poly=POLY):
    x, y = pt; inside = False
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2-x1)*(y-y1)/(y2-y1)+x1:
            inside = not inside
    return inside

def dist_to_poly(pt, poly=POLY):
    x, y = pt; best = 1e9
    for i in range(len(poly)):
        ax, ay = poly[i]; bx, by = poly[(i+1) % len(poly)]
        dx, dy = bx-ax, by-ay
        t = max(0, min(1, ((x-ax)*dx+(y-ay)*dy)/(dx*dx+dy*dy+1e-9)))
        best = min(best, math.hypot(x-(ax+t*dx), y-(ay+t*dy)))
    return best

# ---------- materials: name -> (rough, metal, emissive, alpha, doubleSide) ----------
LED_COLORS = {'warm':(1.0,0.55,0.20),'red':(1.0,0.13,0.05),'green':(0.12,1.0,0.32),
              'teal':(0.1,0.85,0.9),'amber':(1.0,0.68,0.25)}
MATS = {
 'Concrete':      dict(rough=0.85, metal=0.0),
 'ConcreteCeil':  dict(rough=0.85, metal=0.0),
 'Tofu':          dict(rough=0.85, metal=0.0),
 'Gravel':        dict(rough=0.95, metal=0.0),
 'Deck':          dict(rough=0.50, metal=0.0),
 'Steel':         dict(rough=0.42, metal=0.85),
 'DarkMetal':     dict(rough=0.55, metal=0.6),
 'Pipe':          dict(rough=0.38, metal=0.8),
 'Water':         dict(rough=0.06, metal=0.0, alpha=0.55, double=True),
 'SkyMirror':     dict(rough=0.15, metal=0.6, emissive=(0.55,0.62,0.70), double=True),
 'SkyPerf':       dict(rough=0.5,  metal=0.2, emissive=(0.45,0.52,0.60)),
 'SkyFrame':      dict(rough=0.45, metal=0.7),
 'OverflowGlow':  dict(rough=0.6,  metal=0.0, emissive=(1.0,0.66,0.24)),
 'GlowPanel':     dict(rough=0.4,  metal=0.0, emissive=(0.85,0.90,0.95)),
 'StairGrate':    dict(rough=0.55, metal=0.7),
 'StairMesh':     dict(rough=0.5,  metal=0.6, alpha=0.38, double=True),
 'LEDStrip':      dict(rough=0.4,  metal=0.0, emissive=(1.0,0.80,0.52)),
 'Lifebuoy':      dict(rough=0.55, metal=0.0),
}
for k, c in LED_COLORS.items():
    MATS[f'LED_{k}'] = dict(rough=0.4, metal=0.0, emissive=c)

# albedo (linear-ish, will be vertex color; glTF expects linear vertex colors)
def srgb(c): return tuple(v**2.2 for v in c)
ALBEDO = {
 'Concrete': srgb((0.49,0.47,0.43)), 'ConcreteCeil': srgb((0.55,0.52,0.47)),
 'Tofu': srgb((0.52,0.45,0.34)), 'Gravel': srgb((0.58,0.54,0.45)),
 'Deck': srgb((0.33,0.29,0.26)), 'Steel': srgb((0.35,0.37,0.40)),
 'DarkMetal': srgb((0.10,0.10,0.11)), 'Pipe': srgb((0.55,0.57,0.58)),
 'Water': (0.10,0.14,0.12), 'SkyMirror': srgb((0.92,0.95,0.97)),
 'SkyPerf': srgb((0.60,0.66,0.72)), 'SkyFrame': srgb((0.45,0.44,0.40)),
 'OverflowGlow': srgb((0.95,0.78,0.42)), 'GlowPanel': srgb((0.92,0.95,0.98)),
 'StairGrate': srgb((0.22,0.22,0.24)), 'StairMesh': srgb((0.35,0.36,0.38)),
 'LEDStrip': srgb((1.0,0.85,0.62)), 'Lifebuoy': srgb((0.85,0.16,0.10)),
}
for k, c in LED_COLORS.items():
    ALBEDO[f'LED_{k}'] = c
STAIN = {'Concrete':1.05}  # 水漬帶高度

# ---------- mesh builder ----------
class Builder:
    def __init__(self):
        self.pos=[]; self.nor=[]; self.col=[]; self.idx=[]
    def tri(self, a, b, c, color):
        a,b,c = np.array(a,float),np.array(b,float),np.array(c,float)
        n = np.cross(b-a, c-a); L = np.linalg.norm(n)
        if L < 1e-9: return
        n = n/L
        base = len(self.pos)
        for v in (a,b,c):
            self.pos.append(v); self.nor.append(n); self.col.append(color(v))
        self.idx += [base, base+1, base+2]
    def quad(self, a, b, c, d, color):
        self.tri(a,b,c,color); self.tri(a,c,d,color)

BUILDERS = {}   # (group, mat) -> Builder
def B(group, mat):
    return BUILDERS.setdefault((group, mat), Builder())

def color_fn(mat):
    base = np.array(ALBEDO[mat], float)
    if mat in STAIN:
        zmax = STAIN[mat]
        def f(v):
            t = min(1.0, max(0.0, (v[2]-0.1)/(zmax-0.1)))
            stain = 0.06 + 0.94*(t**0.65)
            noise = 0.90 + 0.10*math.sin(v[0]*2.1+v[1]*1.7+v[2]*3.3)
            return tuple(base*stain*noise)
        return f
    if mat == 'Gravel':
        def f(v):
            # 卵石斑點: 高頻 hash 噪點 (格網頂點色)
            h = math.sin(math.floor(v[0]*2.7)*127.1 + math.floor(v[1]*2.7)*311.7)*43758.5453
            speck = 0.58 + 0.72*(h-math.floor(h))
            return tuple(base*speck)
        return f
    if mat in ('ConcreteCeil','Tofu','Deck'):
        def f(v):
            noise = 0.88 + 0.12*math.sin(v[0]*1.9+v[1]*2.3+v[2]*1.1)
            return tuple(base*noise)
        return f
    return lambda v: tuple(base)

def rot_z(a):
    c,s = math.cos(a), math.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]], float)
def rot_x(a):
    c,s = math.cos(a), math.sin(a)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]], float)
def rot_y(a):
    c,s = math.cos(a), math.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]], float)

BOX_FACES = [(0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
BOX_CORN = [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]
def box(group, mat, center, dims, R=None):
    b = B(group, mat); cf = color_fn(mat)
    cen = np.array(center, float); d = np.array(dims, float)/2
    pts = []
    for s in BOX_CORN:
        local = np.array(s, float)*d
        pts.append(cen + (R@local if R is not None else local))
    for f in BOX_FACES:
        b.quad(pts[f[0]], pts[f[1]], pts[f[2]], pts[f[3]], cf)

def cyl(group, mat, center, radius, depth, R=None, seg=20, cap=True):
    b = B(group, mat); cf = color_fn(mat)
    cen = np.array(center, float)
    def xf(local):
        return cen + (R@local if R is not None else local)
    ring_b, ring_t = [], []
    for k in range(seg):
        a = 2*math.pi*k/seg
        ring_b.append(xf(np.array([radius*math.cos(a), radius*math.sin(a), -depth/2])))
        ring_t.append(xf(np.array([radius*math.cos(a), radius*math.sin(a),  depth/2])))
    for k in range(seg):
        j = (k+1) % seg
        b.quad(ring_b[k], ring_b[j], ring_t[j], ring_t[k], cf)
    if cap:
        cb, ct = xf(np.array([0,0,-depth/2.])), xf(np.array([0,0,depth/2.]))
        for k in range(seg):
            j = (k+1) % seg
            b.tri(cb, ring_b[j], ring_b[k], cf)
            b.tri(ct, ring_t[k], ring_t[j], cf)

def prism(group, mat, poly, z0, z1):
    b = B(group, mat); cf = color_fn(mat)
    n = len(poly)
    # ear-clip-free: fan from centroid works for star-shaped-ish; use triangulate via shapely-free ear clipping
    def area2(p): return sum(p[i][0]*p[(i+1)%len(p)][1]-p[(i+1)%len(p)][0]*p[i][1] for i in range(len(p)))
    pts = list(poly)
    if area2(pts) < 0: pts = pts[::-1]
    def cross(o,a,c): return (a[0]-o[0])*(c[1]-o[1])-(a[1]-o[1])*(c[0]-o[0])
    def in_tri(p,a,b,c):
        return cross(a,b,p)>=0 and cross(b,c,p)>=0 and cross(c,a,p)>=0
    idx = list(range(len(pts))); tris=[]
    guard=0
    while len(idx) > 3 and guard < 500:
        guard+=1; ear=False
        for ii in range(len(idx)):
            i0,i1,i2 = idx[ii-1], idx[ii], idx[(ii+1)%len(idx)]
            a,b_,c = pts[i0],pts[i1],pts[i2]
            if cross(a,b_,c) <= 0: continue
            if any(in_tri(pts[j],a,b_,c) for j in idx if j not in (i0,i1,i2)): continue
            tris.append((i0,i1,i2)); idx.pop(ii); ear=True; break
        if not ear: break
    if len(idx)==3: tris.append(tuple(idx))
    for i0,i1,i2 in tris:
        b.tri((*pts[i0],z1),(*pts[i1],z1),(*pts[i2],z1),cf)          # top CCW
        b.tri((*pts[i0],z0),(*pts[i2],z0),(*pts[i1],z0),cf)          # bottom
    for i in range(n):
        j=(i+1)%n
        a,b_ = poly[i],poly[j]
        # outward side (poly order as given in build script)
        b.quad((*a,z0),(*b_,z0),(*b_,z1),(*a,z1),cf)

def oct_ring(group, mat, cx, cy, r_out, z_out, r_in, z_in):
    b = B(group, mat); cf = color_fn(mat)
    outer, inner = [], []
    for k in range(8):
        a = math.radians(22.5+k*45)
        outer.append((cx+r_out*math.cos(a), cy+r_out*math.sin(a), z_out))
        inner.append((cx+r_in*math.cos(a), cy+r_in*math.sin(a), z_in))
    for k in range(8):
        j=(k+1)%8
        b.quad(outer[k], outer[j], inner[j], inner[k], cf)
        b.quad(outer[j], outer[k], inner[k], inner[j], cf)  # double side approx

def torus(group, mat, center, R_major, r_minor, R=None, seg=24, seg2=10):
    b = B(group, mat); cf = color_fn(mat)
    cen = np.array(center, float)
    def pt(i,j):
        a=2*math.pi*i/seg; t=2*math.pi*j/seg2
        local=np.array([(R_major+r_minor*math.cos(t))*math.cos(a),
                        (R_major+r_minor*math.cos(t))*math.sin(a),
                        r_minor*math.sin(t)])
        return cen + (R@local if R is not None else local)
    for i in range(seg):
        for j in range(seg2):
            b.quad(pt(i,j),pt(i+1,j),pt(i+1,j+1),pt(i,j+1),cf)

def sphere(group, mat, center, r, seg=14, rings=9):
    b = B(group, mat); cf = color_fn(mat)
    cen=np.array(center,float)
    def pt(i,j):
        a=2*math.pi*i/seg; ph=math.pi*j/rings
        return cen+np.array([r*math.sin(ph)*math.cos(a), r*math.sin(ph)*math.sin(a), r*math.cos(ph)])
    for i in range(seg):
        for j in range(rings):
            b.quad(pt(i,j),pt(i+1,j),pt(i+1,j+1),pt(i,j+1),cf)

# ================= geometry (mirror build_dashulin.py) =================
xs=[p[0] for p in POLY]; ys=[p[1] for p in POLY]
X0,X1,Y0,Y1=min(xs),max(xs),min(ys),max(ys)

prism('WaterTofu','Gravel',POLY,-0.35,-0.04)
# 礫石面: 細分格網 + 卵石頂點色噪點 (頂面 z≈0, 微起伏)
_gb = B('WaterTofu','Gravel'); _gcf = color_fn('Gravel')
_cell = 0.65
_gx = X0 if False else min(p[0] for p in POLY)
_gy = min(p[1] for p in POLY)
_x1 = max(p[0] for p in POLY); _y1 = max(p[1] for p in POLY)
_ix = 0
while _gx + _ix*_cell < _x1:
    _iy = 0
    while _gy + _iy*_cell < _y1:
        cx0 = _gx + _ix*_cell; cy0 = _gy + _iy*_cell
        if pip((cx0+_cell/2, cy0+_cell/2)):
            def _z(xx, yy):
                h = math.sin(math.floor(xx*2.7)*127.1 + math.floor(yy*2.7)*311.7)*43758.5453
                return -0.015 + 0.03*(h-math.floor(h))
            _cc = _gcf((cx0+_cell/2, cy0+_cell/2, 0.0))
            _gb.quad((cx0,cy0,_z(cx0,cy0)), (cx0+_cell,cy0,_z(cx0+_cell,cy0)),
                     (cx0+_cell,cy0+_cell,_z(cx0+_cell,cy0+_cell)),
                     (cx0,cy0+_cell,_z(cx0,cy0+_cell)), lambda v, c=_cc: c)
        _iy += 1
    _ix += 1
for i in range(len(POLY)):
    ax,ay=POLY[i]; bx,by=POLY[(i+1)%len(POLY)]
    mx,my=(ax+bx)/2,(ay+by)/2
    length=math.hypot(bx-ax,by-ay); ang=math.atan2(by-ay,bx-ax)
    nx,ny=math.sin(ang),-math.cos(ang)
    if pip((mx+nx*1.5,my+ny*1.5)): nx,ny=-nx,-ny
    box('Structure','Concrete',(mx+nx*0.3,my+ny*0.3,H/2),(length+0.6,0.6,H),rot_z(ang))
prism('Ceiling','ConcreteCeil',POLY,H,H+0.45)

bs=P['beam_spacing']; beam_boxes=[]
gx=-12.5+bs*math.floor((X0+12.5)/bs)
while gx<=X1:
    y=Y0
    while y<Y1:
        if pip((gx,y+bs/2)):
            beam_boxes.append((gx,y+bs/2,H-P['beam_depth']/2,P['beam_w'],bs+0.02,P['beam_depth'],0))
        y+=bs
    gx+=bs
gy=-45.5+bs*math.floor((Y0+45.5)/bs)
while gy<=Y1:
    x=X0
    while x<X1:
        if pip((x+bs/2,gy)):
            beam_boxes.append((x+bs/2,gy,H-P['beam_depth']/2,bs+0.02,P['beam_w'],P['beam_depth'],0))
        x+=bs
    gy+=bs
for cx,cy,cz,dx,dy,dz,rz in beam_boxes:
    box('Ceiling','ConcreteCeil',(cx,cy,cz),(dx,dy,dz))
print(f"beams={len(beam_boxes)}")

col_pts=[(x,y) for x in (-12.5,-3.5,5.5,14.5,23.5)
         for y in (-45.5+9.0*j for j in range(17))
         if pip((x,y)) and dist_to_poly((x,y))>3.0]
print(f"columns={len(col_pts)}")
for i,(cx,cy) in enumerate(col_pts):
    # 柱身分段建模使水漬漸層集中柱腳; 柱底直接沒入礫石面 (深處基礎不顯示, 無露出基座)
    for z0,z1 in ((-0.25,0.35),(0.35,0.75),(0.75,1.15),(1.15,H)):
        cyl('Structure','Concrete',(cx,cy,(z0+z1)/2),P['col_diameter']/2,z1-z0,seg=24)
    if cy<10: color='green' if i%2 else 'warm'
    elif cy<50: color='warm' if i%2 else 'amber'
    else: color='red' if i%2 else 'warm'
    for sgn in (-1,1):
        box('LED','DarkMetal',(cx+sgn*0.60,cy,P['led_z']),(0.26,0.26,0.40))
        box('LED',f'LED_{color}',(cx+sgn*0.60,cy,P['led_z']-0.23),(0.20,0.20,0.06))

# 豆腐塊: 四柱之間 3x3 (柱距 9 m / 板距 3.0 m), 格網相對柱心偏移半格 1.5 m
# (柱落在板縫交叉處, 依 7c11bd4b 照片); 板 1.9x1.9x0.08 薄板, 縫寬 1.1 m 礫石,
# 頂面 z=0.08 約與礫石面齊平. 邊緣跨格網延續, 距牆 <=1.0 m 者省略.
tofu=[(-12.5+P['tofu_offset']+P['tofu_spacing']*i, -45.5+P['tofu_offset']+P['tofu_spacing']*j)
      for i in range(25) for j in range(50)
      if pip((-11.0+3.0*i,-44.0+3.0*j)) and dist_to_poly((-11.0+3.0*i,-44.0+3.0*j))>1.0]
for tx,ty in tofu:
    box('WaterTofu','Tofu',(tx,ty,P['tofu_h']/2-0.01),(P['tofu_size'],P['tofu_size'],P['tofu_h']))
print(f"tofu={len(tofu)}")
prism('Water','Water',POLY,P['water_z']-0.02,P['water_z'])

deck_rects=[(-15.0,45.5,-15.0,78.0),(-2.0,45.5,-2.0,78.0),(-15.0,78.0,4.0,78.0),
 # 平台接合圍裙 (2026-12-14 指正): 西腿與平台西緣原有0.37m缺口、東腿僅0.73m重疊;
 # 圍裙y[43.35,45.65]同高, 西x[-16.03,-12.67]東x[-4.03,-0.87], 與平台重疊>0.8m
 (-15.9,44.5,-12.8,44.5),(-3.9,44.5,-1.0,44.5)]
platform=(-13.5,34.5,-2.5,45.5)
planks=[]; supports=[]
def deck_segment(x1,y1,x2,y2,width):
    length=math.hypot(x2-x1,y2-y1); ang=math.atan2(y2-y1,x2-x1)
    n=int(length/0.30)
    for i in range(n+1):
        t=i/max(n,1); px,py=x1+(x2-x1)*t,y1+(y2-y1)*t
        if pip((px,py)): planks.append((px,py,P['deck_z']-0.05,0.26,width,0.10,ang))
    m=int(length/3.0)
    for i in range(m+1):
        t=i/max(m,1); px,py=x1+(x2-x1)*t,y1+(y2-y1)*t
        if not pip((px,py)): continue
        for sgn in (-1,1):
            ox,oy=-math.sin(ang)*sgn*(width/2-0.18),math.cos(ang)*sgn*(width/2-0.18)
            supports.append((px+ox,py+oy,P['deck_z']/2-0.05,0.14,0.14,P['deck_z']-0.1,0))
for r in deck_rects: deck_segment(*r,P['deck_w'])
px=platform[0]+0.15
while px<=platform[2]:
    py=platform[1]+0.5
    while py<=platform[3]:
        if pip((px,py)): planks.append((px,py,P['deck_z']-0.05,0.26,1.02,0.10,0))
        py+=1.0
    px+=0.30
for px in range(int(platform[0]),int(platform[2]),4):
    for py2 in range(int(platform[1]),int(platform[3]),4):
        if pip((px,py2)):
            supports.append((px,py2,P['deck_z']/2-0.05,0.16,0.16,P['deck_z']-0.1,0))
for cx,cy,cz,dx,dy,dz,rz in planks:
    box('Boardwalk','Deck',(cx,cy,cz),(dx,dy,dz),rot_z(rz) if rz else None)
for cx,cy,cz,dx,dy,dz,rz in supports:
    box('Boardwalk','DarkMetal',(cx,cy,cz),(dx,dy,dz))
print(f"planks={len(planks)} supports={len(supports)}")

sky_pos=[(-10.25,-32.75),(-5.75,-14.75),(-10.25,28.75),(-1.25,51.25),(12.25,69.25)]
for sx,sy in sky_pos:
    oct_ring('Ceiling','SkyMirror',sx,sy,1.05,H-0.48,0.64,H+0.55)
    cyl('Ceiling','SkyPerf',(sx,sy,H+0.55),0.64,0.06,seg=8)
    frame=[(sx,sy,H+0.48,2.1,0.07,0.07,0),(sx,sy,H+0.48,0.07,2.1,0.07,0)]
    for k in range(4):
        frame.append((sx,sy,H+0.48,2.1,0.06,0.06,math.radians(45+k*90)))
    for cx,cy,cz,dx,dy,dz,rz in frame:
        box('Ceiling','SkyFrame',(cx,cy,cz),(dx,dy,dz),rot_z(rz) if rz else None)

for i in range(P['overflow_n']):
    d=18.0+(i//3)*6.9+(i%3)*1.15
    seg1=math.hypot(20.38+12.31,65.08-7.10)
    if d<seg1:
        t=d/seg1; ox=-12.31+32.69*t; oy=7.10+57.98*t; nx,ny=-0.87,0.49
    else:
        t=(d-seg1)/math.hypot(45.44-20.38,93.50-65.08)
        ox=20.38+25.06*t; oy=65.08+28.42*t; nx,ny=-0.75,0.66
    ox+=nx*0.18; oy+=ny*0.18
    R=rot_z(math.radians(-56))@rot_y(math.radians(90))
    cyl('Structure','OverflowGlow',(ox,oy,P['overflow_z']),P['overflow_d']/2,0.15,R=R,seg=16)

for i in range(P['pumps']):
    px=14.0+i*1.9; wall_y=86.49+0.104*(px+21.92); py=wall_y-2.6
    big=(i%2==0); r=0.58 if big else 0.46
    cyl('Equipment','Pipe',(px,py,0.55),r,1.2,seg=18)
    cyl('Equipment','Steel',(px,py,1.22),r*0.72,0.18,seg=14)
    cyl('Equipment','Pipe',(px,py+1.15,H/2),0.10 if big else 0.08,H,seg=10)
    cyl('Equipment','DarkMetal',(px-0.35,py+0.55,H/2+0.8),0.022,H-1.6,seg=6)
    cyl('Equipment','DarkMetal',(px+0.38,py+0.45,H/2+0.5),0.030,H-1.0,seg=6)
for i,px in enumerate((11.2,12.6)):
    wall_y=86.49+0.104*(px+21.92); py=wall_y-1.15
    cyl('Equipment','Pipe',(px,py,H/2-0.4),0.44,H-0.8,seg=20)
    cyl('Equipment','Pipe',(px,py+0.55,H-0.85),0.42,1.3,R=rot_x(math.pi/2),seg=18)
    for bz in (2.6,5.4):
        cyl('Equipment','Steel',(px,py,bz),0.47,0.16,seg=20)
box('Equipment','GlowPanel',(24.0,88.6,H-0.12),(25,3.4,0.18),rot_z(0.104))
box('Equipment','GlowPanel',(24.5,90.6,4.0),(27,0.2,6.8),rot_z(0.104))

flights=[(-0.6,73.0,1,P['deck_z']),(1.1,79.1,-1,P['deck_z']+2.7),(2.8,73.0,1,P['deck_z']+5.4)]
for fx,fy0,direction,fz0 in flights:
    for i in range(18):
        box('Equipment','StairGrate',(fx,fy0+direction*i*0.34,fz0+i*0.15),(1.4,0.26,0.05))
for fx,fy0,direction,fz0 in flights:
    ang=math.atan2(2.7,6.1)*direction
    cy=fy0+direction*3.05; cz=fz0+1.35
    for sx in (fx-0.72,fx+0.72):
        box('Equipment','DarkMetal',(sx,cy,cz-0.22),(0.09,6.9,0.42),rot_x(ang))
        box('Equipment','StairMesh',(sx,cy,cz+0.48),(0.03,6.9,0.85),rot_x(ang))
        box('Equipment','Steel',(sx,cy,cz+0.95),(0.07,6.9,0.07),rot_x(ang))
        box('Equipment','LEDStrip',(sx,cy,cz+0.88),(0.04,6.9,0.04),rot_x(ang))
box('Equipment','StairGrate',(0.25,80.0,P['deck_z']+2.7),(3.4,1.7,0.14))
box('Equipment','StairGrate',(1.95,72.2,P['deck_z']+5.4),(3.4,1.7,0.14))
box('Equipment','GlowPanel',(2.8,79.8,H-0.10),(2.2,3.2,0.16))
box('Equipment','Concrete',(1.1,84.8,7.2),(5.2,2.6,3.6))
# 救生圈掛在樓梯旁柱 (5.5,71.5) 西南面: 環面貼柱面微傾, 中心高 1.35 m, 固定不隨水位
_lb_dir = np.array([-0.7071,-0.7071,0.0])          # 朝西南 (樓梯/步道側)
_lb_tan = np.array([-_lb_dir[1],_lb_dir[0],0.0])
_lb_R = np.column_stack([_lb_tan, np.array([0,0,1.0]), _lb_dir]) @ rot_x(0.10)
_lb_c = np.array([5.5,71.5,1.35]) + _lb_dir*(P['col_diameter']/2+0.10)
torus('Equipment','Lifebuoy',tuple(_lb_c),0.34,0.11,R=_lb_R)
# 掛勾: 柱面至環頂的小桿
_hook_c = np.array([5.5,71.5,1.72]) + _lb_dir*0.30
box('Equipment','Steel',tuple(_hook_c),(0.05,0.58,0.05),
    np.column_stack([_lb_tan,_lb_dir,np.array([0,0,1.0])]))
# 虛擬人物已依使用者指正全數刪除 (2026-12-14)

# ================= write GLB =================
def to_gltf(v):  # (x,y,z) blender -> (x,z,-y)
    return (v[0], v[2], -v[1])

groups = []
for (g,m) in BUILDERS:
    if g not in groups: groups.append(g)
mat_names = list(MATS.keys())

bin_chunks=[]; buffer_views=[]; accessors=[]; meshes=[]; nodes=[]
offset=0
def add_buffer(data, target):
    global offset
    pad=(4-len(data)%4)%4
    data=data+b'\x00'*pad
    buffer_views.append(dict(buffer=0, byteOffset=offset, byteLength=len(data), target=target))
    bin_chunks.append(data); offset+=len(data)
    return len(buffer_views)-1

total_tris=0
group_nodes={}
for g in groups:
    child_idx=[]
    for (gg,m),b in sorted(BUILDERS.items()):
        if gg!=g or not b.idx: continue
        pos=np.array([to_gltf(v) for v in b.pos],dtype=np.float32)
        nor=np.array([to_gltf(v) for v in b.nor],dtype=np.float32)
        col=np.array(b.col,dtype=np.float32)
        idx=np.array(b.idx,dtype=np.uint32)
        total_tris+=len(idx)//3
        pv=add_buffer(pos.tobytes(),34962); nv=add_buffer(nor.tobytes(),34962)
        cv=add_buffer(col.tobytes(),34962); iv=add_buffer(idx.tobytes(),34963)
        accessors.append(dict(bufferView=pv,componentType=5126,count=len(pos),type='VEC3',
                              min=pos.min(axis=0).tolist(),max=pos.max(axis=0).tolist()))
        pa=len(accessors)-1
        accessors.append(dict(bufferView=nv,componentType=5126,count=len(nor),type='VEC3')); na=len(accessors)-1
        accessors.append(dict(bufferView=cv,componentType=5126,count=len(col),type='VEC3')); ca=len(accessors)-1
        accessors.append(dict(bufferView=iv,componentType=5125,count=len(idx),type='SCALAR')); ia=len(accessors)-1
        meshes.append(dict(name=f'{g}_{m}',primitives=[dict(
            attributes=dict(POSITION=pa,NORMAL=na,COLOR_0=ca),indices=ia,
            material=mat_names.index(m))]))
        nodes.append(dict(name=f'{g}_{m}',mesh=len(meshes)-1))
        child_idx.append(len(nodes)-1)
    nodes.append(dict(name=g,children=child_idx))
    group_nodes[g]=len(nodes)-1

materials=[]
for name in mat_names:
    md=MATS[name]; alpha=md.get('alpha',1.0)
    mat=dict(name=name,
             pbrMetallicRoughness=dict(baseColorFactor=[1,1,1,alpha],
                                       metallicFactor=md.get('metal',0.0),
                                       roughnessFactor=md.get('rough',0.85)))
    if 'emissive' in md: mat['emissiveFactor']=list(md['emissive'])
    if alpha<1.0: mat['alphaMode']='BLEND'
    if md.get('double'): mat['doubleSided']=True
    materials.append(mat)

gltf=dict(asset=dict(version='2.0',generator='dashulin export_glb.py (parametric v3.1)'),
          scene=0, scenes=[dict(name='DashulinB',nodes=list(group_nodes.values()))],
          nodes=nodes, meshes=meshes, materials=materials,
          accessors=accessors, bufferViews=buffer_views,
          buffers=[dict(byteLength=offset)],
          extras=dict(columns=len(col_pts), tofu=len(tofu), triangles=total_tris,
                      skylights=sky_pos, note='units=meters, glTF Y-up, north=-Z'))
json_bytes=json.dumps(gltf,separators=(',',':')).encode()
json_bytes+=b' '*((4-len(json_bytes)%4)%4)
bin_bytes=b''.join(bin_chunks)
total=12+8+len(json_bytes)+8+len(bin_bytes)
with open(OUT,'wb') as f:
    f.write(struct.pack('<III',0x46546C67,2,total))
    f.write(struct.pack('<II',len(json_bytes),0x4E4F534A)); f.write(json_bytes)
    f.write(struct.pack('<II',len(bin_bytes),0x004E4942)); f.write(bin_bytes)
print(f"WROTE {OUT} {os.path.getsize(OUT)/1e6:.2f} MB tris={total_tris} groups={groups}")
