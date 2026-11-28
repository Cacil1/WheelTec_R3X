#!/usr/bin/env python3
"""
check_urdf_geometry.py - 读URDF，计算每个 collision/visual mesh 的世界坐标包围盒
用法:
  python3 check_urdf_geometry.py <urdf文件> --mesh-dir <meshes目录>
例:
  python3 check_urdf_geometry.py ../urdf/r3x.urdf --mesh-dir .
"""
import sys, os, math, struct
import xml.etree.ElementTree as ET

# ---------- STL 读取（返回8个包围盒角点） ----------
def stl_aabb(path):
    """返回STL包围盒 (min_x,max_x,min_y,max_y,min_z,max_z)，自动识别binary/ascii"""
    import struct as _s
    with open(path, 'rb') as f:
        f.seek(80)          # 跳过80字节头
        rest = f.read()

    # 二进制判定：80字节头 + 4字节面数 + 面数×50字节 = 文件总长
    is_binary = False
    n_tri = 0
    if len(rest) >= 4:
        (n_tri,) = _s.unpack('<I', rest[:4])
        if len(rest) - 4 == n_tri * 50:
            is_binary = True

    verts = []
    if is_binary:
        body = rest[4:]
        for i in range(n_tri):
            # 每个三角形50字节：法线12 + 顶点36 + 属性2
            d = _s.unpack('<12f', body[i*50 : i*50+48])   # 法线3 + 顶点9，共12个float
            for k in range(3):
                verts.append((d[3+k*3], d[4+k*3], d[5+k*3]))
    else:
        text = rest.decode('utf-8', errors='ignore')
        for line in text.splitlines():
            parts = line.strip().split()
            if len(parts) == 4 and parts[0] == 'vertex':
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))

    if not verts:
        raise RuntimeError(f"无法从 {path} 读取顶点")
    xs=[v[0] for v in verts]; ys=[v[1] for v in verts]; zs=[v[2] for v in verts]
    return (min(xs),max(xs),min(ys),max(ys),min(zs),max(zs))

# ---------- 变换工具 ----------
def rpy_to_R(r,p,y):
    cr,sr,cp,sp,cy,sy = math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    # R = Rz(y)·Ry(p)·Rx(r)
    return (
        (cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr),
        (sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr),
        (-sp,   cp*sr,            cp*cr),
    )
def mul(R1,t1,R2,t2):  # (R1,t1)∘(R2,t2)
    R = tuple(tuple(sum(R1[i][k]*R2[k][j] for k in range(3)) for j in range(3)) for i in range(3))
    t = tuple(sum(R1[i][k]*t2[k] for k in range(3)) + t1[i] for i in range(3))
    return R,t
def xform(R,t,p):
    return tuple(sum(R[i][k]*p[k] for k in range(3)) + t[i] for i in range(3))
def parse_origin(elem):
    if elem is None: return (1,0,0),(0,0,0),(0,0,0),(1,1,1)
    o = elem.find('origin')
    xyz = tuple(float(v) for v in (o.get('xyz','0 0 0')).split()) if o is not None else (0,0,0)
    rpy = tuple(float(v) for v in (o.get('rpy','0 0 0')).split()) if o is not None else (0,0,0)
    return xyz, rpy, xyz, (1,1,1)

# ---------- 主流程 ----------
def main():
    args = sys.argv[1:]
    urdf = args[0]
    mesh_dir = args[args.index('--mesh-dir')+1] if '--mesh-dir' in args else '.'
    extra_scale = 1.0
    if '--force-scale' in args:
        extra_scale = float(args[args.index('--force-scale')+1])  # STL是mm但URDF没写scale时用 0.001

    tree = ET.parse(urdf); root = tree.getroot()
    joints = {}          # child_link -> (parent_link, xyz, rpy)
    for j in root.findall('joint'):
        p = j.find('parent').get('link'); c = j.find('child').get('link')
        o = j.find('origin')
        xyz = tuple(float(v) for v in (o.get('xyz','0 0 0') if o is not None else '0 0 0').split())
        rpy = tuple(float(v) for v in (o.get('rpy','0 0 0') if o is not None else '0 0 0').split())
        joints[c] = (p, xyz, rpy)
    all_links = {l.get('name') for l in root.findall('link')}
    root_link = next(l for l in all_links if l not in joints)
    print(f"根link: {root_link}\n")

    def world_tf(link):
        R = ((1,0,0),(0,1,0),(0,0,1))
        t = (0.0, 0.0, 0.0)
        chain = []
        cur = link
        while cur in joints:
            p, xyz, rpy = joints[cur]
            chain.append((p, xyz, rpy))
            cur = p
        for p, xyz, rpy in reversed(chain):
            R, t = mul(R, t, rpy_to_R(*rpy), xyz)
        return R, t

    print(f"{'link':<14}{'类型':<10}{'mesh':<16}{'世界min_z(m)':>13}{'世界max_z(m)':>13}  判定")
    print('-'*80)
    for link in root.findall('link'):
        Rl,tl = world_tf(link.get('name'))
        for tag in ('collision','visual'):
            for elem in link.findall(tag):
                mesh = elem.find('geometry/mesh')
                if mesh is None:
                    # 几何体（cylinder/sphere/box）：算原点即可
                    o = elem.find('origin')
                    xyz = tuple(float(v) for v in (o.get('xyz','0 0 0') if o is not None else '0 0 0').split())
                    w = xform(Rl,tl,xyz)
                    print(f"{link.get('name'):<14}{tag:<10}{'(几何体)':<16}{w[2]:>13.4f}{w[2]:>13.4f}  (原点)")
                    continue
                fn = mesh.get('filename').split('/')[-1]
                sc = tuple(float(v) for v in mesh.get('scale','1 1 1').split())
                sc = tuple(s*extra_scale for s in sc)
                o = elem.find('origin')
                xyz = tuple(float(v) for v in (o.get('xyz','0 0 0') if o is not None else '0 0 0').split())
                rpy = tuple(float(v) for v in (o.get('rpy','0 0 0') if o is not None else '0 0 0').split())
                bb = stl_aabb(os.path.join(mesh_dir, fn))
                corners = [(x*sc[0],y*sc[1],z*sc[2])
                           for x in (bb[0],bb[1]) for y in (bb[2],bb[3]) for z in (bb[4],bb[5])]
                Rm,tm = rpy_to_R(*rpy), xyz
                pts = [xform(Rl,tl, xform(Rm,tm,c)) for c in corners]
                zmin = min(p[2] for p in pts); zmax = max(p[2] for p in pts)
                verdict = ''
                if tag=='collision':
                    if zmin < -0.003: verdict='[!] 陷入地面'
                    elif zmin < 0.003: verdict='✓ 触地'
                    else: verdict='悬空'
                print(f"{link.get('name'):<14}{tag:<10}{fn:<16}{zmin:>13.4f}{zmax:>13.4f}  {verdict}")
    print('-'*80)
    print("判定标准(仅collision): 触地=±3mm内; 陷入=低于-3mm; base_link应悬空(>3mm)")

if __name__ == '__main__':
    main()
