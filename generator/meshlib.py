import math

class Mesh:
    def __init__(self, name, material):
        self.name = name
        self.material = material
        self.tris = []

    def _add_tri(self, a, b, c, n):
        self.tris.append((a, b, c, n))

    def add_tri(self, a, b, c):
        ux, uy, uz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
        vx, vy, vz = c[0]-a[0], c[1]-a[1], c[2]-a[2]
        nx, ny, nz = uy*vz-uz*vy, uz*vx-ux*vz, ux*vy-uy*vx
        ln = math.sqrt(nx*nx+ny*ny+nz*nz) or 1.0
        self._add_tri(a, b, c, (nx/ln, ny/ln, nz/ln))

    def add_quad(self, a, b, c, d):
        self.add_tri(a, b, c)
        self.add_tri(a, c, d)

    def add_box(self, x0, x1, y0, y1, z0, z1):
        p = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),
             (x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
        cx, cy, cz = (x0+x1)/2,(y0+y1)/2,(z0+z1)/2
        for quad in [(0,1,2,3),(4,5,6,7),(0,1,5,4),(2,3,7,6),(1,2,6,5),(3,0,4,7)]:
            a,b,c,d = (p[i] for i in quad)
            fc = ((a[0]+b[0]+c[0]+d[0])/4,(a[1]+b[1]+c[1]+d[1])/4,(a[2]+b[2]+c[2]+d[2])/4)
            t1 = self._normal(a,b,c)
            if (t1[0]*(fc[0]-cx)+t1[1]*(fc[1]-cy)+t1[2]*(fc[2]-cz)) < 0:
                a,b,c,d = d,c,b,a
            self.add_quad(a,b,c,d)

    def _normal(self, a, b, c):
        ux,uy,uz = b[0]-a[0],b[1]-a[1],b[2]-a[2]
        vx,vy,vz = c[0]-a[0],c[1]-a[1],c[2]-a[2]
        nx,ny,nz = uy*vz-uz*vy, uz*vx-ux*vz, ux*vy-uy*vx
        ln = math.sqrt(nx*nx+ny*ny+nz*nz) or 1.0
        return (nx/ln,ny/ln,nz/ln)

    def add_cylinder(self, axis, r, length, center, seg=16, r2=None, caps=True):
        r2 = r if r2 is None else r2
        cx, cy, cz = center
        half = length/2.0
        rings = []
        for i in range(seg):
            a = 2*math.pi*i/seg
            ca, sa = math.cos(a), math.sin(a)
            if axis == 'x':
                rings.append(((cx-half, cy+r*ca, cz+r*sa),(cx+half, cy+r2*ca, cz+r2*sa)))
            elif axis == 'y':
                rings.append(((cx+r*ca, cy-half, cz+r*sa),(cx+r2*ca, cy+half, cz+r2*sa)))
            else:
                rings.append(((cx+r*ca, cy+r*sa, cz-half),(cx+r2*ca, cy+r2*sa, cz+half)))
        for i in range(seg):
            (a1, b1), (a2, b2) = rings[i], rings[(i+1) % seg]
            n = self._normal(a1, a2, b2)
            mid = ((a1[0]+b2[0])/2-cx,(a1[1]+b2[1])/2-cy,(a1[2]+b2[2])/2-cz)
            if n[0]*mid[0]+n[1]*mid[1]+n[2]*mid[2] < 0:
                a1, a2, b1, b2 = a2, a1, b2, b1
            self.add_quad(a1, a2, b2, b1)
            if caps:
                if axis == 'x':
                    ca, cb, cc = (cx-half, cy, cz), a1, a2
                elif axis == 'y':
                    ca, cb, cc = (cx, cy-half, cz), a1, a2
                else:
                    ca, cb, cc = (cx, cy, cz-half), a1, a2
                if self._normal(ca, cb, cc)[0 if axis=='x' else (1 if axis=='y' else 2)] > 0:
                    self.add_tri(ca, cb, cc)
                else:
                    self.add_tri(ca, cc, cb)
                if axis == 'x':
                    ca, cb, cc = (cx+half, cy, cz), b1, b2
                elif axis == 'y':
                    ca, cb, cc = (cx, cy+half, cz), b1, b2
                else:
                    ca, cb, cc = (cx, cy, cz+half), b1, b2
                if self._normal(ca, cb, cc)[0 if axis=='x' else (1 if axis=='y' else 2)] > 0:
                    self.add_tri(ca, cb, cc)
                else:
                    self.add_tri(ca, cc, cb)

    def add_lathe(self, axis, profile, center, seg=28):
        cx, cy, cz = center
        npts = len(profile)
        rings = []
        for i in range(seg):
            a = 2*math.pi*i/seg
            ca, sa = math.cos(a), math.sin(a)
            ring = []
            for (r, off) in profile:
                if axis == 'x':
                    ring.append((cx+off, cy+r*ca, cz+r*sa))
                elif axis == 'y':
                    ring.append((cx+r*ca, cy+off, cz+r*sa))
                else:
                    ring.append((cx+r*ca, cy+r*sa, cz+off))
            rings.append(ring)
        for i in range(seg):
            r1, r2 = rings[i], rings[(i+1) % seg]
            for j in range(npts):
                j2 = (j+1) % npts
                a, b, c, d = r1[j], r1[j2], r2[j2], r2[j]
                fc = ((a[0]+c[0])/2-cx,(a[1]+c[1])/2-cy,(a[2]+c[2])/2-cz)
                n = self._normal(a, b, c)
                if n[0]*fc[0]+n[1]*fc[1]+n[2]*fc[2] < 0:
                    a, b, c, d = d, c, b, a
                self.add_quad(a, b, c, d)

    def add_torus(self, center, R, r, seg=24, tseg=10, rot_x_deg=0, rot_z_deg=0):
        cx, cy, cz = center
        rx = math.radians(rot_x_deg)
        rz = math.radians(rot_z_deg)
        def xf(p):
            x, y, z = p
            y, z = y*math.cos(rx)-z*math.sin(rx), y*math.sin(rx)+z*math.cos(rx)
            x, y = x*math.cos(rz)-y*math.sin(rz), x*math.sin(rz)+y*math.cos(rz)
            return (cx+x, cy+y, cz+z)
        rings = []
        for i in range(seg):
            a = 2*math.pi*i/seg
            for j in range(tseg):
                b = 2*math.pi*j/tseg
                x = (R+r*math.cos(b))*math.cos(a)
                y = (R+r*math.cos(b))*math.sin(a)
                z = r*math.sin(b)
                rings.append(xf((x, y, z)))
        def idx(i, j):
            return (i % seg)*tseg + (j % tseg)
        for i in range(seg):
            for j in range(tseg):
                a, b, c, d = idx(i,j), idx(i+1,j), idx(i+1,j+1), idx(i,j+1)
                self.add_quad(rings[a], rings[b], rings[c], rings[d])

MATS_BODY = ["k701_red","k701_black","k701_darkgrey","k701_grey","k701_chrome",
             "k701_glass","k701_rubber","k701_rim","k701_seat","k701_headlight"]

def write_dae(path, meshes):
    geoms, nodes = [], []
    for m in meshes:
        pos, nrm, idxs = [], [], []
        for (a, b, c, n) in m.tris:
            for v in (a, b, c):
                pos.append("%.4f %.4f %.4f" % v)
            nrm.append("%.3f %.3f %.3f" % n)
        vc = len(m.tris)*3
        pos_s = " ".join(pos)
        nrm_s = " ".join(nrm)
        idx_s = " ".join("%d %d" % (i, i) for i in range(vc))
        geoms.append(
            '<geometry id="%s" name="%s"><mesh>'
            '<source id="%s-pos"><float_array id="%s-pos-array" count="%d">%s</float_array>'
            '<technique_common><accessor source="#%s-pos-array" count="%d" stride="3">'
            '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
            '</accessor></technique_common></source>'
            '<source id="%s-norm"><float_array id="%s-norm-array" count="%d">%s</float_array>'
            '<technique_common><accessor source="#%s-norm-array" count="%d" stride="3">'
            '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
            '</accessor></technique_common></source>'
            '<vertices id="%s-vtx"><input semantic="POSITION" source="#%s-pos"/></vertices>'
            '<triangles material="%s" count="%d">'
            '<input semantic="VERTEX" source="#%s-vtx" offset="0"/>'
            '<input semantic="NORMAL" source="#%s-norm" offset="1"/>'
            '<p>%s</p></triangles></mesh></geometry>' % (
                m.name, m.name, m.name, m.name, vc, pos_s, m.name, vc,
                m.name, m.name, vc, nrm_s, m.name, vc, m.name, m.name,
                m.material, len(m.tris), m.name, m.name, idx_s))
        nodes.append('<node id="%s" name="%s" type="NODE">'
                     '<instance_geometry url="#%s"><bind_material><technique_common>'
                     '<instance_material symbol="%s" target="#%s"/>'
                     '</technique_common></bind_material></instance_geometry></node>' % (
                         m.name, m.name, m.name, m.material, m.material))
    effects, materials = [], []
    for mat in MATS_BODY:
        effects.append('<effect id="%s-fx"><profile_COMMON><technique sid="common">'
                       '<lambert><diffuse><color sid="diffuse">0.7 0.7 0.7 1</color></diffuse>'
                       '</lambert></technique></profile_COMMON></effect>' % mat)
        materials.append('<material id="%s" name="%s"><instance_effect url="#%s-fx"/></material>' % (mat, mat, mat))
    xml = ('<?xml version="1.0" encoding="utf-8"?>'
           '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
           '<asset><contributor><authoring_tool>k701gen</authoring_tool></contributor>'
           '<created>2026-01-01T00:00:00</created><modified>2026-01-01T00:00:00</modified>'
           '<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
           '<library_effects>%s</library_effects><library_materials>%s</library_materials>'
           '<library_geometries>%s</library_geometries>'
           '<library_visual_scenes><visual_scene id="Scene" name="Scene">%s</visual_scene></library_visual_scenes>'
           '<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>') % (
               "".join(effects), "".join(materials), "".join(geoms), "".join(nodes))
    with open(path, "w", encoding="utf-8") as f:
        f.write(xml)
