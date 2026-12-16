import zlib, struct, math
import xml.etree.ElementTree as ET

NS = "{http://www.collada.org/2005/11/COLLADASchema}"

def read_dae(path):
    t = ET.parse(path)
    tris = []
    for g in t.getroot().iter(NS + "geometry"):
        pos = None
        for s in g.iter(NS + "float_array"):
            if s.get("id", "").endswith("-pos-array"):
                pos = [float(x) for x in s.text.split()]
        for tri in g.iter(NS + "triangles"):
            p = [int(float(x)) for x in tri.find(NS + "p").text.split()]
            for i in range(0, len(p), 6):
                v = []
                for k in (0, 2, 4):
                    vi = p[i + k] * 3
                    v.append((pos[vi], pos[vi + 1], pos[vi + 2]))
                tris.append(v)
    return tris

def render(tris, w, h, yaw_deg, pitch_deg, path, tint=(150, 30, 20)):
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    viewed = []
    for t in tris:
        vt = []
        for (x, y, z) in t:
            X = x * cy - y * sy
            Y = x * sy + y * cy
            Y2 = z * cp - Y * sp
            Zd = z * sp + Y * cp
            vt.append((X, Y2, Zd))
        viewed.append(vt)
    allp = [p for t in viewed for p in t]
    minx = min(p[0] for p in allp); maxx = max(p[0] for p in allp)
    miny = min(p[1] for p in allp); maxy = max(p[1] for p in allp)
    scale = min(w / (maxx - minx + 0.1), h / (maxy - miny + 0.1)) * 0.9
    ox = (w - (maxx - minx) * scale) / 2 - minx * scale
    oy = (h - (maxy - miny) * scale) / 2 + maxy * scale
    def scr(p):
        return (p[0] * scale + ox, oy - p[1] * scale)
    order = sorted(range(len(viewed)), key=lambda i: -sum(p[2] for p in viewed[i]))
    zbuf = [[-1e18] * w for _ in range(h)]
    col = [[(255, 255, 255)] * w for _ in range(h)]
    for i in order:
        t3 = viewed[i]
        s = [scr(p) for p in t3]
        (ax, ay), (bx, by), (cx, cy2) = s
        d = (by - cy2) * (ax - cx) + (cx - bx) * (ay - cy2)
        if abs(d) < 1e-9:
            continue
        ux, uy, uz = t3[1][0]-t3[0][0], t3[1][1]-t3[0][1], t3[1][2]-t3[0][2]
        vx, vy, vz = t3[2][0]-t3[0][0], t3[2][1]-t3[0][1], t3[2][2]-t3[0][2]
        nz = ux * vy - uy * vx
        ln = math.sqrt(ux*ux+uy*uy+uz*uz) * math.sqrt(vx*vx+vy*vy+vz*vz) or 1
        shade = 0.3 + 0.7 * abs(nz) / ln
        base = tint
        c = tuple(min(255, int(v * shade)) for v in base)
        z0, z1, z2 = t3[0][2], t3[1][2], t3[2][2]
        x0i = max(0, int(min(s[0][0] for s in [s])) if False else max(0, int(min(ax, bx, cx)) - 1))
        x1i = min(w - 1, int(max(ax, bx, cx)) + 1)
        y0i = max(0, int(min(ay, by, cy2)) - 1)
        y1i = min(h - 1, int(max(ay, by, cy2)) + 1)
        for yy in range(y0i, y1i + 1):
            for xx in range(x0i, x1i + 1):
                w0 = ((by - cy2) * (xx - cx) + (cx - bx) * (yy - cy2)) / d
                w1 = ((cy2 - ay) * (xx - cx) + (ax - cx) * (yy - cy2)) / d
                w2 = 1 - w0 - w1
                if w0 >= -1e-3 and w1 >= -1e-3 and w2 >= -1e-3:
                    z = w0 * z0 + w1 * z1 + w2 * z2
                    if z > zbuf[yy][xx]:
                        zbuf[yy][xx] = z
                        col[yy][xx] = c
    img = bytearray()
    for y in range(h):
        img.append(0)
        for x in range(w):
            img.extend(col[y][x])
    def chunk(t, data):
        c = struct.pack(">I", len(data)) + t + data
        return c + struct.pack(">I", zlib.crc32(t + data) & 0xffffffff)
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(bytes(img), 6)) + chunk(b"IEND", b""))
    open(path, "wb").write(png)

tris = read_dae("mod/vehicles/kirovets_k701/k701_body.dae") + read_dae("mod/vehicles/kirovets_k701/k701_wheels.dae")
print("tris:", len(tris))
render(tris, 1100, 600, 115, 12, "preview_34.png")
render(tris, 1100, 520, 90, 4, "preview_side.png", tint=(120, 120, 130))
render(tris, 800, 600, 0, 60, "preview_top.png", tint=(120, 120, 130))
print("done")
