import json, re

class JbeamPart:
    def __init__(self, name):
        self.name = name
        self.sections = {}

    def add(self, key, value):
        self.sections[key] = value

    def render(self, indent=1):
        pad = "    " * indent
        lines = ['"%s": {' % self.name]
        for k, v in self.sections.items():
            body = render_value(v, indent + 1)
            lines.append('%s"%s": %s,' % (pad, k, body.strip()))
        lines[-1] = lines[-1][:-1]
        lines.append("}")
        return "\n".join(lines)


def render_value(v, indent):
    pad = "    " * indent
    if isinstance(v, dict):
        lines = ["{"]
        for k, val in v.items():
            lines.append('%s"%s": %s,' % (pad, k, render_value(val, indent + 1).strip()))
        if lines[-1].endswith(","):
            lines[-1] = lines[-1][:-1]
        lines.append(pad[:-4] + "}")
        return "\n".join(lines)
    if isinstance(v, list):
        if v and all(isinstance(x, list) for x in v) and v and isinstance(v[0][0], str) and v[0][0].endswith(":"):
            lines = ["["]
            for row in v:
                lines.append("%s%s," % (pad, render_value(row, indent + 1).strip()))
            lines[-1] = lines[-1][:-1]
            lines.append(pad[:-4] + "]")
            return "\n".join(lines)
        if v and all(isinstance(x, list) for x in v):
            lines = ["["]
            for row in v:
                lines.append("%s%s," % (pad, render_value(row, indent + 1).strip()))
            lines[-1] = lines[-1][:-1]
            lines.append(pad[:-4] + "]")
            return "\n".join(lines)
        items = ", ".join(render_value(x, indent).strip() for x in v)
        return "[%s]" % items
    if isinstance(v, str):
        return '"%s"' % v
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return ("%.6g" % v)
    return str(v)


def fmt_num(x):
    if isinstance(x, float) and x == int(x) and abs(x) < 1e15:
        return "%.4g" % x
    return repr(x) if not isinstance(x, float) else "%.6g" % x


class Struct:
    def __init__(self):
        self.nodes = {}
        self.node_rows = []
        self.beams = []
        self.tris = []

    def add_node(self, name, x, y, z, weight, group, material="METAL", extra=None):
        if name in self.nodes:
            raise ValueError("dup node " + name)
        self.nodes[name] = (x, y, z)
        row = [name, round(x, 4), round(y, 4), round(z, 4), {"nodeWeight": round(weight, 2)}]
        self.node_rows.append((group, material, row, extra or {}))

    def add_beam(self, a, b, params, group):
        self.beams.append((a, b, params, group))

    def add_tri(self, a, b, c, group, material="METAL"):
        self.tris.append((a, b, c, group, material))

    def lattice(self, names, params, group):
        pts = {n: self.nodes[n] for n in names}
        keys = list(names)
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = keys[i], keys[j]
                pa, pb = pts[a], pts[b]
                if all(abs(pa[k] - pb[k]) < 1e-9 or True for k in range(3)):
                    d = [abs(pa[k] - pb[k]) for k in range(3)]
                    if max(d) <= 1e-9:
                        continue
                    if all(dd <= 1e-9 or dd <= max(d) + 1e-9 for dd in d):
                        span = [abs(pa[k] - pb[k]) for k in range(3)]
                        if all(s <= 1e-9 or s <= max(span) + 1e-9 for s in span) and max(span) < 1e9:
                            pass
                da = [abs(pa[k] - pb[k]) for k in range(3)]
                if max(da) < 1e-9:
                    continue
                if all(dd <= 1e-9 or dd <= max(da) + 1e-9 for dd in da):
                    self.add_beam(a, b, params, group)

    def connect_close(self, set_a, set_b, maxdist, k, params, group):
        pairs = []
        for a in set_a:
            cands = []
            for b in set_b:
                pa, pb = self.nodes[a], self.nodes[b]
                d = math_dist(pa, pb)
                if d <= maxdist:
                    cands.append((d, b))
            cands.sort()
            for d, b in cands[:k]:
                pairs.append((a, b))
        seen = set()
        for a, b in pairs:
            key = tuple(sorted((a, b)))
            if key in seen:
                continue
            seen.add(key)
            self.add_beam(a, b, params, group)


def math_dist(p, q):
    return ((p[0]-q[0])**2 + (p[1]-q[1])**2 + (p[2]-q[2])**2) ** 0.5


def emit_nodes(st):
    rows = [["id", "posX", "posY", "posZ"]]
    cur = None
    for group, material, row, extra in st.node_rows:
        if cur != (group, material, tuple(sorted(extra.items())) if extra else None):
            d = {"selfCollision": False, "collision": True, "nodeMaterial": material}
            if extra:
                d.update(extra)
            rows.append(d)
            cur = (group, material, tuple(sorted(extra.items())) if extra else None)
        rows.append(row)
    return rows


def emit_beams(st, default_params):
    rows = [["id1:", "id2:"]]
    cur = None
    for a, b, params, group in st.beams:
        key = tuple(sorted(params.items()))
        if cur != key:
            rows.append(dict(params))
            cur = key
        rows.append([a, b])
    return rows


def emit_tris(st):
    rows = [["id1:", "id2:", "id3:"]]
    cur = None
    for a, b, c, group, material in st.tris:
        key = (group, material)
        if cur != key:
            rows.append({"nodeMaterial": material, "groundTrack": "STATIC"})
            cur = key
        rows.append([a, b, c])
    return rows


def validate(st, wheel_names, device_names, dae_mesh_names, flexbody_names):
    errors = []
    refs = set()
    for a, b, _, _ in st.beams:
        refs.update((a, b))
    for a, b, c, _, _ in st.tris:
        refs.update((a, b, c))
    for n in refs:
        if n not in st.nodes:
            errors.append("beam/tri references unknown node: " + n)
    for w in wheel_names:
        pass
    unused = set(st.nodes) - refs
    if unused:
        errors.append("nodes with no beams: " + ", ".join(sorted(unused)[:10]))
    for fn in flexbody_names:
        if fn not in dae_mesh_names:
            errors.append("flexbody mesh missing in dae: " + fn)
    return errors


def check_jbeam_syntax(path):
    text = open(path, encoding="utf-8").read()
    text = re.sub(r'//[^\n]*', '', text)
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    text = re.sub(r',(\s*[}\]])', r'\1', text)
    try:
        json.loads("{" + text + "}")
        return []
    except Exception as e:
        return ["jbeam syntax: %s" % e]
