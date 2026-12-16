import math, os, json
from meshlib import Mesh, write_dae
import jbeam as jb

OUT = "/workspace/k701_build/mod/vehicles/kirovets_k701"
os.makedirs(OUT, exist_ok=True)

st = jb.Struct()

# ---------- beam parameter presets ----------
P_FRAME   = {"beamSpring": 25000000, "beamDamp": 250, "beamDeform": 900000, "beamStrength": 4000000}
P_ENGINE  = {"beamSpring": 60000000, "beamDamp": 500, "beamDeform": 2000000, "beamStrength": 8000000}
P_MOUNT   = {"beamSpring": 40000000, "beamDamp": 400, "beamDeform": 1200000, "beamStrength": 5000000}
P_HOOD    = {"beamSpring": 8000000,  "beamDamp": 120, "beamDeform": 300000,  "beamStrength": 1200000}
P_CAB     = {"beamSpring": 14000000, "beamDamp": 200, "beamDeform": 400000,  "beamStrength": 2000000}
P_AXLE    = {"beamSpring": 45000000, "beamDamp": 600, "beamDeform": 1500000, "beamStrength": 6000000}
P_JOINT   = {"beamSpring": 80000000, "beamDamp": 800, "beamDeform": "FLT_MAX", "beamStrength": 15000000}
P_AXLEINT = {"beamSpring": 60000000, "beamDamp": 700, "beamDeform": 2000000, "beamStrength": 9000000}

def grid(prefix, xs, ys, zs, weight, group, material="METAL"):
    names = []
    for k, z in enumerate(zs):
        for j, y in enumerate(ys):
            for i, x in enumerate(xs):
                nm = "%s_%d_%d_%d" % (prefix, i, j, k)
                st.add_node(nm, x, y, z, weight, group, material)
                names.append(nm)
    n = (len(xs), len(ys), len(zs))
    def idx(i, j, k):
        return (k * n[1] + j) * n[0] + i
    for k in range(n[2]):
        for j in range(n[1]):
            for i in range(n[0]):
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        for dk in (-1, 0, 1):
                            if di == dj == dk == 0:
                                continue
                            i2, j2, k2 = i + di, j + dj, k + dk
                            if 0 <= i2 < n[0] and 0 <= j2 < n[1] and 0 <= k2 < n[2]:
                                if (i2, j2, k2) > (i, j, k):
                                    st.add_beam(names[idx(i, j, k)], names[idx(i2, j2, k2)], P_FRAME, group)
    return names

def node_set(prefix_i, prefix_j=None):
    return [n for n in st.nodes if n.startswith(prefix_i)]

# ================= FRONT HALF =================
YS_F = [-4.35, -3.6, -2.85, -2.1, -1.35, -0.6, -0.05]
rail_f = grid("rf", [-0.45, 0.45], YS_F, [0.72, 1.12], 100.0, "frame_front")
engine = grid("eng", [-0.35, 0, 0.35], [-3.5, -2.9, -2.3, -1.7], [0.85, 1.5], 85.0, "engine")
hood = grid("hd", [-0.8, 0, 0.8], [-4.3, -3.3, -2.3, -1.4], [1.55, 2.3], 16.0, "hood")
nose = grid("no", [-0.8, 0, 0.8], [-4.5], [1.05, 1.6, 2.1], 18.0, "nose")

knuckle_f = {}
for nm, (x, y, z) in {"kf_l1": (-0.28, -0.28, 0.90), "kf_r1": (0.28, -0.28, 0.90),
                      "kf_l2": (-0.28, -0.28, 1.00), "kf_r2": (0.28, -0.28, 1.00),
                      "kf_c1": (0, -0.28, 0.90), "kf_c2": (0, -0.28, 1.00)}.items():
    st.add_node(nm, x, y, z, 55.0, "knuckle_front")
    knuckle_f[nm] = (x, y, z)

st.add_node("fa_c", 0, -3.15, 1.05, 240.0, "axle_front")
st.add_node("fl_ax1", -0.05, -3.15, 0.89, 110.0, "axle_front")
st.add_node("fl_ax2", 1.51, -3.15, 0.89, 110.0, "axle_front")
st.add_node("fr_ax1", -1.51, -3.15, 0.89, 110.0, "axle_front")
st.add_node("fr_ax2", 0.05, -3.15, 0.89, 110.0, "axle_front")
axle_f = ["fa_c", "fl_ax1", "fl_ax2", "fr_ax1", "fr_ax2"]
for i in range(len(axle_f)):
    for j in range(i + 1, len(axle_f)):
        st.add_beam(axle_f[i], axle_f[j], P_AXLEINT, "axle_front")

st.add_node("cw_l", -0.55, -4.6, 0.75, 250.0, "weight")
st.add_node("cw_r", 0.55, -4.6, 0.75, 250.0, "weight")
st.add_node("hf_l", 1.15, -1.0, 1.10, 40.0, "frame_front")
st.add_node("hf_r", -1.15, -1.0, 1.10, 40.0, "frame_front")
st.add_node("limf_l", -0.6, -0.5, 1.1, 12.0, "knuckle_front")
st.add_node("limf_r", 0.6, -0.5, 1.1, 12.0, "knuckle_front")
st.add_node("dsf1", 0, -0.6, 0.8, 12.0, "frame_front")
st.add_node("dsf2", 0, -2.3, 0.8, 12.0, "frame_front")
st.add_node("gb_node", 0, -2.0, 1.15, 150.0, "engine")
st.add_node("hl_l", 0.62, -4.52, 1.78, 8.0, "nose")
st.add_node("hl_r", -0.62, -4.52, 1.78, 8.0, "nose")

st.connect_close(["fa_c"], rail_f, 0.85, 4, P_AXLE, "axle_front")
st.add_beam("fl_ax2", "rf_1_1_0", P_AXLE, "axle_front")
st.add_beam("fr_ax1", "rf_0_1_0", P_AXLE, "axle_front")
st.add_beam("fa_c", "rf_0_2_1", P_AXLE, "axle_front")
st.add_beam("fa_c", "rf_1_2_1", P_AXLE, "axle_front")
st.connect_close(engine, rail_f, 0.80, 3, P_MOUNT, "engine")
st.connect_close(hood, rail_f, 1.05, 2, P_HOOD, "hood")
st.connect_close(hood, engine, 0.95, 2, P_HOOD, "hood")
st.connect_close(nose, rail_f, 0.75, 3, P_HOOD, "nose")
st.connect_close(nose, [h for h in hood], 0.85, 2, P_HOOD, "nose")
st.connect_close(list(knuckle_f.keys()), [r for r in rail_f if st.nodes[r][1] >= -0.75], 1.25, 4, P_JOINT, "knuckle_front")
st.connect_close(["cw_l", "cw_r"], [r for r in rail_f if st.nodes[r][1] < -4.0], 1.0, 3, P_MOUNT, "weight")
st.connect_close(["hf_l", "hf_r"], [r for r in rail_f if -1.6 < st.nodes[r][1] < -0.4], 1.0, 3, P_MOUNT, "frame_front")
st.connect_close(["limf_l", "limf_r"], list(knuckle_f.keys()), 0.9, 3, P_JOINT, "knuckle_front")
st.connect_close(["dsf1", "dsf2"], rail_f, 0.8, 2, P_MOUNT, "frame_front")
st.connect_close(["gb_node"], engine, 0.65, 4, P_ENGINE, "engine")
st.add_beam("ex1", "ex2", P_HOOD, "exhaust")
st.add_beam("ex1", "fd_r0", P_HOOD, "exhaust")
st.add_beam("ex2", "fd_r0", P_HOOD, "exhaust")
st.add_beam("ex1", "fd_r1", P_HOOD, "exhaust")
st.add_beam("ex2", "fd_r1", P_HOOD, "exhaust")
st.connect_close(["hl_l", "hl_r"], nose, 0.7, 3, P_HOOD, "nose")

# ================= REAR HALF =================
YS_R = [0.05, 0.75, 1.45, 2.15, 2.85, 3.55, 4.25]
rail_r = grid("rr", [-0.45, 0.45], YS_R, [0.72, 1.12], 60.0, "frame_rear")

knuckle_r = {}
for nm, (x, y, z) in {"kr_l1": (-0.28, 0.28, 0.90), "kr_r1": (0.28, 0.28, 0.90),
                      "kr_l2": (-0.28, 0.28, 1.00), "kr_r2": (0.28, 0.28, 1.00),
                      "kr_c1": (0, 0.28, 0.90), "kr_c2": (0, 0.28, 1.00)}.items():
    st.add_node(nm, x, y, z, 55.0, "knuckle_rear")
    knuckle_r[nm] = (x, y, z)
st.add_node("kc", 0, 0, 0.95, 200.0, "knuckle_rear")

floor = grid("cbf", [-0.95, 0, 0.95], [0.45, 1.5, 2.55], [1.5], 35.0, "cab")
roof = grid("cbr", [-0.95, 0, 0.95], [0.55, 1.5, 2.45], [3.25], 18.0, "cab")
for nm, (x, y, z) in {"cbp_fl": (-0.95, 0.5, 2.4), "cbp_fr": (0.95, 0.5, 2.4),
                      "cbp_rl": (-0.95, 2.5, 2.4), "cbp_rr": (0.95, 2.5, 2.4)}.items():
    st.add_node(nm, x, y, z, 25.0, "cab")

fend = {}
for side, sx in (("l", 1.45), ("r", -1.45)):
    for j, y in enumerate((2.2, 3.2, 4.1)):
        nm = "fd_%s%d" % (side, j)
        st.add_node(nm, sx, y, 2.0, 30.0, "fenders")
        fend[nm] = (sx, y, 2.0)

st.add_node("ht1", 0, 4.6, 0.55, 180.0, "hitch", extra={"couplerTag": "k701_drawbar", "couplerRadius": 0.12, "couplerStrength": 60000})
st.add_node("ht2", -0.3, 4.5, 0.6, 50.0, "hitch")
st.add_node("ht3", 0.3, 4.5, 0.6, 50.0, "hitch")
st.add_node("tk_l1", 0.95, 3.0, 1.35, 130.0, "tank")
st.add_node("tk_l2", 0.95, 3.8, 1.35, 130.0, "tank")
st.add_node("tk_r1", -0.95, 3.0, 1.35, 130.0, "tank")
st.add_node("tk_r2", -0.95, 3.8, 1.35, 130.0, "tank")
st.add_node("ex1", -1.25, 0.4, 2.2, 6.0, "exhaust")
st.add_node("ex2", -1.25, 0.4, 2.95, 6.0, "exhaust")
st.add_node("dsr1", 0, 0.6, 0.8, 12.0, "frame_rear")
st.add_node("dsr2", 0, 2.3, 0.8, 12.0, "frame_rear")
st.add_node("hr_l", 1.15, 1.0, 1.10, 40.0, "frame_rear")
st.add_node("hr_r", -1.15, 1.0, 1.10, 40.0, "frame_rear")
st.add_node("limr_l", -0.6, 0.5, 1.1, 12.0, "knuckle_rear")
st.add_node("limr_r", 0.6, 0.5, 1.1, 12.0, "knuckle_rear")

st.add_node("ra_c", 0, 3.15, 1.05, 240.0, "axle_rear")
st.add_node("rl_ax1", -0.05, 3.15, 0.89, 110.0, "axle_rear")
st.add_node("rl_ax2", 1.51, 3.15, 0.89, 110.0, "axle_rear")
st.add_node("rr_ax1", -1.51, 3.15, 0.89, 110.0, "axle_rear")
st.add_node("rr_ax2", 0.05, 3.15, 0.89, 110.0, "axle_rear")
axle_r = ["ra_c", "rl_ax1", "rl_ax2", "rr_ax1", "rr_ax2"]
for i in range(len(axle_r)):
    for j in range(i + 1, len(axle_r)):
        st.add_beam(axle_r[i], axle_r[j], P_AXLEINT, "axle_rear")

st.connect_close(["ra_c"], rail_r, 0.85, 4, P_AXLE, "axle_rear")
st.add_beam("rl_ax2", "rr_1_5_0", P_AXLE, "axle_rear")
st.add_beam("rr_ax1", "rr_0_5_0", P_AXLE, "axle_rear")
st.add_beam("ra_c", "rr_0_4_1", P_AXLE, "axle_rear")
st.add_beam("ra_c", "rr_1_4_1", P_AXLE, "axle_rear")
st.connect_close(list(knuckle_r.keys()) + ["kc"], [r for r in rail_r if st.nodes[r][1] <= 0.8], 1.25, 4, P_JOINT, "knuckle_rear")
st.connect_close(floor, rail_r, 0.85, 3, P_CAB, "cab")
st.connect_close(["cbp_fl", "cbp_fr", "cbp_rl", "cbp_rr"], floor + roof, 1.35, 3, P_CAB, "cab")
st.add_beam("cbp_fl", "cbr_0_1_0", P_CAB, "cab")
st.add_beam("cbp_fr", "cbr_2_1_0", P_CAB, "cab")
st.add_beam("cbp_rl", "cbr_0_1_0", P_CAB, "cab")
st.add_beam("cbp_rr", "cbr_2_1_0", P_CAB, "cab")
st.connect_close(list(fend.keys()), rail_r, 1.7, 2, P_FRAME, "fenders")
st.connect_close(["ht1", "ht2", "ht3"], [r for r in rail_r if st.nodes[r][1] > 3.9], 1.1, 3, P_MOUNT, "hitch")
st.connect_close(["tk_l1", "tk_l2", "tk_r1", "tk_r2"], rail_r, 1.0, 2, P_MOUNT, "tank")
st.connect_close(["ex1", "ex2"], ["fd_r0", "fd_r1"] + rail_r, 1.6, 3, P_HOOD, "exhaust")
st.connect_close(["dsr1", "dsr2"], rail_r, 0.8, 2, P_MOUNT, "frame_rear")
st.connect_close(["hr_l", "hr_r"], [r for r in rail_r if 0.3 < st.nodes[r][1] < 1.8], 1.0, 3, P_MOUNT, "frame_rear")
st.connect_close(["limr_l", "limr_r"], list(knuckle_r.keys()) + ["kc"], 0.9, 3, P_JOINT, "knuckle_rear")

# ================= ARTICULATION JOINT =================
joint_params = dict(P_JOINT)
cross_pairs = [("kf_l1", "kr_r1"), ("kf_r1", "kr_l1"), ("kf_l2", "kr_r2"),
               ("kf_r2", "kr_l2"), ("kf_c1", "kr_c2"), ("kf_c2", "kr_c1")]
for a, b in cross_pairs:
    st.add_beam(a, b, joint_params, "knuckle_front")
for a in list(knuckle_f.keys()):
    st.add_beam(a, "kc", joint_params, "knuckle_front")
for a in list(knuckle_r.keys()):
    st.add_beam(a, "kc", joint_params, "knuckle_rear")

def rot2(p, deg):
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return (p[0] * c - p[1] * s, p[0] * s + p[1] * c)

def chord_bounds(front, rear, max_deg=35.0):
    d0 = math.hypot(front[0] - rear[0], front[1] - rear[1])
    ds = []
    for sgn in (1, -1):
        fp = rot2(front, sgn * max_deg)
        ds.append(math.hypot(fp[0] - rear[0], fp[1] - rear[1]))
    return min(ds) / d0, max(ds) / d0

sb, lb = chord_bounds((-0.6, -0.5), (-0.6, 0.5))
P_LIMIT = {"beamSpring": 25000000, "beamDamp": 300, "beamDeform": "FLT_MAX",
           "beamStrength": 20000000, "beamPrecompression": 1.0,
           "beamShortBound": round(sb, 4), "beamLongBound": round(lb, 4)}
st.add_beam("limf_l", "limr_l", P_LIMIT, "knuckle_front")
st.add_beam("limf_r", "limr_r", P_LIMIT, "knuckle_front")

dA = [math.hypot(*(lambda p: (p[0] - 1.15, p[1] - 1.0))(rot2((1.15, -1.0), s * 35.0))) for s in (1, -1)]
hydroA = {"inputSource": "steering", "inLimit": round((2.0 - min(dA)) / 2.0, 4),
          "outLimit": round((max(dA) - 2.0) / 2.0, 4), "inputFactor": -1,
          "inRate": 1.3, "outRate": 1.3, "steeringWheelLock": 900,
          "beamSpring": 15000000, "beamDamp": 400, "beamDeform": "FLT_MAX", "beamStrength": 30000000}
hydroB = dict(hydroA)
hydroB["inputFactor"] = 1
hydros = [["id1:", "id2:"], hydroA, ["hf_l", "hr_l"], hydroB, ["hf_r", "hr_r"]]

# ================= SCALE BODY MASS =================
BODY_TARGET = 8100.0
wheel_mass = 4 * (28 * 30.0 + 260.0)
total_now = sum(w[2][4]["nodeWeight"] for w in st.node_rows) + wheel_mass
scale = BODY_TARGET / (total_now - wheel_mass)
for row in st.node_rows:
    row[2][4]["nodeWeight"] = round(row[2][4]["nodeWeight"] * scale, 3)
total = sum(w[2][4]["nodeWeight"] for w in st.node_rows) + wheel_mass
print("body nodes: %d, beams: %d, total mass: %.0f kg" % (len(st.nodes), len(st.beams), total))

# ================= TRIANGLES =================
def quad_tris(a, b, c, d):
    st.add_tri(a, b, c, "body_tris")
    st.add_tri(a, c, d, "body_tris")
for k in (1,):
    for j in range(3):
        for i in range(2):
            quad_tris("hd_%d_%d_%d" % (i, j, k), "hd_%d_%d_%d" % (i + 1, j, k),
                      "hd_%d_%d_%d" % (i + 1, j + 1, k), "hd_%d_%d_%d" % (i, j + 1, k))
for i in (0, 2):
    for j in range(3):
        for k in range(1):
            quad_tris("hd_%d_%d_%d" % (i, j, k), "hd_%d_%d_%d" % (i, j + 1, k),
                      "hd_%d_%d_%d" % (i, j + 1, k + 1), "hd_%d_%d_%d" % (i, j, k + 1))
for j in range(2):
    for i in range(2):
        quad_tris("cbr_%d_%d_0" % (i, j), "cbr_%d_%d_0" % (i + 1, j),
                  "cbr_%d_%d_0" % (i + 1, j + 1), "cbr_%d_%d_0" % (i, j + 1))
for side, i in (("l", 2), ("r", 0)):
    for j in range(2):
        quad_tris("cbf_%d_%d_0" % (i, j), "cbf_%d_%d_0" % (i, j + 1),
                  "cbr_%d_%d_0" % (i, j + 1), "cbr_%d_%d_0" % (i, j))
for rails, tag in ((rail_f, "rf"), (rail_r, "rr")):
    for i in (0, 1):
        for j in range(6):
            for k in range(1):
                quad_tris("%s_%d_%d_%d" % (tag, i, j, k), "%s_%d_%d_%d" % (tag, i, j + 1, k),
                          "%s_%d_%d_%d" % (tag, i, j + 1, k + 1), "%s_%d_%d_%d" % (tag, i, j, k + 1))

# ================= POWERTRAIN =================
main_gear = [14.8, 11.0, 8.2, 6.1, 4.5, 3.35, 2.5, 1.85]
rev_gear = [-13.5, -10.0, -7.4, -5.5]
FINAL = 12.2
ratios = [[round(r * FINAL, 2), "R%d" % (i + 1)] for i, r in enumerate(rev_gear)]
ratios += [[round(r * FINAL, 2), str(i + 1)] for i, r in enumerate(main_gear)]

powertrain = [
    ["type", "name", "category"],
    ["mainEngine", "mainEngine", "Engine", {
        "torque": [["rpm", "torque"], [600, 900], [800, 1150], [1100, 1270], [1400, 1300],
                   [1600, 1290], [1800, 1220], [2000, 1120], [2100, 1060], [2200, 950],
                   [2300, 780], [2400, 300]],
        "idleRPM": 650, "maxRPM": 2300, "revLimiterRPM": 2260,
        "inertia": 0.6, "friction": [40, 0.05, 0.001],
        "gearboxNode": "gb_node", "inverseGearRatio": 0.09,
        "energyStorage": "mainTank"}],
    ["clutch", "clutch", "Transmission", {
        "engineId": "mainEngine", "gearboxId": "gearbox", "clutchType": "manual",
        "clutchRatio": 0.75, "torqueLimit": 3000, "inertia": 0.2}],
    ["gearbox", "gearbox", "Gearbox", {
        "inputName": "clutch", "gearboxNode": "gb_node", "gearRatios": ratios,
        "clutchType": "manual", "inertia": 0.4, "friction": 2.0}],
    ["transfercase", "transfercase", "Gearbox", {
        "inputName": "gearbox", "outputName1": "ds_front", "outputName2": "ds_rear",
        "gearboxNode": "gb_node"}],
    ["shaft", "ds_front", "Drive shaft", {
        "inputName": "transfercase", "outputName": "diff_front",
        "node1": "dsf1", "node2": "dsf2", "mass": 20, "inertia": 0.15}],
    ["shaft", "ds_rear", "Drive shaft", {
        "inputName": "transfercase", "outputName": "diff_rear",
        "node1": "dsr1", "node2": "dsr2", "mass": 20, "inertia": 0.15}],
    ["differential", "diff_front", "Differential", {
        "inputName": "ds_front", "outputName1": "FL", "outputName2": "FR",
        "diffType": "lockable", "closedTorque": 8000, "friction": 4}],
    ["differential", "diff_rear", "Differential", {
        "inputName": "ds_rear", "outputName1": "RL", "outputName2": "RR",
        "diffType": "lockable", "closedTorque": 8000, "friction": 4}],
]

wheel_common = {
    "selfCollision": False, "collision": True, "wheelDir": 1,
    "radius": 0.89, "hubRadius": 0.44, "tireWidth": 1.52, "hubWidth": 1.56,
    "numRays": 14, "enableTireLbeams": True, "enableTireSupportBeams": True,
    "enableTreadReinfBeams": True, "pressurePSI": 22, "maxPressurePSI": 40,
    "frictionCoef": 0.85, "slidingFrictionCoef": 0.6, "treadCoef": 0.85,
    "softnessCoef": 0.7, "noLoadCoef": 1.05, "fullLoadCoef": 0.93,
    "nodeMaterial": "RUBBER", "hubNodeMaterial": "METAL", "hubFrictionCoef": 0.4,
    "dragCoef": 12, "brakeTorque": 45000, "parkingTorque": 20000,
    "brakeSpring": 60000, "enableBrakeThermals": False,
}
wheels = [
    ["name", "hubGroup", "group", "node1:", "node2:", "nodeS:", "nodeArm:", "wheelDir"],
    wheel_common,
    ["FL", "hub_FL", "tire_FL", "fl_ax1", "fl_ax2", 9999, "fa_c", 1,
     {"torqueCoupling": "fa_c", "torqueArm": "rf_1_1_0", "torqueArm2": "rf_0_2_0"}],
    ["FR", "hub_FR", "tire_FR", "fr_ax1", "fr_ax2", 9999, "fa_c", 1,
     {"torqueCoupling": "fa_c", "torqueArm": "rf_0_1_0", "torqueArm2": "rf_1_2_0"}],
    ["RL", "hub_RL", "tire_RL", "rl_ax1", "rl_ax2", 9999, "ra_c", 1,
     {"torqueCoupling": "ra_c", "torqueArm": "rr_1_5_0", "torqueArm2": "rr_0_4_0"}],
    ["RR", "hub_RR", "tire_RR", "rr_ax1", "rr_ax2", 9999, "ra_c", 1,
     {"torqueCoupling": "ra_c", "torqueArm": "rr_0_5_0", "torqueArm2": "rr_1_4_0"}],
]

# ================= MESHES =================
M = []
def mesh(name, mat):
    m = Mesh(name, mat)
    M.append(m)
    return m

def extrude(m, profile, x0, x1, axis="x", origin=(0, 0, 0)):
    ox, oy, oz = origin
    n = len(profile)
    rings = []
    for c in (x0, x1):
        ring = []
        for (a, b) in profile:
            if axis == "x":
                ring.append((c, oy + a, oz + b))
            elif axis == "y":
                ring.append((ox + a, c, oz + b))
            else:
                ring.append((ox + a, oy + b, c))
        rings.append(ring)
    for j in range(n):
        j2 = (j + 1) % n
        m.add_quad(rings[0][j], rings[0][j2], rings[1][j2], rings[1][j])
    for ring in rings:
        cx = sum(p[0] for p in ring) / n
        cy = sum(p[1] for p in ring) / n
        cz = sum(p[2] for p in ring) / n
        for j in range(1, n - 1):
            fc = [(ring[0][q] + ring[j][q] + ring[j + 1][q]) / 3 - (cx, cy, cz)[q] for q in range(3)]
            nv = m._normal(ring[0], ring[j], ring[j + 1])
            if nv[0] * fc[0] + nv[1] * fc[1] + nv[2] * fc[2] > 0:
                m.add_tri(ring[0], ring[j], ring[j + 1])
            else:
                m.add_tri(ring[0], ring[j + 1], ring[j])

def polar_lug(m, cx_off, ang, half_w, r0, r1, half_a):
    ca, sa = math.cos(ang), math.sin(ang)
    ca2, sa2 = math.cos(ang - half_a), math.sin(ang - half_a)
    ca3, sa3 = math.cos(ang + half_a), math.sin(ang + half_a)
    p = {}
    for x in (cx_off - half_w, cx_off + half_w):
        for r in (r0, r1):
            p[(round(x, 3), r)] = [(x, r * ca2, r * sa2), (x, r * ca3, r * sa3)]
    in1, in2 = p[(cx_off - half_w, r0)], p[(cx_off - half_w, r1)]
    out1, out2 = p[(cx_off + half_w, r0)], p[(cx_off + half_w, r1)]
    m.add_quad(in1[0], in2[0], in2[1], in1[1])
    m.add_quad(out1[1], out2[1], out2[0], out1[0])
    m.add_quad(in1[0], in1[1], out1[1], out1[0])
    m.add_quad(in2[1], in2[0], out2[0], out2[1])

# --- hood (extruded side profile along X) ---
hood_profile = [(-4.5, 1.15), (-4.5, 1.72), (-4.2, 2.08), (-3.75, 2.3), (-1.45, 2.32), (-1.45, 1.15)]
extrude(mesh("k701_hood", "k701_red"), hood_profile, -0.95, 0.95, axis="x", origin=(0, 0, 0))
mesh("k701_grille", "k701_black").add_box(-0.92, 0.92, -4.62, -4.53, 0.95, 2.12)
for sx, sgn in (("l", 1), ("r", -1)):
    mesh("k701_light_" + sx, "k701_headlight").add_cylinder("y", 0.185, 0.08, (sgn * 0.62, -4.58, 1.78), seg=16)
    mring = mesh("k701_lightring_" + sx, "k701_chrome")
    mring.add_torus((sgn * 0.62, -4.57, 1.78), 0.20, 0.022, seg=20, tseg=6, rot_x_deg=90)
mesh("k701_weight", "k701_darkgrey").add_box(-0.8, 0.8, -4.98, -4.55, 0.45, 1.15)
mesh("k701_engine", "k701_darkgrey").add_box(-0.5, 0.5, -3.6, -1.6, 0.95, 1.6)
mesh("k701_jointcover_f", "k701_darkgrey").add_box(-0.5, 0.5, -0.55, 0.05, 0.55, 1.25)
mesh("k701_jointcover_r", "k701_darkgrey").add_box(-0.5, 0.5, -0.05, 0.55, 0.55, 1.25)

cf = mesh("k701_chassis_f", "k701_darkgrey")
cf.add_box(-0.52, -0.38, -4.4, -0.1, 0.64, 1.2)
cf.add_box(0.38, 0.52, -4.4, -0.1, 0.64, 1.2)
for y in (-4.3, -3.4, -2.5, -1.6, -0.6):
    cf.add_box(-0.45, 0.45, y - 0.04, y + 0.04, 0.66, 1.18)
cf.add_cylinder("x", 0.09, 3.0, (0, -3.15, 0.89), seg=12)
cf.add_cylinder("x", 0.2, 0.5, (0, -3.15, 0.89), seg=12)
cf.add_cylinder("y", 0.05, 2.3, (0, -1.2, 0.8), seg=8)

cr = mesh("k701_chassis_r", "k701_darkgrey")
cr.add_box(-0.52, -0.38, 0.1, 4.35, 0.64, 1.2)
cr.add_box(0.38, 0.52, 0.1, 4.35, 0.64, 1.2)
for y in (0.6, 1.5, 2.4, 3.3, 4.2):
    cr.add_box(-0.45, 0.45, y - 0.04, y + 0.04, 0.66, 1.18)
cr.add_cylinder("x", 0.09, 3.0, (0, 3.15, 0.89), seg=12)
cr.add_cylinder("x", 0.28, 0.55, (0.73, 3.15, 0.89), seg=12)
cr.add_cylinder("x", 0.28, 0.55, (-0.73, 3.15, 0.89), seg=12)
cr.add_cylinder("x", 0.24, 0.5, (0, 3.15, 0.89), seg=12)
cr.add_cylinder("y", 0.05, 2.3, (0, 1.2, 0.8), seg=8)

for side, sgn in (("l", 1), ("r", -1)):
    fprof = [(sgn * 0.32, 1.30), (sgn * 0.32, 1.85), (sgn * 0.52, 2.12), (sgn * 1.0, 2.2),
             (sgn * 1.4, 2.02), (sgn * 1.56, 1.7), (sgn * 1.58, 1.30)]
    extrude(mesh("k701_fender_" + side, "k701_red"), fprof, 1.95, 4.3, axis="y", origin=(0, 0, 0))
    mesh("k701_tank_" + side, "k701_red").add_box(sgn * 0.62, sgn * 1.18, 2.8, 3.95, 1.05, 1.7)
    mesh("k701_step_" + side, "k701_black").add_box(sgn * 0.95, sgn * 1.3, 0.4, 1.0, 0.6, 0.72)

m = mesh("k701_exhaust", "k701_grey")
m.add_cylinder("z", 0.075, 1.75, (-1.25, 0.4, 2.2), seg=12)
m.add_cylinder("z", 0.095, 0.06, (-1.25, 0.4, 3.08), seg=12)
m.add_box(-1.34, -1.16, 0.36, 0.44, 2.98, 3.02)

mesh("k701_hitch", "k701_black").add_box(-0.12, 0.12, 4.3, 4.78, 0.42, 0.58)
m = Mesh("k701_hitchring", "k701_black")
m.add_torus((0, 4.78, 0.5), 0.09, 0.028, seg=16, tseg=6, rot_x_deg=90)
M.append(m)

# --- cab ---
mesh("k701_cab_rearwall", "k701_red").add_box(-1.05, 1.05, 2.55, 2.65, 1.5, 3.3)
mesh("k701_cab_roof", "k701_red").add_box(-1.08, 1.08, 0.32, 2.68, 3.3, 3.44)
for side, sgn in (("l", 1), ("r", -1)):
    sl = mesh("k701_cab_side_" + side, "k701_red")
    sl.add_box(sgn * 1.05, sgn * 1.08, 0.4, 2.6, 1.5, 2.1)
    sl.add_box(sgn * 1.05, sgn * 1.08, 0.4, 2.6, 2.85, 3.3)
    sl.add_box(sgn * 1.05, sgn * 1.08, 0.4, 0.6, 2.1, 2.85)
    sl.add_box(sgn * 1.05, sgn * 1.08, 2.45, 2.6, 2.1, 2.85)
    gl = mesh("k701_glass_side_" + side, "k701_glass")
    gl.add_box(sgn * 1.06, sgn * 1.07, 0.6, 2.45, 2.1, 2.85)
fr = mesh("k701_cab_front", "k701_red")
fr.add_box(-1.05, 1.05, 0.35, 0.47, 1.5, 1.95)
fr.add_box(-1.05, 1.05, 0.35, 0.47, 2.9, 3.3)
fr.add_box(-1.05, -0.85, 0.35, 0.47, 1.95, 2.9)
fr.add_box(0.85, 1.05, 0.35, 0.47, 1.95, 2.9)
mesh("k701_glass_ws", "k701_glass").add_box(-0.85, 0.85, 0.44, 0.56, 1.95, 2.9)
mesh("k701_glass_rear", "k701_glass").add_box(-0.5, 0.5, 2.63, 2.68, 2.3, 2.95)
mesh("k701_seat_base", "k701_seat").add_box(0.15, 0.75, 1.55, 2.15, 1.72, 1.92)
mesh("k701_seat_back", "k701_seat").add_box(0.15, 0.75, 2.1, 2.25, 1.92, 2.6)
mesh("k701_dash", "k701_black").add_box(-0.9, 0.9, 0.5, 0.85, 1.95, 2.25)
m = Mesh("k701_stwheel", "k701_black")
m.add_torus((0.5, 1.05, 2.38), 0.21, 0.024, seg=20, tseg=6, rot_x_deg=35)
m.add_box(0.47, 0.53, 1.0, 1.1, 2.2, 2.38)
M.append(m)

# --- wheels dae ---
MW = []
tw = Mesh("k701_tire", "k701_rubber")
tw.add_lathe("x", [(0.44, -0.37), (0.62, -0.37), (0.76, -0.34), (0.85, -0.26),
                   (0.885, -0.15), (0.885, 0.15), (0.85, 0.26), (0.76, 0.34),
                   (0.62, 0.37), (0.44, 0.37)], (0, 0, 0), seg=28)
for i in range(22):
    ang = 2 * math.pi * i / 22 + (0.06 if i % 2 else 0.0)
    polar_lug(tw, 0.0, ang, 0.28, 0.885, 0.925, 0.075)
MW.append(tw)
rw = Mesh("k701_rim", "k701_rim")
rw.add_lathe("x", [(0.0, -0.35), (0.30, -0.35), (0.40, -0.33), (0.42, -0.28),
                   (0.42, 0.28), (0.40, 0.33), (0.30, 0.35), (0.0, 0.35)], (0, 0, 0), seg=24)
for i in range(8):
    a = 2 * math.pi * i / 8
    rw.add_cylinder("x", 0.028, 0.05, (0.0, 0.17 * math.cos(a), 0.17 * math.sin(a)), seg=8)
rw.add_cylinder("x", 0.09, 0.06, (0, 0, 0), seg=12)
MW.append(rw)

write_dae(os.path.join(OUT, "k701_body.dae"), M)
write_dae(os.path.join(OUT, "k701_wheels.dae"), MW)

# ================= FLEXBODIES =================
def fb(meshname, groups, pos=None):
    row = [meshname, groups]
    if pos:
        row.append([])
        row.append({"pos": {"x": pos[0], "y": pos[1], "z": pos[2]}})
    return row

flexbodies = [
    ["mesh", "[group]:"],
    fb("k701_hood", ["hood"]),
    fb("k701_grille", ["nose"]),
    fb("k701_light_l", ["nose"]),
    fb("k701_light_r", ["nose"]),
    fb("k701_lightring_l", ["nose"]),
    fb("k701_lightring_r", ["nose"]),
    fb("k701_weight", ["weight"]),
    fb("k701_engine", ["engine"]),
    fb("k701_jointcover_f", ["knuckle_front"]),
    fb("k701_jointcover_r", ["knuckle_rear"]),
    fb("k701_chassis_f", ["frame_front", "axle_front"]),
    fb("k701_chassis_r", ["frame_rear", "axle_rear"]),
    fb("k701_fender_l", ["fenders"]),
    fb("k701_fender_r", ["fenders"]),
    fb("k701_tank_l", ["tank"]),
    fb("k701_tank_r", ["tank"]),
    fb("k701_step_l", ["frame_rear"]),
    fb("k701_step_r", ["frame_rear"]),
    fb("k701_exhaust", ["exhaust"]),
    fb("k701_hitch", ["hitch"]),
    fb("k701_hitchring", ["hitch"]),
    fb("k701_cab_rearwall", ["cab"]),
    fb("k701_cab_roof", ["cab"]),
    fb("k701_cab_side_l", ["cab"]),
    fb("k701_cab_side_r", ["cab"]),
    fb("k701_cab_front", ["cab"]),
    fb("k701_glass_ws", ["cab"]),
    fb("k701_glass_side_l", ["cab"]),
    fb("k701_glass_side_r", ["cab"]),
    fb("k701_glass_rear", ["cab"]),
    fb("k701_seat_base", ["cab"]),
    fb("k701_seat_back", ["cab"]),
    fb("k701_dash", ["cab"]),
    fb("k701_stwheel", ["cab"]),
]
for wname, y_ax, wx in (("FL", -3.15, 0.73), ("FR", -3.15, -0.73),
                        ("RL", 3.15, 0.73), ("RR", 3.15, -0.73)):
    for off in (-0.39, 0.39):
        flexbodies.append(fb("k701_tire", ["tire_" + wname], (wx + off, y_ax, 0.89)))
        flexbodies.append(fb("k701_rim", ["hub_" + wname], (wx + off, y_ax, 0.89)))

spotlights = [
    ["name", "id", "group"],
    {"type": "SpotLight", "castShadows": True, "range": 45, "outerAngle": 42,
     "innerAngle": 22, "brightness": 6, "color": {"r": 255, "g": 244, "b": 214, "a": 255}},
    ["k701_headlight_l", "hl_l", {"offset": {"x": 0, "y": -0.05, "z": 0}, "direction": {"x": 0, "y": -1, "z": 0}}],
    ["k701_headlight_r", "hl_r", {"offset": {"x": 0, "y": -0.05, "z": 0}, "direction": {"x": 0, "y": -1, "z": 0}}],
]

ref = st
ref_nodes = [
    ["ref", "back", "up", "left", "leftCor", "rightCor"],
    ["ref_c", "ref_b", "ref_u", "ref_l", "ref_lc", "ref_rc"],
]
st.add_node("ref_c", 0, 0, 1.5, 10.0, "refnodes")
st.add_node("ref_b", 0, 2.5, 1.5, 10.0, "refnodes")
st.add_node("ref_u", 0, 0, 2.8, 10.0, "refnodes")
st.add_node("ref_l", 1.5, 0, 1.5, 10.0, "refnodes")
st.add_node("ref_lc", 1.5, 0, 1.0, 10.0, "refnodes")
st.add_node("ref_rc", -1.5, 0, 1.0, 10.0, "refnodes")
for a, b in (("ref_c", "ref_b"), ("ref_c", "ref_u"), ("ref_c", "ref_l"),
             ("ref_c", "ref_lc"), ("ref_c", "ref_rc")):
    st.add_beam(a, b, {"beamSpring": 2000000, "beamDamp": 100, "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"}, "refnodes")

part = jb.JbeamPart("kirovets_k701")
part.add("information", {"author": "Vibe Code (Mistral AI)", "name": "Kirovets K-701"})
part.add("key", "kirovets_k701")
part.add("slotType", "main")
part.add("refNodes", ref_nodes)
part.add("nodes", jb.emit_nodes(st))
part.add("beams", jb.emit_beams(st, P_FRAME))
part.add("triangles", jb.emit_tris(st))
part.add("pressureWheels", wheels)
part.add("hydros", hydros)
part.add("flexbodies", flexbodies)
part.add("powertrain", powertrain)
part.add("energyStorage", [["name", "type", "nodes"],
    ["mainTank", "fuel", ["tk_l1", "tk_l2", "tk_r1", "tk_r2"],
     {"energyCapacity": 22700000000, "energyType": "diesel"}]])
part.add("spotlights", spotlights)

jbeam_text = part.render()
with open(os.path.join(OUT, "kirovets_k701.jbeam"), "w", encoding="utf-8") as f:
    f.write(jbeam_text)

errs = jb.check_jbeam_syntax(os.path.join(OUT, "kirovets_k701.jbeam"))
refs = set()
for a, b, _, _ in st.beams:
    refs.update((a, b))
for a, b, c, _, _ in st.tris:
    refs.update((a, b, c))
for n in refs:
    if n not in st.nodes:
        errs.append("unknown node ref: " + n)
unused = set(st.nodes) - refs
if unused:
    errs.append("nodes without beams: " + ", ".join(sorted(unused)))
wheel_names = {"FL", "FR", "RL", "RR"}
for row in powertrain[1:]:
    if row[0] == "differential":
        for k in ("outputName1", "outputName2"):
            if row[3][k] not in wheel_names:
                errs.append("diff output unknown wheel: %s" % row[3][k])
import xml.etree.ElementTree as ET
for dae in ("k701_body.dae", "k701_wheels.dae"):
    try:
        ET.parse(os.path.join(OUT, dae))
    except Exception as e:
        errs.append("dae %s: %s" % (dae, e))
dae_names = set()
for dae in ("k701_body.dae", "k701_wheels.dae"):
    t = ET.parse(os.path.join(OUT, dae))
    for g in t.getroot().iter("{http://www.collada.org/2005/11/COLLADASchema}geometry"):
        dae_names.add(g.get("id"))
for row in flexbodies[1:]:
    if row[0] not in dae_names:
        errs.append("flexbody mesh not in dae: " + row[0])

print("VALIDATION:", "OK" if not errs else errs)
