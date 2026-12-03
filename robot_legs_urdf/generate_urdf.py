#!/usr/bin/env python3
"""Generate the URDF from the component meshes, placements and mate records
exported from Legs_prototype_324.SLDASM. Requires NumPy.
"""
import json, os, struct
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT = "robot_legs"

# ---------------------------------------------------------------- assumptions
# Parts have "Material <not specified>" in SolidWorks, so printed/structural
# parts get a uniform density. Motors use CubeMars catalogue masses instead.
#
# Mass of each part, in priority order:
#   1. MEASURED_MASS  - weighed or slicer-reported mass (kg), keyed by part file name
#   2. MOTOR_MASS     - catalogue masses of the CubeMars motors (kg)
#   3. DENSITY x mesh volume, for everything else
# The inertia tensor is always taken from the part's shape, scaled to its mass.
MEASURED_MASS = {  # Bambu Studio slicer weights, 15 % infill, per single part
    "thigh": 0.25599,
    "Calf_v4": 0.24774,
    "bi_pivot": 0.03002,
    "Hip_pitch_roll_bracket": 0.02676,
    "Hip_pitch_roll_cover": 0.03691,
    "Hip_pitch_roll": 0.05852,
    "hip_roll_yaw": 0.09213,
    "Left_Ball_Joint_Link": 0.01044,
    "Left_Foot_Link": 0.07655,
    "Left_Toe_Link": 0.03131,
    "Motor_Arm_Link": 0.01670,
    "motor_attachement_new_2": 0.02419,
    "New_ankle_joint": 0.02970,
    "small_pivot": 0.00642,
}
MOTOR_MASS = {"ak80-64": 0.850, "ak70-10-2": 0.621, "AK-60": 0.380}  # kg
# Effective density of a 15 %-infill print, pooled over all 14 measured parts
# above (total slicer mass / total mesh volume). Used only for unmeasured parts.
DENSITY = 600.0  # kg/m^3
# effort [Nm], velocity [rad/s] from CubeMars peak torque / 48 V no-load speed
AK80_64 = (120.0, 7.85)
AK70_10 = (24.8, 50.3)
AK60_6 = (9.0, 67.0)
# No limit mates exist in the CAD -> placeholder limits (radians).
LIMITS = {
    "hip_pitch": (-1.57, 1.57), "hip_roll": (-0.6, 0.6), "hip_yaw": (-0.8, 0.8),
    "knee": (-2.0, 2.0), "ankle_pitch": (-0.8, 0.8), "ankle_roll": (-0.5, 0.5),
    "crank": (-3.14, 3.14), "ball": (-1.0, 1.0),
}
# Which end of each ankle push-rod is kept in the URDF tree ("foot" or "crank").
# The other end is the loop closure listed in loop_closures.json.
ROD_PARENT = {"outer": "crank", "inner": "foot"}

# Fit the exported link tree to the assembly at its saved pose.
mate_records = json.load(open(os.path.join(HERE, "cad_mates.json")))
def mate_point(name):
    return np.asarray(mate_records[name][0][1][:3])
def mate_axis(name, reference):
    direction = np.asarray(mate_records[name][0][1][3:6])
    return direction if direction @ reference >= 0 else -direction
JOINT_AXES = {
    "left": dict(hip_pitch="Concentric67", hip_roll="Concentric2", hip_yaw="Concentric6",
                 knee="Concentric66", ankle_pitch="Concentric35", ankle_roll="Concentric11"),
    "right": dict(hip_pitch="Concentric68", hip_roll="Concentric46", hip_yaw="Concentric47",
                  knee="Concentric63", ankle_pitch="Concentric57", ankle_roll="Concentric50"),
}
RODS = {
    "left": dict(outer=(1, "Concentric31", "Coincident122", "Coincident126", "Ball-9"),
                 inner=(2, "Concentric38", "Coincident134", "Coincident135", "Ball-10")),
    "right": dict(outer=(3, "Concentric58", "Coincident136", "Coincident137", "Left_Lower_Toe_Rod_Ball_Joint_Link-4"),
                  inner=(4, "Concentric61", "Coincident138", "Coincident139", "Left_Lower_Toe_Rod_Ball_Joint_Link-3")),
}
ORIGIN_CAD = (mate_point("Concentric67") + mate_point("Concentric68")) / 2
G = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])

# Rigid groups: components with no remaining DOF between them (or only an
# unconstrained spin about a shared axis, see README).
GROUPS = {
  "left": dict(
    hip_pitch=["Hip_pitch_roll-1", "ak80-64-1", "Hip_pitch_roll_bracket-1"],
    hip_roll=["hip_roll_yaw-1", "ak70-10-2-1", "Hip_pitch_roll_cover-1"],
    thigh=["thigh-1", "AK-60-1"],
    calf=["Calf_v4-1", "motor_attachement_new-2", "motor_attachement_new_2-1", "AK-60-2", "AK-60-3"],
    ankle_cross=["Left_Ball_Joint_Link-1"],
    foot=["Left_Foot_Link-1", "Left_Toe_Link-1", "toe_lock-1", "bi_pivot-1",
          "small_pivot-1", "Ball-8", "Ball-11", "spacer_2.675-1", "spacer_2.675-2"],
  ),
  "right": dict(
    hip_pitch=["Hip_pitch_roll-2", "ak80-64-2", "Hip_pitch_roll_bracket-2"],
    hip_roll=["hip_roll_yaw-2", "ak70-10-2-2", "Hip_pitch_roll_cover-2"],
    thigh=["thigh-2", "AK-60-4"],
    calf=["Calf_v4-2", "motor_attachement_new-3", "motor_attachement_new_2-2", "AK-60-5", "AK-60-6"],
    ankle_cross=["Left_Ball_Joint_Link-2"],
    foot=["Left_Foot_Link-2", "Left_Toe_Link-2", "toe_lock-2", "bi_pivot-2",
          "small_pivot-2", "Ball-12", "Ball-13", "spacer_2.675-3", "spacer_2.675-4"],
  ),
}
# ------------------------------------------------------------------ helpers
cad = json.load(open(os.path.join(HERE, "cad_transforms.json")))["components"]

def part_of(inst):
    return cad[inst]["part"]

def comp_pose(inst):
    """world rotation / position of a component (URDF frame)."""
    c = cad[inst]
    R = np.array(c["R_rows"]).T          # column convention: p_asm = R p_part + t
    return G @ R, G @ (np.array(c["p"]) - ORIGIN_CAD)

def W(p):  # CAD point -> URDF world
    return G @ (np.asarray(p, float) - ORIGIN_CAD)

def Wv(v):
    v = G @ np.asarray(v, float); return v / np.linalg.norm(v)

_mp_cache = {}
def mesh_massprops(part):
    """volume, centroid, inertia about centroid (unit density), part frame."""
    if part in _mp_cache: return _mp_cache[part]
    with open(os.path.join(HERE, "meshes", part + ".stl"), "rb") as f:
        f.seek(80); n = struct.unpack("<I", f.read(4))[0]
        rec = np.frombuffer(f.read(50 * n), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    v = rec["v"].astype(np.float64); a, b, c = v[:, 0], v[:, 1], v[:, 2]
    d = np.einsum("ij,ij->i", a, np.cross(b, c))           # 6*signed tet volumes
    V = d.sum() / 6.0
    com = (d[:, None] * (a + b + c)).sum(0) / (24.0 * V)
    # second moments  int x_i x_j dV  over tets with apex at origin
    S = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            S[i, j] = (d * (2 * (a[:, i]*a[:, j] + b[:, i]*b[:, j] + c[:, i]*c[:, j])
                            + a[:, i]*b[:, j] + a[:, j]*b[:, i] + a[:, i]*c[:, j] + a[:, j]*c[:, i]
                            + b[:, i]*c[:, j] + b[:, j]*c[:, i])).sum() / 120.0
    S_c = S - V * np.outer(com, com)
    I = np.trace(S_c) * np.eye(3) - S_c
    _mp_cache[part] = (V, com, I)
    return _mp_cache[part]

def comp_inertial(inst):
    part = part_of(inst)
    V, com, I = mesh_massprops(part)
    m = MEASURED_MASS.get(part, MOTOR_MASS.get(part, DENSITY * V))
    I = I * (m / V)
    Rw, tw = comp_pose(inst)
    return m, Rw @ com + tw, Rw @ I @ Rw.T

def rpy(R):
    sy = -R[2, 0]
    if abs(sy) < 1 - 1e-9:
        return np.arctan2(R[2, 1], R[2, 2]), np.arcsin(sy), np.arctan2(R[1, 0], R[0, 0])
    return np.arctan2(-R[1, 2], R[1, 1]), np.arcsin(np.clip(sy, -1, 1)), 0.0

f6 = lambda v: " ".join(f"{x:.6f}" for x in v)
f9 = lambda v: " ".join(f"{x:.9g}" for x in v)

# ------------------------------------------------------------- build model
links, joints, closures = [], [], []

def add_link(name, origin_w, comps, comment=""):
    links.append(dict(name=name, origin=np.asarray(origin_w, float), comps=comps, comment=comment))

def add_joint(name, jtype, parent, child, axis_w=None, lim=None, eff_vel=(0.0, 10.0), comment=""):
    joints.append(dict(name=name, type=jtype, parent=parent, child=child,
                       axis=axis_w, lim=lim, ev=eff_vel, comment=comment))

add_link("base_link", np.zeros(3), ["Base_Link-1", "ak70-10-2-base_left", "ak70-10-2-base_right"],
         "Base_link_fixed.SLDASM: revised base and two AK70-10 housings")

for s, mates_by_joint in JOINT_AXES.items():
    g = GROUPS[s]
    def position(joint):
        return W(mate_point(mates_by_joint[joint]))
    def direction(joint, reference):
        return Wv(mate_axis(mates_by_joint[joint], reference))
    o_pitch, o_roll, o_yaw = map(position, ("hip_pitch", "hip_roll", "hip_yaw"))
    o_knee, o_ap, o_ar = map(position, ("knee", "ankle_pitch", "ankle_roll"))

    add_link(f"{s}_hip_pitch_link", o_pitch, g["hip_pitch"])
    add_link(f"{s}_hip_roll_link", o_roll, g["hip_roll"])
    add_link(f"{s}_thigh_link", o_yaw, g["thigh"])
    add_link(f"{s}_calf_link", o_knee, g["calf"])
    add_link(f"{s}_ankle_cross_link", o_ap, g["ankle_cross"])
    add_link(f"{s}_foot_link", o_ar, g["foot"])

    add_joint(f"{s}_hip_pitch_joint", "revolute", "base_link", f"{s}_hip_pitch_link", direction("hip_pitch", (0, 0, -1)),
              LIMITS["hip_pitch"], AK70_10,
              mates_by_joint["hip_pitch"] + " | AK70-10 on base_link")
    add_joint(f"{s}_hip_roll_joint", "revolute", f"{s}_hip_pitch_link", f"{s}_hip_roll_link", direction("hip_roll", (1, 0, 0)),
              LIMITS["hip_roll"], AK80_64, mates_by_joint["hip_roll"] + " | AK80-64")
    add_joint(f"{s}_hip_yaw_joint", "revolute", f"{s}_hip_roll_link", f"{s}_thigh_link", direction("hip_yaw", (0, 1, 0)),
              LIMITS["hip_yaw"], AK70_10, mates_by_joint["hip_yaw"] + " | AK70-10")
    add_joint(f"{s}_knee_joint", "revolute", f"{s}_thigh_link", f"{s}_calf_link", direction("knee", (0, 0, -1)),
              LIMITS["knee"], AK60_6, mates_by_joint["knee"] + " | AK60-6 on thigh")
    add_joint(f"{s}_ankle_pitch_joint", "revolute", f"{s}_calf_link", f"{s}_ankle_cross_link", direction("ankle_pitch", (0, 0, -1)),
              LIMITS["ankle_pitch"], (0.0, 20.0), mates_by_joint["ankle_pitch"] + " | PASSIVE (driven through rods)")
    add_joint(f"{s}_ankle_roll_joint", "revolute", f"{s}_ankle_cross_link", f"{s}_foot_link", direction("ankle_roll", (1, 0, 0)),
              LIMITS["ankle_roll"], (0.0, 20.0), mates_by_joint["ankle_roll"] + " | PASSIVE (driven through rods)")

    # ---- parallel ankle drive: crank (actuated) -> ball -> rod -> ball -> foot
    for tag in ("outer", "inner"):
        assembly, crank_mate_name, crank_mate, foot_mate, ball = RODS[s][tag]
        crank_comps = [next(name for name, _ in mate_records[crank_mate_name]
                            if name.startswith("Motor_Arm_Link-")), ball]
        rod_prefix = f"rod-{assembly}__"
        rod_components = [name for name in cad if name.startswith(rod_prefix)]
        assert len(rod_components) == 3, rod_components
        crank_o = W(mate_point(crank_mate_name))
        ba, bb = W(mate_point(crank_mate)), W(mate_point(foot_mate))
        cn, rn = f"{s}_ankle_{tag}_crank_link", f"{s}_ankle_{tag}_rod_link"
        add_link(cn, crank_o, crank_comps)
        axis_w = Wv(mate_axis(crank_mate_name, (0, 0, -1)))
        add_joint(f"{s}_ankle_{tag}_crank_joint", "revolute", f"{s}_calf_link", cn, axis_w,
                  LIMITS["crank"], AK60_6, crank_mate_name + " | AK60-6 ankle actuator")
        if ROD_PARENT[tag] == "foot":
            parent, pivot, tree_mate = f"{s}_foot_link", bb, foot_mate
            close_link, close_pt, close_mate = cn, ba - crank_o, crank_mate
        else:
            parent, pivot, tree_mate = cn, ba, crank_mate
            close_link, close_pt, close_mate = f"{s}_foot_link", bb - o_ar, foot_mate
        d1, d2 = f"{s}_ankle_{tag}_ball_x_link", f"{s}_ankle_{tag}_ball_y_link"
        add_link(d1, pivot, [], "massless helper for ball joint")
        add_link(d2, pivot, [], "massless helper for ball joint")
        add_link(rn, pivot, rod_components)
        add_joint(f"{s}_ankle_{tag}_ball_x_joint", "revolute", parent, d1, np.array([1., 0, 0]), LIMITS["ball"], (0.0, 50.0), "PASSIVE ball joint, " + tree_mate)
        add_joint(f"{s}_ankle_{tag}_ball_y_joint", "revolute", d1, d2, np.array([0., 1, 0]), LIMITS["ball"], (0.0, 50.0), "PASSIVE ball joint")
        add_joint(f"{s}_ankle_{tag}_ball_z_joint", "revolute", d2, rn, np.array([0., 0, 1]), LIMITS["ball"], (0.0, 50.0), "PASSIVE ball joint")
        other_end = ba if ROD_PARENT[tag] == "foot" else bb
        closures.append(dict(name=f"{s}_ankle_{tag}_loop", link_a=rn, point_a=other_end - pivot,
                             link_b=close_link, point_b=close_pt, mates=close_mate))

# Ensure all tessellated component instances are accounted for once.
assigned = [component for link in links for component in link["comps"]]
assert len(assigned) == len(set(assigned)) and set(assigned) == set(cad), (
    set(cad) - set(assigned), set(assigned) - set(cad)
)

# --------------------------------------------------------------- emit URDF
by_name = {l["name"]: l for l in links}
out = [f'<?xml version="1.0"?>',
       f'<!-- Generated by generate_urdf.py from Legs_prototype_324.SLDASM.',
       f'     Zero configuration matches the saved assembly pose. X forward, Z up.',
       f'     Kinematic loops (ankle push-rods) have one end cut;',
       f'     see the <loop_closure> comments at the end and README.md. -->',
       f'<robot name="{ROBOT}">']
total_mass = 0.0
for l in links:
    o = l["origin"]
    out.append(f'  <link name="{l["name"]}">' + (f'  <!-- {l["comment"]} -->' if l["comment"] else ""))
    if l["comps"]:
        ms, cs, Is = zip(*[comp_inertial(c) for c in l["comps"]])
        m = sum(ms); com = sum(mi * ci for mi, ci in zip(ms, cs)) / m
        I = sum(Ii + mi * (np.dot(ci - com, ci - com) * np.eye(3) - np.outer(ci - com, ci - com))
                for mi, ci, Ii in zip(ms, cs, Is))
        total_mass += m
        out += [f'    <inertial>', f'      <origin xyz="{f6(com - o)}" rpy="0 0 0"/>',
                f'      <mass value="{m:.6f}"/>',
                f'      <inertia ixx="{I[0,0]:.4e}" ixy="{I[0,1]:.4e}" ixz="{I[0,2]:.4e}" iyy="{I[1,1]:.4e}" iyz="{I[1,2]:.4e}" izz="{I[2,2]:.4e}"/>',
                f'    </inertial>']
    else:
        out += ['    <inertial>', '      <origin xyz="0 0 0" rpy="0 0 0"/>', '      <mass value="0.001"/>',
                '      <inertia ixx="1e-8" ixy="0" ixz="0" iyy="1e-8" iyz="0" izz="1e-8"/>', '    </inertial>']
    for c in l["comps"]:
        Rw, tw = comp_pose(c)
        xyz, r = tw - o, rpy(Rw)
        mesh = f'package://{ROBOT}/meshes/{part_of(c)}.stl'
        for tagname in ("visual", "collision"):
            out += [f'    <{tagname} name="{c}">', f'      <origin xyz="{f9(xyz)}" rpy="{f9(r)}"/>',
                    f'      <geometry><mesh filename="{mesh}"/></geometry>']
            if tagname == "visual":
                col = "0.15 0.15 0.15 1" if part_of(c) in MOTOR_MASS else "0.75 0.75 0.78 1"
                out.append(f'      <material name="{"motor" if part_of(c) in MOTOR_MASS else "part"}"><color rgba="{col}"/></material>')
            out.append(f'    </{tagname}>')
    out.append('  </link>')
for j in joints:
    p, c = by_name[j["parent"]], by_name[j["child"]]
    out.append(f'  <!-- {j["comment"]} -->' if j["comment"] else "")
    out.append(f'  <joint name="{j["name"]}" type="{j["type"]}">')
    out += [f'    <parent link="{j["parent"]}"/>', f'    <child link="{j["child"]}"/>',
            f'    <origin xyz="{f9(c["origin"] - p["origin"])}" rpy="0 0 0"/>']
    if j["type"] != "fixed":
        out.append(f'    <axis xyz="{f9(j["axis"])}"/>')
        lo, hi = j["lim"]; e, v = j["ev"]
        out.append(f'    <limit lower="{lo}" upper="{hi}" effort="{e}" velocity="{v}"/>')
        out.append('    <dynamics damping="0.0" friction="0.0"/>')
    out.append('  </joint>')
out.append('  <!-- Loop closures (not representable in URDF). Each pair of points must coincide:')
for cl in closures:
    out.append(f'       <loop_closure name="{cl["name"]}" type="spherical" link_a="{cl["link_a"]}" xyz_a="{f9(cl["point_a"])}" '
               f'link_b="{cl["link_b"]}" xyz_b="{f9(cl["point_b"])}"/>  from {cl["mates"]}')
out.append('  -->')
out.append('</robot>')
txt = "\n".join(x for x in out if x != "") + "\n"
open(os.path.join(HERE, f"{ROBOT}.urdf"), "w").write(txt)  # ROS (package://)
open(os.path.join(HERE, f"{ROBOT}_relative_paths.urdf"), "w").write(  # PyBullet / MuJoCo / Isaac
    txt.replace(f"package://{ROBOT}/meshes/", "meshes/"))
json.dump([{**cl, "point_a": cl["point_a"].tolist(), "point_b": cl["point_b"].tolist()} for cl in closures],
          open(os.path.join(HERE, "loop_closures.json"), "w"), indent=1)
print(f"wrote {ROBOT}.urdf: {len(links)} links, {len(joints)} joints, total mass {total_mass:.3f} kg")
