"""Render the assembly manual's pictures from the robot description into "Assembly manual/images/".

Every link mesh of the arm's model (the simulators' MJCF, CAD link names) is split into its shells and sorted into
printed parts, servos (one piece per servo, with its 4 mounting screws), horns and M3 screws (the joint stops). The
base (redrawn 2026-11-29) is four pieces, named as in `STEP files/`: the Electronics case that holds J1's servo, the
Base under it that the arm stands on, the U-shaped Electronics lid on top, and the ESP32-POE2 under the case, its parts
facing down, drawn in its own colours. The tool draws the M3 x 8 screws and board spacers at the holes in the CAD.
The pictures show
the arm in its standby pose, built up step by step:
- **Fitted parts:** light grey.
- **New parts:** in colour.
- **A part that goes onto a horn:** drawn pulled back along that joint's axis, with an arrow to where it goes.

    pip install mujoco trimesh pillow numpy scipy
    python tools/render_assembly.py
"""
import argparse
import math
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "firmware" / "tools" / "sim" / "model" / "RAFT.xml"   # the CAD link names and one mesh per link
OUT = ROOT / "Assembly manual" / "images"
W, H = 1500, 1100                      # rendered size; saved 1000 wide
FOVY = 30.0
LINKS = ["base_link", "link1", "link2", "link3", "link4", "link5", "link6", "gripper_trigger"]
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper_trigger_joint"]
SERVO_LINK = dict(zip(JOINTS, ["base_link", "link1", "link3", "link3", "link4", "link5", "link6"]))   # where each servo sits

# Source Robotics palette: new printed parts Moderate Cyan, new servos Dark Gray, new horns Soft Blue, new screws
# Dusty Purple; fitted parts in neutral greys
COL = {
    ("printed", "new"): (0.216, 0.776, 0.647, 1), ("printed", "done"): (0.72, 0.735, 0.76, 1), ("printed", "ghost"): (0.72, 0.735, 0.76, 0.25),
    ("servo", "new"): (0.16, 0.17, 0.22, 1), ("servo", "done"): (0.42, 0.43, 0.48, 1), ("servo", "ghost"): (0.42, 0.43, 0.48, 0.3),
    ("horn", "new"): (0.57, 0.74, 0.84, 1), ("horn", "done"): (0.70, 0.72, 0.76, 1), ("horn", "ghost"): (0.70, 0.72, 0.76, 0.3),
    ("screw", "new"): (0.43, 0.37, 0.61, 1), ("screw", "done"): (0.58, 0.59, 0.63, 1), ("screw", "ghost"): (0.58, 0.59, 0.63, 0.3),
}
# the ESP32-POE2 in its own colours: Olimex's red board, its parts dark, the Ethernet jack's shield metal
BOARD_RGBA = {"pcb": (0.74, 0.12, 0.12, 1), "parts": (0.13, 0.13, 0.15, 1), "jack": (0.80, 0.81, 0.83, 1)}
# The base's screws, from height maps of the 2026-11-29 CAD (base frame, mm): (x, y) of each hole, where the head sits
# (z) and which way the screw points into the part. All are M3 x 8.
#   board:   through the board's 3.2 mm holes into the Electronics case's 2.7 mm holes (5 mm floor), the head under the board
#   bottom:  through the case floor's 3.1 mm holes into the Base's 2.7 mm holes (14 mm deep), the head on the floor
#   lid:     through the lid's 3.1 mm holes into the case rim's 2.7 mm holes (10 mm deep), the head on the lid
BASE_SCREWS = {
    "board": ([(-30.2, 32.6), (19.8, 32.6), (-30.2, -19.4), (19.8, -19.4)], -3.8, +1),
    "bottom": ([(-51.0, 41.75), (22.55, 41.8), (-51.0, -41.75), (22.55, -41.8)], 5.0, -1),
    "lid": ([(-55.0, 31.0), (27.5, 31.0), (-55.0, -31.9), (27.5, -31.9)], 22.3, -1),
}
INK = (41, 43, 55)                      # Dark Gray
CYAN = (55, 198, 165)                   # Moderate Cyan
CORE = (20, 57, 82)                     # Core Blue


# ---------------------------------------------------------------- the model's shells in world coordinates (standby pose)
def world_meshes():
    m = mujoco.MjModel.from_xml_path(str(MJCF))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    meshes = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        k = m.geom_dataid[g]
        v0, nv, f0, nf = m.mesh_vertadr[k], m.mesh_vertnum[k], m.mesh_faceadr[k], m.mesh_facenum[k]
        v = m.mesh_vert[v0:v0 + nv] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        meshes[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, k)] = trimesh.Trimesh(v, m.mesh_face[f0:f0 + nf], process=True)
    axes = {}
    for j in JOINTS:
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        axes[j] = (d.xanchor[i].copy(), d.xaxis[i].copy())
    return meshes, axes


def kind(shell):
    e = np.sort(shell.extents * 1000)[::-1]
    if shell.is_watertight and abs(e[0] - 18) < 2 and abs(e[1] - 18) < 2 and e[2] < 6:
        return "horn"                                    # 25-tooth disc horn, 18 mm across
    if abs(e[0] - 8) < 1 and abs(e[1] - 5.5) < 0.6 and abs(e[2] - 5.5) < 0.6:
        return "m3"                                      # M3 x 8 socket head (a joint stop)
    if abs(e[0] - 6.4) < 0.5 and abs(e[1] - 1.9) < 0.3:
        return "servo_screw"                             # the servo's own mounting screws
    if (shell.is_watertight and abs(shell.volume) * 1e9 > 2000) or e[0] > 50:
        return "printed"
    return "servo"


def joint_dist(p, anchor, axis):
    """how far p is from a joint: off its axis line, plus a quarter of the way along it from the joint's anchor
    (J4 and J6 share one line in the standby pose)"""
    r = p - anchor
    along = np.dot(r, axis)
    return np.linalg.norm(r - along * axis) + 0.25 * abs(along)


def clusters(shells, gap=0.0004):
    """groups shells whose bounding boxes touch (a servo drawn as many surface pieces)"""
    n = len(shells)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    b = [s.bounds for s in shells]
    for i in range(n):
        for k in range(i + 1, n):
            if np.all(b[i][0] - gap <= b[k][1]) and np.all(b[k][0] - gap <= b[i][1]):
                parent[find(i)] = find(k)
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(shells[i])
    return list(groups.values())


def split_base(shells):
    """the base's own pieces: the Base (94 x 90 mm, down to the floor), the Electronics lid (3 mm thick, on top) and
    the ESP32-POE2's shells (everything else below the Electronics case); the rest is the case with J1's servo"""
    bottom, lid, board, rest = None, None, [], []
    for s in shells:
        lo, hi = s.bounds
        if s.extents.max() > 0.08 and lo[2] < -0.04:
            bottom = s
        elif s.extents.max() > 0.08 and s.extents.min() < 0.0035 and lo[2] > 0.01:
            lid = s
        elif hi[2] < -0.0003:
            board.append(s)
        else:
            rest.append(s)
    return rest, bottom, lid, board


def m3_screw(x, y, z, into, length=0.008):
    """an M3 socket head cap screw (head 5.5 x 3 mm): its head's underside at (x, y, z) mm, pointing +z or -z (into)"""
    head = trimesh.creation.cylinder(radius=0.00275, height=0.003, sections=32)
    head.apply_translation([0, 0, -0.0015 * into])
    shank = trimesh.creation.cylinder(radius=0.0015, height=length, sections=24)
    shank.apply_translation([0, 0, 0.5 * length * into])
    s = trimesh.util.concatenate([head, shank])
    s.apply_translation(np.array([x, y, z]) / 1000)
    return s


def base_pieces(board):
    """The ESP32-POE2, its spacers and the M3 x 8 fasteners for the base assembly."""
    pcb = max(board, key=lambda s: s.extents.max())
    others = [s for s in board if s is not pcb]
    jack = min(others, key=lambda s: s.bounds[0][0])            # the Ethernet jack sticks out at the back (-x)
    parts = [s for s in others if s is not jack]
    pieces = {"esp_pcb": dict(mesh=pcb, cls="electronics", rgba=BOARD_RGBA["pcb"]),
              "esp_jack": dict(mesh=jack, cls="electronics", rgba=BOARD_RGBA["jack"]),
              "esp_parts": dict(mesh=trimesh.util.concatenate(parts), cls="electronics", rgba=BOARD_RGBA["parts"])}
    for group, (holes, z, into) in BASE_SCREWS.items():
        for k, (x, y) in enumerate(holes):
            pieces[f"m3_{group}_{k}"] = dict(mesh=m3_screw(x, y, z, into), cls="screw")
    # Show each spacer spanning the CAD gap from the PCB to the underside of the case at z = 0.
    gap = -pcb.bounds[1, 2]
    for k, (x, y) in enumerate(BASE_SCREWS["board"][0]):
        spacer = trimesh.creation.annulus(r_min=0.0016, r_max=0.003, height=gap)
        spacer.apply_translation([x / 1000, y / 1000, -gap / 2])
        pieces[f"board_spacer_{k}"] = dict(mesh=spacer, cls="printed")
    return pieces


def build_pieces(meshes, axes, base=True):
    """pieces: name -> dict(mesh, cls); base=False leaves the Base, the lid and the board in base_link's printed part and
    draws no screws for them (the README pictures show the arm as the robot description colours it)"""
    pieces, shells = {}, {}
    for link in LINKS:
        shells[link] = {"printed": [], "servo": [], "servo_screw": [], "m3": [], "horn": []}
        own = meshes[link].split(only_watertight=False)
        if link == "base_link" and base:
            own, bottom, lid, board = split_base(own)
            pieces["base_bottom"] = dict(mesh=bottom, cls="printed")
            pieces["base_lid"] = dict(mesh=lid, cls="printed")
            pieces.update(base_pieces(board))
        for s in own:
            shells[link][kind(s)].append(s)
    for link in LINKS:
        for h in shells[link]["horn"]:
            j = min(JOINTS, key=lambda jn: joint_dist(h.centroid, *axes[jn]))
            pieces[f"horn_{j}"] = dict(mesh=h, cls="horn")
    for link in LINKS:
        sh = shells[link]
        pieces[f"{link}_printed"] = dict(mesh=trimesh.util.concatenate(sh["printed"]), cls="printed")
        # servos: the shells that touch make one servo; the biggest groups are the servos of this link's joints
        joints = [j for j in JOINTS if SERVO_LINK[j] == link]
        if joints:
            gs = sorted(clusters(sh["servo"]), key=lambda g: -sum(x.area for x in g))
            seeds = [list(g) for g in gs[:len(joints)]]
            seed_c = [np.mean([x.centroid for x in sd], axis=0) for sd in seeds]
            for g in gs[len(joints):]:
                c = np.mean([x.centroid for x in g], axis=0)
                k = min(range(len(seeds)), key=lambda i: np.linalg.norm(seed_c[i] - c))
                if np.linalg.norm(seed_c[k] - c) < 0.03:
                    seeds[k].extend(g)
                else:                                    # loose surface pieces of the printed part itself
                    pieces[f"{link}_printed"]["mesh"] = trimesh.util.concatenate([pieces[f"{link}_printed"]["mesh"], *g])
            cent = [np.mean([x.centroid for x in sd], axis=0) for sd in seeds]
            order = min(([0, 1], [1, 0]) if len(joints) == 2 else ([0],),
                        key=lambda o: sum(np.linalg.norm(cent[o[i]] - pieces[f"horn_{j}"]["mesh"].centroid) for i, j in enumerate(joints)))
            for i, j in enumerate(joints):
                sd = seeds[order[i]]
                c = cent[order[i]]
                own = [x for x in sh["servo_screw"] if min(cent, key=lambda cc: np.linalg.norm(cc - x.centroid)) is c]
                pieces[f"servo_{j}"] = dict(mesh=trimesh.util.concatenate(sd), cls="servo")
                if own:
                    pieces[f"sscrew_{j}"] = dict(mesh=trimesh.util.concatenate(own), cls="screw")
        for k, s in enumerate(sh["m3"]):
            pieces[f"m3_{link}_{k}"] = dict(mesh=s, cls="screw")
    return pieces


# ---------------------------------------------------------------- a static scene: every piece a world geom
def scene(pieces, tmp):
    assets, geoms = [], []
    for name, p in pieces.items():
        path = Path(tmp) / f"{name}.stl"
        p["mesh"].export(path)
        assets.append(f'<mesh name="{name}" file="{path.as_posix()}" inertia="shell"/>')
        geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" rgba="1 1 1 1" contype="0" conaffinity="0"/>')
    xml = f"""<mujoco>
  <visual>
    <global offwidth="{W}" offheight="{H}" fovy="{FOVY}"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="0.42 0.42 0.42" diffuse="0.45 0.45 0.45" specular="0.08 0.08 0.08"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="1 1 1" rgb2="1 1 1" width="256" height="1536"/>
    <material name="floor" rgba="0.89 0.895 0.905 1" specular="0" reflectance="0"/>
    {''.join(assets)}
  </asset>
  <worldbody>
    <light pos="0.3 -0.4 1.0" dir="-0.25 0.35 -1" directional="true" castshadow="true" diffuse="0.45 0.45 0.45"/>
    <light pos="-0.4 0.3 0.8" dir="0.4 -0.3 -0.8" directional="true" castshadow="false" diffuse="0.18 0.18 0.2"/>
    <geom name="floor" type="plane" size="6 6 0.01" pos="0 0 -0.0005" material="floor" contype="0" conaffinity="0"/>
    {''.join(geoms)}
  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    return m, mujoco.MjData(m)


# ---------------------------------------------------------------- camera and projection
def cam_frame(az, el):
    a, e = math.radians(az), math.radians(el)
    fwd = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.cross(fwd, [0, 0, 1])
    right /= np.linalg.norm(right)
    return fwd, right, np.cross(right, fwd)


def project(p, cam):
    fwd, right, up = cam_frame(cam.azimuth, cam.elevation)
    dv = np.asarray(p) - (np.array(cam.lookat) - cam.distance * fwd)
    f = (H / 2) / math.tan(math.radians(FOVY) / 2)
    z = dv @ fwd
    return np.array([W / 2 + f * (dv @ right) / z, H / 2 - f * (dv @ up) / z])


def fit_camera(points, az, el, margin):
    pts = np.asarray(points)
    lo, hi = pts.min(0), pts.max(0)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = (lo + hi) / 2
    cam.azimuth, cam.elevation = az, el
    cam.distance = margin * max(np.linalg.norm(hi - lo) / 2, 0.035) / math.sin(math.radians(FOVY) / 2)
    return cam


# ---------------------------------------------------------------- 2D overlay: arrows, labels, title
def font(size, bold=False):
    for n in (["segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf"] if bold else ["segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"]):
        try:
            return ImageFont.truetype(n, size)
        except OSError:
            pass
    return ImageFont.load_default()


def arrow(dr, a, b, col=CYAN, width=6):
    a, b = np.asarray(a, float), np.asarray(b, float)
    v = b - a
    L = np.linalg.norm(v)
    if L < 40:
        return
    u = v / L
    n = np.array([-u[1], u[0]])
    s = 0.0
    while s < L - 36:
        dr.line([tuple(a + u * s), tuple(a + u * min(s + 18, L - 36))], fill=col, width=width)
        s += 30
    tip = b
    dr.polygon([tuple(tip), tuple(tip - u * 36 + n * 16), tuple(tip - u * 36 - n * 16)], fill=col)


def label(dr, anchor, text, offset, fnt):
    ax, ay = anchor
    lx, ly = ax + offset[0], ay + offset[1]
    tw, th = dr.textbbox((0, 0), text, font=fnt)[2:]
    pad = 12
    box = [lx, ly - th / 2 - pad, lx + tw + 2 * pad, ly + th / 2 + pad] if offset[0] >= 0 else [lx - tw - 2 * pad, ly - th / 2 - pad, lx, ly + th / 2 + pad]
    shift = min(0, W - 12 - box[2]) + max(0, 12 - box[0])          # keep the box inside the picture
    box = [box[0] + shift, box[1], box[2] + shift, box[3]]
    lx += shift
    dr.line([(ax, ay), (lx, ly)], fill=INK, width=3)
    dr.ellipse([ax - 6, ay - 6, ax + 6, ay + 6], fill=INK)
    dr.rounded_rectangle(box, radius=10, fill=(255, 255, 255), outline=(200, 202, 208), width=2)
    dr.text((box[0] + pad, ly - th / 2 - 5), text, fill=INK, font=fnt)


def title(dr, number, text):
    f1, f2 = font(46, True), font(40)
    nw = dr.textbbox((0, 0), number, font=f1)[2]
    dr.rounded_rectangle([40, 36, 40 + nw + 36, 106], radius=14, fill=CORE)
    dr.text((58, 42), number, fill=(255, 255, 255), font=f1)
    dr.text((40 + nw + 60, 48), text, fill=INK, font=f2)




# ---------------------------------------------------------------- the steps
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--only", nargs="*", help="render only these pictures, by name without .png (e.g. 01b_esp32)")
    ap.add_argument("--out", default=str(OUT), help="where the pictures go (default: the manual's images folder)")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    meshes, axes = world_meshes()
    P = build_pieces(meshes, axes)
    # The Shoulder and the cover are separate solids in the CAD link mesh. The larger one carries J2.
    shoulder = P["link1_printed"]
    body, shoulder_lid = sorted(shoulder["mesh"].split(only_watertight=False), key=lambda shell: -shell.area)
    shoulder["mesh"] = body
    P["shoulder_lid"] = dict(mesh=shoulder_lid, cls="printed")
    for k, p in P.items():
        e = np.sort(p["mesh"].extents * 1000)[::-1]
        print(f"  {k:28s} {p['cls']:11s} {e[0]:6.1f} x {e[1]:5.1f} x {e[2]:5.1f} mm")
    J = dict(zip(["J1", "J2", "J3", "J4", "J5", "J6", "J7"], JOINTS))
    box_centre = lambda n: P[n]["mesh"].bounds.mean(axis=0)
    UP, DOWN = np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.0])

    def away(jk):
        """along joint jk's axis, from its servo through its horn"""
        j = J[jk]
        a = axes[j][1]
        return a if np.dot(P[f"horn_{j}"]["mesh"].centroid - P[f"servo_{j}"]["mesh"].centroid, a) > 0 else -a

    def servo_set(jk):
        j = J[jk]
        return [n for n in (f"servo_{j}", f"sscrew_{j}") if n in P]

    def stops(link):
        return [n for n in P if n.startswith(f"m3_{link}_")]

    def screws(group):
        return [n for n in P if n.startswith(f"m3_{group}_")]

    built, steps = set(), []

    def step(key, number, text, new, move=(), along=None, dist=0.05, at=None, more=(), ghost=(), labels=(), az=135, el=-20,
             margin=1.5, only=None, floor=True, focus=None):
        """move/along/dist/at: the part that goes on, pulled back, with an arrow from `at` to where it goes;
        more: further groups that move, each (names, direction, distance, arrow anchor or None)"""
        new = [n for n in new if n in P]
        moves = ([([n for n in move if n in P], along, dist, at)] if move else []) + \
            [([n for n in ns if n in P], a, d_, a_) for ns, a, d_, a_ in more]
        steps.append(dict(key=key, number=number, text=text, new=new, done=set(built), moves=moves, ghost=set(ghost),
                          labels=list(labels), az=az, el=el, margin=margin, only=only, floor=floor, focus=focus))
        built.update(new)

    hJ = lambda jk: f"horn_{J[jk]}"
    plate = ["base_link_printed", *servo_set("J1"), hJ("J1")]
    board = ["esp_pcb", "esp_jack", "esp_parts"]
    spacers = [n for n in P if n.startswith("board_spacer_")]
    board_mount = [*board, *spacers, *screws("board")]
    bottom = ["base_bottom", *screws("bottom")]
    lid = ["base_lid", *screws("lid")]
    m2 = "4 × supplied M2"
    step("01_base", "1a", "J1 servo with its horn fitted", plate, ghost=["base_link_printed"],
         labels=[(f"servo_{J['J1']}", "J1 servo, ID 0", (-300, 140)), (hJ("J1"), "Horn, after the 4 servo screws", (190, -100)),
                 ("base_link_printed", "Electronics case", (260, 150))], az=130, el=-26, margin=1.48)
    # Mount and wire the board while the underside of the case is accessible.
    # Screw order: back left, front left, back right, front right (BASE_SCREWS).
    step("01b_esp32", "1b", "ESP32-POE2 under the Electronics case", board_mount,
         move=board, along=DOWN, dist=0.080, at="esp_pcb",
         more=[(spacers, DOWN, 0.040, spacers[3]), (screws("board"), DOWN, 0.115, screws("board")[3])],
         only=[*plate, *board_mount], floor=False, focus=[*plate, *board_mount],
         labels=[("esp_pcb", "ESP32-POE2, parts facing down", (180, 90)), ("esp_jack", "Ethernet jack at the back", (-180, -40)),
                 (spacers[3], "4 printed spacers", (170, -10)),
                 (screws("board")[3], "4 × M3 × 8", (160, 70)), ("base_link_printed", "Electronics case, seen from below", (220, -100))],
         az=55, el=16, margin=1.28)
    step("01c_housing", "1c", "Base under the Electronics case", bottom, move=["base_bottom"], along=DOWN, dist=0.045,
         more=[(screws("bottom"), UP, 0.035, screws("bottom")[2])], only=[*plate, *board_mount, *bottom],
         focus=[*plate, *bottom],
         labels=[("base_bottom", "Base", (250, 120)), (screws("bottom")[2], "4 × M3 × 8", (-200, 110))],
         az=130, el=-26, margin=1.3)
    step("02a_shoulder", "2a", "Shoulder onto J1's horn", ["link1_printed"], move=["link1_printed"], along=away("J1"), dist=0.055,
         labels=[("link1_printed", "Shoulder with lid off", (230, -70)), (hJ("J1"), m2, (-260, 40))], at=hJ("J1"), az=130, el=-22)
    lid_lift = 0.035
    lid_top = box_centre("shoulder_lid")
    lid_top[2] = P["shoulder_lid"]["mesh"].bounds[1, 2] + lid_lift
    step("02b_j2_servo", "2b", "J2 servo and Shoulder lid", [*servo_set("J2"), hJ("J2"), *stops("link1"), "shoulder_lid"],
         move=["shoulder_lid"], along=UP, dist=lid_lift, at="shoulder_lid", ghost=["link1_printed"],
         labels=[(f"servo_{J['J2']}", "J2 servo, ID 1", (250, 80)), (hJ("J2"), "Horn secured first", (-215, 150)),
                 (lid_top, "Fit the lid last", (230, -20)),
                 *[(n, "M3 × 8 stop screw", (-180, -70)) for n in stops("link1")]], az=130, el=-20, margin=1.5)
    step("03_upper_arm", "3", "Upper arm onto J2's horn", ["link2_printed"], move=["link2_printed"], along=away("J2"), dist=0.055,
         labels=[("link2_printed", "Upper arm", (-260, -160)), (hJ("J2"), m2, (230, 110))], at=hJ("J2"), az=130, el=-14, margin=1.35)
    elbow = ["link3_printed", *servo_set("J3"), *servo_set("J4"), hJ("J3"), hJ("J4"), *stops("link3")]
    step("04a_elbow_servos", "4a", "J3 and J4 servos and stop screw into the Elbow", elbow, ghost=["link3_printed"],
         labels=[(f"servo_{J['J3']}", "J3 servo, ID 2", (-310, 210)), (f"servo_{J['J4']}", "J4 servo, ID 3", (230, -230)),
                 (hJ("J3"), "J3 horn, after the servo screws", (-290, -90)), (hJ("J4"), "J4 horn, after the servo screws", (250, -70)),
                 *[(n, "M3 × 8 stop screw", (240, 120)) for n in stops("link3")]], az=150, el=-22, margin=1.6)
    # the elbow, with both servos in it, goes onto the upper arm through J3's horn: it moves from the horn toward its servo
    step("04b_elbow_on", "4b", "Elbow onto the Upper arm", [], move=elbow, along=-away("J3"), dist=0.055, at=hJ("J3"),
         labels=[("link3_printed", "Elbow", (230, -150)), (hJ("J3"), "4 × supplied M2 at J3 horn", (-140, 230))],
         az=140, el=-16, margin=1.45)
    step("05a_lower_arm", "5a", "Lower arm onto J4's horn", ["link4_printed"], move=["link4_printed"], along=away("J4"), dist=0.055,
         labels=[("link4_printed", "Lower arm", (200, -170)), (hJ("J4"), m2, (-250, 120))], at=hJ("J4"), az=130, el=-22)
    step("05b_j5_servo", "5b", "J5 servo and stop screw into the Lower arm", [*servo_set("J5"), hJ("J5"), *stops("link4")],
         ghost=["link4_printed"],
         labels=[(f"servo_{J['J5']}", "J5 servo, ID 4", (-320, 140)), (hJ("J5"), "Horn, after the 4 servo screws", (220, -110)),
                 *[(n, "M3 × 8 stop screw", (240, 90)) for n in stops("link4")]], az=130, el=-22)
    step("06a_wrist", "6a", "Wrist onto J5's horn", ["link5_printed"], move=["link5_printed"], along=away("J5"), dist=0.05,
         labels=[("link5_printed", "Wrist", (220, -150)), (hJ("J5"), m2, (-260, 120))], at=hJ("J5"), az=130, el=-22)
    step("06b_j6_servo", "6b", "J6 servo and stop screw into the Wrist", [*servo_set("J6"), hJ("J6"), *stops("link5")],
         ghost=["link5_printed"],
         labels=[(f"servo_{J['J6']}", "J6 servo, ID 5", (-320, 150)), (hJ("J6"), "Horn, after the 4 servo screws", (220, 110)),
                 *[(n, "M3 × 8 stop screw", (220, -160)) for n in stops("link5")]], az=130, el=-22)
    step("07a_handle", "7a", "Gripper handle onto J6's horn", ["link6_printed"], move=["link6_printed"], along=away("J6"), dist=0.055,
         labels=[("link6_printed", "Gripper handle", (210, -190)), (hJ("J6"), "3 × supplied M2", (-260, 120))], at=hJ("J6"), az=130, el=-20)
    step("07b_j7_servo", "7b", "Trigger servo into the handle", [*servo_set("J7"), hJ("J7")],
         ghost=["link6_printed"],
         labels=[(f"servo_{J['J7']}", "Trigger servo, ID 6", (-330, -150)), (hJ("J7"), "Horn, after the 4 servo screws", (230, 110))],
         az=115, el=-20, margin=2.6)
    step("08_trigger", "8", "Gripper trigger onto its horn", ["gripper_trigger_printed"], move=["gripper_trigger_printed"],
         along=away("J7"), dist=0.045, labels=[("gripper_trigger_printed", "Gripper trigger", (230, 120)), (hJ("J7"), "4 × M2 × 10", (-260, -130))],
         at=hJ("J7"), az=130, el=-20)
    step("09_base_lid", "9", "Electronics lid", lid, move=["base_lid"], along=UP, dist=0.03,
         more=[(screws("lid"), UP, 0.06, screws("lid")[0])], only=[*plate, *board_mount, *bottom, *lid],
         focus=[*plate, *bottom, *lid],
         labels=[("base_lid", "Electronics lid", (-280, 70)), (screws("lid")[0], "4 × M3 × 8", (220, -120))],
         az=120, el=-30, margin=1.2)
    names = {"base_link_printed": "Electronics case", "base_bottom": "Base", "link1_printed": "Shoulder", "link2_printed": "Upper arm",
             "link3_printed": "Elbow", "link4_printed": "Lower arm", "link5_printed": "Wrist", "link6_printed": "Gripper handle",
             "gripper_trigger_printed": "Gripper trigger"}
    offs = {"base_link_printed": (-260, 60), "base_bottom": (-260, 60), "link1_printed": (-260, 40), "link2_printed": (-280, 0),
            "link3_printed": (-230, -130), "link4_printed": (-170, -150), "link5_printed": (150, -190), "link6_printed": (220, -90),
            "gripper_trigger_printed": (200, 130)}
    overview = dict(key="00_arm", number="", text="", new=[], done=set(built), moves=[], ghost=set(),
                    labels=[(k, v, offs[k]) for k, v in names.items()], az=128, el=-16, margin=1.12, only=None, floor=True, focus=None)

    with tempfile.TemporaryDirectory() as tmp:
        m, d = scene(P, tmp)
        r = mujoco.Renderer(m, H, W)
        gid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in P}
        floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        pos0 = {n: m.geom_pos[g].copy() for n, g in gid.items()}     # the compiler's offset to each mesh's centre
        for s in [overview] + steps:
            if args.only and s["key"] not in args.only:
                continue
            off = {n: np.zeros(3) for n in P}
            for names_, along, dist, _ in s["moves"]:
                for n in names_:
                    off[n] = off[n] + along * dist
            moving = {n for names_, *_ in s["moves"] for n in names_}
            shown = []
            for n, g in gid.items():
                state = "ghost" if n in s["ghost"] else "new" if n in s["new"] or n in moving else "done" if n in s["done"] else None
                if s["only"] is not None and n not in s["only"]:
                    state = None
                if state and "rgba" in P[n]:                 # the board in its own colours
                    m.geom_rgba[g] = P[n]["rgba"][:3] + ((0.3,) if state == "ghost" else (1.0,))
                else:
                    m.geom_rgba[g] = COL[(P[n]["cls"], state)] if state else (0, 0, 0, 0)
                m.geom_pos[g] = pos0[n] + off[n]
                if state:
                    shown.append(n)
            # the floor under the lowest piece shown; out of sight for a view from below
            m.geom_pos[floor][2] = min(P[n]["mesh"].bounds[0][2] + off[n][2] for n in shown) - 0.0005 if s["floor"] else -5.0
            mujoco.mj_forward(m, d)
            focus = s["focus"] or (s["new"] + sorted(moving) if s["new"] or moving else list(s["done"]))
            pts = []
            for n in focus:
                b = P[n]["mesh"].bounds
                pts += [b[0], b[1]] + ([b[0] + off[n], b[1] + off[n]] if n in moving else [])
            cam = fit_camera(pts, s["az"], s["el"], s["margin"])
            r.update_scene(d, camera=cam)
            img = Image.fromarray(r.render())
            dr = ImageDraw.Draw(img)
            for names_, along, dist, at in s["moves"]:
                c = box_centre(at) if at else np.mean([box_centre(n) for n in names_], axis=0)
                arrow(dr, project(c + along * dist, cam), project(c, cam))
            fl = font(34)
            for n, text, o in s["labels"]:
                if isinstance(n, np.ndarray):                   # a point, not a piece
                    label(dr, project(n, cam), text, o, fl)
                elif n in P:
                    label(dr, project(box_centre(n) + off[n], cam), text, o, fl)
            if s["number"]:
                title(dr, s["number"], s["text"])
            img.resize((1000, round(1000 * H / W)), Image.LANCZOS).save(out / f"{s['key']}.png", optimize=True)
            print(f"  wrote {s['key']}.png")
        r.close()


if __name__ == "__main__":
    main()
