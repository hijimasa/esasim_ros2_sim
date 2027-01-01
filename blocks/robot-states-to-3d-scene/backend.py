import csv
import json
import math
import os
import re
import struct


# ---------------------------------------------------------------- rotations (matrices as rows, z up)
def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mat_vec(m, v):
    return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]


def from_rpy(rpy):
    """URDF's roll, pitch, yaw: Rz(yaw) Ry(pitch) Rx(roll)."""
    (sr, cr), (sp, cp), (sy, cy) = [(math.sin(a), math.cos(a)) for a in rpy]
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def about_axis(axis, angle):
    n = math.sqrt(sum(c * c for c in axis)) or 1.0
    x, y, z = [c / n for c in axis]
    s, c = math.sin(angle), math.cos(angle)
    k = 1 - c
    return [[c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k]]


def quaternion(m, near=None):
    """(x, y, z, w) of a rotation matrix, with the sign that is nearest to `near` so that a view that
    interpolates between frames does not turn the long way round."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1) * 2
        q = [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, s / 4]
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = [s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s]
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = [(m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s]
    else:
        s = math.sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = [(m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4, (m[1][0] - m[0][1]) / s]
    if near is not None and sum(a * b for a, b in zip(q, near)) < 0:
        q = [-c for c in q]
    return q


IDENTITY = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]


# ---------------------------------------------------------------- the robot
class Robot:
    """A robot model (esasim.robot/1): where each link is for given joint values."""

    def __init__(self, model):
        self.name = str(model.get("name") or model.get("robot") or "robot")
        self.joints = model.get("joints") or []
        self.links = model.get("links") or []
        self.to_rad = math.pi / 180 if str(model.get("angle_units") or "deg") == "deg" else 1.0
        self.scale = {"mm": 0.001, "cm": 0.01}.get(str(model.get("units") or "m"), 1.0)
        index = {j.get("name"): i for i, j in enumerate(self.joints)}
        self.parents = []
        for i, j in enumerate(self.joints):
            p = j.get("parent", i - 1 if i else "base")
            self.parents.append(p if isinstance(p, int) else index.get(p, -1))

    def poses(self, values):
        """Rotation and position (metres) of every link: [0] the base, [i + 1] the link joint i moves."""
        out = [(IDENTITY, [0.0, 0.0, 0.0])]
        for i, j in enumerate(self.joints):
            rot, pos = out[self.parents[i] + 1]
            xyz = [c * self.scale for c in j.get("xyz") or [0, 0, 0]]
            pos = [p + d for p, d in zip(pos, mat_vec(rot, xyz))]
            rot = mat_mul(rot, from_rpy(j.get("rpy") or [0, 0, 0]))
            value = float(values.get(j.get("name")) or 0.0)
            kind, axis = j.get("type") or "revolute", j.get("axis") or [0, 0, 1]
            if kind == "prismatic":
                pos = [p + d * value * self.scale for p, d in zip(pos, mat_vec(rot, axis))]
            elif kind != "fixed":
                rot = mat_mul(rot, about_axis(axis, value * self.to_rad))
            out.append((rot, pos))
        return out


def linear(hex_color):
    """'#rrggbb' as the linear RGB that glTF materials hold."""
    m = re.fullmatch(r"#?([0-9a-fA-F]{6})", str(hex_color or ""))
    rgb = [int(m.group(1)[i:i + 2], 16) / 255 for i in (0, 2, 4)] if m else [0.7, 0.72, 0.75]
    return [c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4 for c in rgb]


def write_glb(path, parts, scale):
    """The parts of one link ({v, f, color}, z up) as a GLB file (y up, metres). Returns the middle and the
    size of its bounding box in the link's own axes: views centre a model on it."""
    chunks, views, accessors, primitives, materials = b"", [], [], [], []
    lo, hi = [math.inf] * 3, [-math.inf] * 3

    def view(data, target):
        nonlocal chunks
        views.append({"buffer": 0, "byteOffset": len(chunks), "byteLength": len(data), "target": target})
        chunks += data + b"\0" * (-len(data) % 4)
        return len(views) - 1

    for part in parts:
        v, f = part.get("v") or [], part.get("f") or []
        if len(v) < 9 or len(f) < 3:
            continue
        points = [[v[i] * scale, v[i + 1] * scale, v[i + 2] * scale] for i in range(0, len(v) - 2, 3)]
        for p in points:
            lo, hi = [min(a, b) for a, b in zip(lo, p)], [max(a, b) for a, b in zip(hi, p)]
        y_up = [[p[0], p[2], -p[1]] for p in points]
        accessors.append({"bufferView": view(b"".join(struct.pack("<3f", *p) for p in y_up), 34962),
                          "componentType": 5126, "count": len(y_up), "type": "VEC3",
                          "min": [min(p[k] for p in y_up) for k in range(3)], "max": [max(p[k] for p in y_up) for k in range(3)]})
        accessors.append({"bufferView": view(struct.pack("<%dI" % len(f), *f), 34963),
                          "componentType": 5125, "count": len(f), "type": "SCALAR"})
        materials.append({"pbrMetallicRoughness": {"baseColorFactor": linear(part.get("color")) + [1.0],
                                                   "metallicFactor": 0.1, "roughnessFactor": 0.6}, "doubleSided": True})
        primitives.append({"attributes": {"POSITION": len(accessors) - 2}, "indices": len(accessors) - 1,
                           "material": len(materials) - 1})
    if not primitives:
        return None, None
    doc = {"asset": {"version": "2.0", "generator": "esasim_ros2_sim"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"mesh": 0}], "meshes": [{"primitives": primitives}], "materials": materials,
           "accessors": accessors, "bufferViews": views, "buffers": [{"byteLength": len(chunks)}]}
    text = json.dumps(doc, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    with open(path, "wb") as out:
        out.write(struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(text) + 8 + len(chunks)))
        out.write(struct.pack("<I4s", len(text), b"JSON") + text)
        out.write(struct.pack("<I4s", len(chunks), b"BIN\0") + chunks)
    return [(a + b) / 2 for a, b in zip(lo, hi)], [b - a for a, b in zip(lo, hi)]


def shape_entity(shape, scale):
    """A scene object for a simple shape of the robot model (its own axes: a cylinder along z), or None."""
    try:
        if shape["type"] == "box":
            return {"shape": "box", "size": [float(c) * scale for c in shape["size"]][:3]}
        if shape["type"] == "cylinder":
            return {"shape": "cylinder", "radius": float(shape["radius"]) * scale, "height": float(shape["length"]) * scale}
        if shape["type"] == "sphere":
            return {"shape": "sphere", "radius": float(shape["radius"]) * scale}
    except (KeyError, TypeError, ValueError, IndexError):
        pass
    return None


# ---------------------------------------------------------------- the runs
def read_states(f):
    rows = []
    for line in f.read_text().splitlines():
        line = line.strip()
        if line:
            row = json.loads(line)
            if "t" in row:
                rows.append(row)
    return rows


def passed_by_scenario(files):
    """From the evaluation's table: scenario -> passed."""
    out = {}
    for f in files:
        if f.name.lower().endswith(".csv"):
            for row in csv.DictReader(f.read_text().splitlines()):
                if row.get("passed") not in (None, ""):
                    out[row.get("scenario") or ""] = str(row["passed"]).strip().lower() in ("1", "true", "yes")
    return out


def marker_of(text, values):
    """The Marker setting with a scenario's values filled in: 'x y' or 'x y z', or None."""
    try:
        words = str(text or "").format(**values).replace(",", " ").split()
        numbers = [float(w) for w in words]
    except (KeyError, IndexError, ValueError):
        return None
    return (numbers + [0.005])[:3] if len(numbers) >= 2 else None  # a flat disc, lying on the floor


def run(ctx):
    models = [f for f in ctx.inputs.get("model", []) if ".robot.json" in f.name.lower() and not f.name.lower().endswith(".gz")]
    if not models:
        raise RuntimeError("No robot model (.robot.json) in the Robot model input")
    robot = Robot(models[0].read_json())
    state_files = sorted((f for f in ctx.inputs.get("states", []) if f.name.lower().endswith(".jsonl")), key=lambda f: f.name)
    if not state_files:
        raise RuntimeError("No recorded states (.jsonl) in the States input")
    values_of = {}
    for f in ctx.inputs.get("states", []):
        if os.path.basename(f.name) == "scenarios.json":
            values_of = {s.get("name"): s.get("values") or {} for s in f.read_json().get("scenarios") or []}
    passed = passed_by_scenario(ctx.inputs.get("results", []))
    rate = float(ctx.params.get("rate") or 20)
    radius = float(ctx.params.get("marker_radius") or 0.1)

    # One object per simple shape of a link (a box, a cylinder, a sphere: drawn by the views themselves), and one
    # model file per link for its other shapes. Views centre a model file, so that object follows the file's centre.
    safe = re.sub(r"[^A-Za-z0-9_]", "_", robot.name) or "robot"
    entities, moving = [], []   # moving: (object id, link, its rotation and place in the link)

    def add(entity, link, rot, offset):
        entity["id"] = safe if not entities else "%s_%d" % (safe, len(entities))
        entities.append(entity)
        moving.append((entity["id"], link, rot, offset))

    for i, link in enumerate(robot.links):
        parts = link.get("parts") or ([link] if link.get("v") else [])
        files = str(ctx.params.get("shapes") or "simple shapes") == "model files"
        meshes = []
        for part in parts:
            entity = None if files else shape_entity(part.get("shape"), robot.scale)
            if entity is None:
                meshes.append(part)
                continue
            entity["color"] = part.get("color") or "#b4b9c0"
            add(entity, i, from_rpy(part["shape"].get("rpy") or [0, 0, 0]), [c * robot.scale for c in part["shape"].get("xyz") or [0, 0, 0]])
        file = "%s_link%d.glb" % (safe, i)
        centre, size = write_glb(ctx.output("scene", file), meshes, robot.scale) if meshes else (None, None)
        if centre is not None:
            # The 3D view draws the object's shape until the file has come from the worker: a box of the
            # link's size, in its colour, so that the robot has its outline from the start.
            add({"model": file, "model_size": 0, "shape": "box", "size": [max(d, 0.001) for d in size],
                 "color": meshes[0].get("color") or "#b4b9c0"}, i, IDENTITY, centre)
    if not entities:
        raise RuntimeError("The robot model has no shapes to draw")

    runs, marked = [], False
    for f in state_files:
        name = os.path.splitext(os.path.basename(f.name))[0]
        rows = read_states(f)
        if not rows:
            ctx.log("%s: no states, left out" % f.name)
            continue
        marker = marker_of(ctx.params.get("marker"), values_of.get(name, {}))
        marked = marked or marker is not None
        fields = ["t"] + [eid + "." + k for eid, _, _, _ in moving for k in ("x", "y", "z", "qx", "qy", "qz", "qw")]
        if marker:
            fields += ["marker.x", "marker.y", "marker.z"]
        frames, last, near = [], None, {}
        t0, values = float(rows[0]["t"]), {}
        for n, row in enumerate(rows):
            values.update({k: v for k, v in row.items() if k != "t" and isinstance(v, (int, float))})
            t = float(row["t"]) - t0
            if last is not None and n < len(rows) - 1 and rate > 0 and t - last < 1 / rate - 1e-9:
                continue
            last = t
            poses = robot.poses(values)
            frame = [round(t, 4)]
            for eid, i, turn, offset in moving:
                rot, pos = poses[i]
                near[eid] = quaternion(mat_mul(rot, turn), near.get(eid))
                frame += [round(p + d, 4) for p, d in zip(pos, mat_vec(rot, offset))] + [round(c, 5) for c in near[eid]]
            frames.append(frame + (marker or []))
        one = {"label": name, "fields": fields, "frames": frames}
        if name in passed:
            one["success"] = passed[name]
        runs.append(one)
        ctx.log("%s: %d frames over %.1f s" % (name, len(frames), frames[-1][0]))
        ctx.progress(100 * len(runs) / len(state_files), name)
    if not runs:
        raise RuntimeError("None of the state files holds states")
    if marked:
        entities.append({"id": "marker", "shape": "cylinder", "radius": radius, "height": 0.01,
                         "color": str(ctx.params.get("marker_color") or "#2e9e5b")})
    scene = {"format": "esasim.scene/1", "up": "z", "title": str(ctx.params.get("title") or robot.name),
             "environment": {"preset": "studio"}, "entities": entities, "runs": runs}
    ctx.write_json("scene", "scene.json", scene)
    return {"runs": len(runs), "objects": len(entities), "frames": sum(len(r["frames"]) for r in runs)}
