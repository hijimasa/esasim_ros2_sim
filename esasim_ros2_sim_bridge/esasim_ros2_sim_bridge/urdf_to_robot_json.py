"""A URDF as a robot model for EsaSim's 3D view (esasim.robot/1).

  ros2 run esasim_ros2_sim_bridge urdf_to_robot_json <robot.urdf> <out.robot.json>

The model has the URDF's joints as a tree (each hangs on the joint that moves its parent link)
and, for each link, the triangles of its <visual> shapes (of its <collision> shapes when it
has none) in the link's own frame: boxes, cylinders, spheres, and .stl / .obj meshes. Metres
and radians, as in the URDF. Warnings go to stderr.

A robot whose root link is not named "world" moves freely, and the view only moves joints: the
model gets six joints before the root link, BASE_JOINTS, for the root link's place (m) and its
yaw, pitch and roll (rad). joint_states_jsonl sends them with the robot's own joints. A root
link named "world" is fixed where the robot stands, as in the simulator.
"""
import json
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

DEFAULT_COLOR = '#b4b9c0'
# (name, type, axis): the root link's pose is T(x) T(y) T(z) Rz(yaw) Ry(pitch) Rx(roll).
BASE_JOINTS = (('base:x', 'prismatic', [1, 0, 0]), ('base:y', 'prismatic', [0, 1, 0]), ('base:z', 'prismatic', [0, 0, 1]),
               ('base:yaw', 'continuous', [0, 0, 1]), ('base:pitch', 'continuous', [0, 1, 0]),
               ('base:roll', 'continuous', [1, 0, 0]))


def floats(text, default):
    return [float(v) for v in text.split()] if text else list(default)


def rotation(rpy):
    """URDF's fixed-axis roll, pitch, yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    (sr, cr), (sp, cp), (sy, cy) = [(math.sin(a), math.cos(a)) for a in rpy]
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def placed(vertices, xyz, rpy):
    r = rotation(rpy)
    return [[r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2] + xyz[i] for i in range(3)] for v in vertices]


def box(size):
    x, y, z = [s / 2 for s in size]
    v = [[sx * x, sy * y, sz * z] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    f = [0, 1, 3, 0, 3, 2, 4, 6, 7, 4, 7, 5, 0, 4, 5, 0, 5, 1, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 5, 7, 1, 7, 3]
    return v, f


def cylinder(radius, length, sides=32):
    v, f = [[0, 0, -length / 2], [0, 0, length / 2]], []
    for i in range(sides):
        a = 2 * math.pi * i / sides
        v += [[radius * math.cos(a), radius * math.sin(a), -length / 2],
              [radius * math.cos(a), radius * math.sin(a), length / 2]]
    for i in range(sides):
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * ((i + 1) % sides), 3 + 2 * ((i + 1) % sides)
        f += [b0, b1, t1, b0, t1, t0, 0, b1, b0, 1, t0, t1]
    return v, f


def sphere(radius, rings=12, sides=24):
    v, f = [], []
    for i in range(rings + 1):
        p = math.pi * i / rings
        for j in range(sides):
            a = 2 * math.pi * j / sides
            v.append([radius * math.sin(p) * math.cos(a), radius * math.sin(p) * math.sin(a), radius * math.cos(p)])
    for i in range(rings):
        for j in range(sides):
            a, b = i * sides + j, i * sides + (j + 1) % sides
            f += [a, a + sides, b + sides, a, b + sides, b]
    return v, f


def read_stl(path):
    with open(path, 'rb') as file:
        data = file.read()
    count = struct.unpack_from('<I', data, 80)[0] if len(data) >= 84 else 0
    v = []
    if len(data) == 84 + 50 * count:  # binary: the size says so (an ASCII file may start with "solid" too)
        for n in range(count):
            v += [list(struct.unpack_from('<3f', data, 84 + 50 * n + 12 + 12 * k)) for k in range(3)]
    else:
        for line in data.decode('ascii', 'replace').splitlines():
            words = line.split()
            if words[:1] == ['vertex']:
                v.append([float(w) for w in words[1:4]])
    return v, list(range(len(v)))


def read_obj(path):
    v, f = [], []
    with open(path, errors='replace') as file:
        for line in file:
            words = line.split()
            if words[:1] == ['v']:
                v.append([float(w) for w in words[1:4]])
            elif words[:1] == ['f']:
                corners = [int(w.split('/')[0]) for w in words[1:]]
                corners = [c - 1 if c > 0 else len(v) + c for c in corners]
                for k in range(1, len(corners) - 1):
                    f += [corners[0], corners[k], corners[k + 1]]
    return v, f


def mesh_path(filename, urdf_dir):
    if filename.startswith('package://'):
        package, _, rest = filename[len('package://'):].partition('/')
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory(package), rest)
    if filename.startswith('file://'):
        return filename[len('file://'):]
    return os.path.join(urdf_dir, filename)


def shape(geometry, urdf_dir):
    """(vertices, faces) of a <geometry>; raises with what is wrong."""
    child = geometry[0] if len(geometry) else None
    if child is None:
        raise ValueError('empty <geometry>')
    if child.tag == 'box':
        return box(floats(child.get('size'), [0, 0, 0]))
    if child.tag == 'cylinder':
        return cylinder(float(child.get('radius')), float(child.get('length')))
    if child.tag == 'sphere':
        return sphere(float(child.get('radius')))
    if child.tag == 'mesh':
        path = mesh_path(child.get('filename', ''), urdf_dir)
        extension = os.path.splitext(path)[1].lower()
        if extension not in ('.stl', '.obj'):
            raise ValueError('mesh ' + path + ': only .stl and .obj are read')
        v, f = read_stl(path) if extension == '.stl' else read_obj(path)
        scale = floats(child.get('scale'), [1, 1, 1])
        return [[c * s for c, s in zip(vertex, scale)] for vertex in v], f
    raise ValueError('<' + child.tag + '> is not a shape this reads')


def hex_color(rgba):
    return '#' + ''.join('%02x' % max(0, min(255, round(c * 255))) for c in rgba[:3])


def link_parts(link, materials, urdf_dir, warnings):
    elements = link.findall('visual') or link.findall('collision')
    parts = []
    for element in elements:
        geometry = element.find('geometry')
        try:
            v, f = shape(geometry if geometry is not None else [], urdf_dir)
        except Exception as error:  # a shape left out is better than no model
            warnings.append('link ' + link.get('name', '?') + ': ' + str(error) + ', left out')
            continue
        origin = element.find('origin')
        xyz = floats(origin.get('xyz') if origin is not None else None, [0, 0, 0])
        rpy = floats(origin.get('rpy') if origin is not None else None, [0, 0, 0])
        color = DEFAULT_COLOR
        material = element.find('material')
        if material is not None:
            rgba = material.find('color')
            color = hex_color(floats(rgba.get('rgba'), [])) if rgba is not None else materials.get(material.get('name'), color)
        part = {'v': [round(c, 5) for vertex in placed(v, xyz, rpy) for c in vertex], 'f': f, 'color': color}
        primitive = geometry[0]
        if primitive.tag in ('box', 'cylinder', 'sphere'):
            # What the mesh was made from, for readers that draw simple shapes themselves.
            part['shape'] = dict({'type': primitive.tag, 'xyz': xyz, 'rpy': rpy},
                                 **{k: floats(primitive.get(k), []) if k == 'size' else float(primitive.get(k))
                                    for k in ('size', 'radius', 'length') if primitive.get(k) is not None})
        parts.append(part)
    return {'parts': parts} if parts else {}


def convert(urdf_xml, urdf_dir='.'):
    """(model, warnings) of a URDF's text."""
    robot = ET.fromstring(urdf_xml)
    warnings = []
    materials = {}
    for material in robot.findall('material'):
        rgba = material.find('color')
        if rgba is not None:
            materials[material.get('name')] = hex_color(floats(rgba.get('rgba'), []))
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = [joint for joint in robot.findall('joint') if joint.find('parent') is not None]
    children = {joint.find('child').get('link') for joint in joints}
    roots = [name for name in links if name not in children]
    if len(roots) != 1:
        raise ValueError('the URDF has %d root links, not one' % len(roots))

    root_parts = link_parts(links[roots[0]], materials, urdf_dir, warnings)
    out_joints, out_links, root_joint = [], [root_parts], 'base'
    if roots[0] != 'world':
        # The root link's shapes go with the last of the base joints, and nothing stays at the base.
        parent = 'base'
        for name, kind, axis in BASE_JOINTS:
            out_joints.append({'name': name, 'parent': parent, 'type': kind, 'xyz': [0, 0, 0], 'rpy': [0, 0, 0], 'axis': axis})
            parent = name
        out_links, root_joint = [{}] * len(BASE_JOINTS) + [root_parts], parent

    def descend(parent_link, parent_joint):
        for joint in joints:
            if joint.find('parent').get('link') != parent_link:
                continue
            kind = joint.get('type', 'fixed')
            if kind not in ('revolute', 'continuous', 'prismatic', 'fixed'):
                warnings.append('joint ' + joint.get('name') + ': type ' + kind + ' is shown as fixed')
                kind = 'fixed'
            origin, axis = joint.find('origin'), joint.find('axis')
            out_joints.append({
                'name': joint.get('name'), 'parent': parent_joint, 'type': kind,
                'xyz': floats(origin.get('xyz') if origin is not None else None, [0, 0, 0]),
                'rpy': floats(origin.get('rpy') if origin is not None else None, [0, 0, 0]),
                'axis': floats(axis.get('xyz') if axis is not None else None, [1, 0, 0]),
            })
            child = joint.find('child').get('link')
            out_links.append(link_parts(links[child], materials, urdf_dir, warnings))
            descend(child, joint.get('name'))

    descend(roots[0], root_joint)
    model = {'format': 'esasim.robot/1', 'name': robot.get('name', 'robot'), 'units': 'm', 'angle_units': 'rad',
             'joints': out_joints, 'links': out_links}
    return model, warnings


def main():
    if len(sys.argv) != 3:
        sys.exit('usage: urdf_to_robot_json <robot.urdf> <out.robot.json>')
    with open(sys.argv[1]) as file:
        model, warnings = convert(file.read(), os.path.dirname(os.path.abspath(sys.argv[1])))
    for warning in warnings:
        print('warning: ' + warning, file=sys.stderr)
    with open(sys.argv[2], 'w') as file:
        json.dump(model, file, separators=(',', ':'))
