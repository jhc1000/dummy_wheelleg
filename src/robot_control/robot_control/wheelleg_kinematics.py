"""Forward kinematics for wheel centers in the URDF base_link frame."""

import math
import xml.etree.ElementTree as ET

# Keep the legacy degree-to-URDF conversion aligned with gazebo_bridge_node.
LEG_SIGN = (1, 1, -1, 1, -1, 1, 1, 1, -1, 1, -1, 1)
LEGS = ('LF', 'RF', 'LR', 'RR')


def _vector(text, default):
    return tuple(map(float, text.split())) if text else default


def _rotate(vector, axis, angle):
    length = math.sqrt(sum(v * v for v in axis))
    if not length:
        return vector
    x, y, z = (v / length for v in axis)
    a, b, c = vector
    cosine, sine = math.cos(angle), math.sin(angle)
    dot = x * a + y * b + z * c
    cross = (y * c - z * b, z * a - x * c, x * b - y * a)
    return tuple(vector[i] * cosine + cross[i] * sine + axis_value * dot * (1 - cosine)
                 for i, axis_value in enumerate((x, y, z)))


def _rotate_rpy(vector, rpy):
    for axis, angle in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), rpy):
        vector = _rotate(vector, axis, angle)
    return vector


class WheellegKinematics:
    def __init__(self, urdf_path):
        try:
            root = ET.parse(urdf_path).getroot()
        except ET.ParseError as exc:
            raise ValueError(f'invalid URDF: {exc}') from exc
        joints = {joint.get('name'): joint for joint in root.findall('joint')}
        self._chains = {}
        for leg in LEGS:
            chain = []
            for suffix in ('hr', 'hp2', 'k', 'w'):
                joint = joints[f'{leg}_{suffix}_joint']
                origin = joint.find('origin')
                xyz = _vector(origin.get('xyz') if origin is not None else None, (0, 0, 0))
                rpy = _vector(origin.get('rpy') if origin is not None else None, (0, 0, 0))
                axis_element = joint.find('axis')
                axis = _vector(axis_element.get('xyz') if axis_element is not None else None, (1, 0, 0))
                chain.append((xyz, rpy, axis))
            self._chains[leg] = chain

    def wheel_centers(self, positions):
        """Convert 12 legacy degree values to wheel centers in meters."""
        if len(positions) != 12 or not all(math.isfinite(v) for v in positions):
            raise ValueError('expected 12 finite joint positions')
        angles = [math.radians(v) * sign for v, sign in zip(positions, LEG_SIGN)]
        centers = {}
        for index, leg in enumerate(LEGS):
            chain = self._chains[leg]
            point = chain[3][0]  # wheel joint origin in the knee frame
            for joint_index in (2, 1, 0):
                xyz, rpy, axis = chain[joint_index]
                point = _rotate(point, axis, angles[index * 3 + joint_index])
                point = _rotate_rpy(point, rpy)
                point = tuple(a + b for a, b in zip(xyz, point))
            centers[leg] = point
        return centers
