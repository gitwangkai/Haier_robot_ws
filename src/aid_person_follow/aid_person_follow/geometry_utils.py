"""Small geometry helpers shared by the aid_person_follow nodes."""
import math


def wrap_angle(angle):
    """Wrap an angle into (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_rot(q):
    """Quaternion -> row-major 3x3 rotation matrix (nested tuples).

    Returned as plain Python numbers so this module stays numpy-free; callers
    that already use numpy wrap it with ``np.array(...)``.
    """
    x, y, z, w = q.x, q.y, q.z, q.w
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def yaw_from_quaternion(q):
    """Extract the yaw (rotation about z) from a quaternion message."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def quat_rotate(q, v):
    """Rotate the 3-tuple ``v`` by quaternion ``q`` (no tf_transformations dep)."""
    ux, uy, uz, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    cx = uy * vz - uz * vy
    cy = uz * vx - ux * vz
    cz = ux * vy - uy * vx
    c2x = uy * cz - uz * cy
    c2y = uz * cx - ux * cz
    c2z = ux * cy - uy * cx
    return (vx + 2.0 * (w * cx + c2x),
            vy + 2.0 * (w * cy + c2y),
            vz + 2.0 * (w * cz + c2z))


def transform_point(tf, point):
    """Apply a TransformStamped to a 3-tuple point."""
    t = tf.transform.translation
    rx, ry, rz = quat_rotate(tf.transform.rotation, point)
    return (rx + t.x, ry + t.y, rz + t.z)


def clamp(value, low, high):
    return low if value < low else (high if value > high else value)
