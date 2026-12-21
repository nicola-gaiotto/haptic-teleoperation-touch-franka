# SPDX-License-Identifier: MIT
# Part of haptic-teleoperation-touch-franka - Copyright (c) 2026 Nicola Gaiotto
"""Minimal reader for the rosbag2 (sqlite3) recordings of this project, no ROS needed.

Decodes only the message types used in the lab recordings (CDR, little endian).
read_bag(path) -> {topic: numpy array}, first column = bag time [s] from the first message.
"""
import sqlite3
import struct

import numpy as np


def _after_header(b):
    """Offset after std_msgs/Header (stamp + frame_id) in the CDR body b."""
    n = struct.unpack_from('<I', b, 8)[0]
    return 12 + n


def _al(off, k):
    return (off + k - 1) // k * k


def _stamped_3d(blob):          # PoseStamped (position), Vector3Stamped, WrenchStamped (force)
    b = blob[4:]
    return struct.unpack_from('<3d', b, _al(_after_header(b), 8))


def _point(blob):
    return struct.unpack_from('<3d', blob, 4)


def _bool(blob):
    return (blob[4],)


def _joy(blob):                 # sensor_msgs/Joy: axes float32[], buttons int32[]
    b = blob[4:]
    off = _al(_after_header(b), 4)
    na = struct.unpack_from('<I', b, off)[0]
    off += 4 + 4 * na
    nb = struct.unpack_from('<I', b, off)[0]
    vals = struct.unpack_from('<%di' % nb, b, off + 4)
    return tuple(vals[:2]) + (0,) * (2 - len(vals[:2]))


def _int32_array(blob):         # std_msgs/Int32MultiArray (layout with no dims)
    b = blob[4:]
    ndim = struct.unpack_from('<I', b, 0)[0]
    assert ndim == 0
    n = struct.unpack_from('<I', b, 8)[0]
    return struct.unpack_from('<%di' % n, b, 12)[:3]


DECODERS = {
    'geometry_msgs/msg/PoseStamped': _stamped_3d,
    'geometry_msgs/msg/Vector3Stamped': _stamped_3d,
    'geometry_msgs/msg/WrenchStamped': _stamped_3d,
    'geometry_msgs/msg/Point': _point,
    'std_msgs/msg/Bool': _bool,
    'sensor_msgs/msg/Joy': _joy,
    'std_msgs/msg/Int32MultiArray': _int32_array,
}


def read_bag(path, topics=None):
    db = sqlite3.connect(path)
    info = {i: (n, t) for i, n, t in db.execute('SELECT id, name, type FROM topics')}
    t0 = db.execute('SELECT MIN(timestamp) FROM messages').fetchone()[0]
    out = {}
    for tid, stamp, blob in db.execute(
            'SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp'):
        name, typ = info[tid]
        if (topics and name not in topics) or typ not in DECODERS:
            continue
        out.setdefault(name, []).append(((stamp - t0) * 1e-9, *DECODERS[typ](blob)))
    return {k: np.array(v, dtype=float) for k, v in out.items()}
