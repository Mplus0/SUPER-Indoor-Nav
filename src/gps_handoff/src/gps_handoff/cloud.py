"""Translate the world cloud by exactly the correction of its paired pose."""
import numpy as np


def translate(msg, offset):
    fields = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if (msg.header.frame_id != 'world' or min(msg.height, msg.width) <= 0
            or msg.row_step < msg.point_step * msg.width
            or len(msg.data) != msg.row_step * msg.height
            or any(k not in fields or fields[k]+4 > msg.point_step for k in 'xyz')):
        raise ValueError("expected world cloud with FLOAT32 XYZ")
    buf = bytearray(msg.data)
    for k, delta in zip('xy', offset):
        values = np.ndarray((msg.height, msg.width), '>f4' if msg.is_bigendian else '<f4',
                            buf, fields[k], (msg.row_step, msg.point_step))
        values += delta
    msg.data = bytes(buf)
