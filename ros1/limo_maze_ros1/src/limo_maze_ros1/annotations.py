"""Target association and map export for the Python 2.7 Melodic runtime."""
from __future__ import division

import base64
import binascii
import errno
import json
import math
import os
import shutil
import struct
import tempfile
import time
import uuid
import zlib
from array import array
from xml.sax.saxutils import escape


def finite(value):
    return not (math.isnan(value) or math.isinf(value))


def recent(stamp_ns, now_ns, max_age_s):
    return stamp_ns > 0 and 0 <= now_ns - stamp_ns <= max_age_s * 1e9


class TargetTracker(object):
    """Associate same-class observations by planar map distance, across distinct frames."""

    def __init__(self, radius, min_hits, window_s):
        if not finite(radius) or radius <= 0 or not finite(window_s) or window_s <= 0:
            raise ValueError('merge_radius_m and confirmation_window_s must be positive')
        if isinstance(min_hits, bool) or not isinstance(min_hits, int) or min_hits < 2:
            raise ValueError('min_hits must be an integer of at least two')
        self.radius = radius
        self.min_hits = min_hits
        self.window_ns = int(window_s * 1e9)
        self.tracks = []
        self.next_uid = 1

    def observe(self, point, stamp_ns):
        if len(point) != 3 or not all(finite(v) for v in point) or stamp_ns <= 0:
            return False
        # Unconfirmed candidates get only one short window to collect distinct hits.
        self.tracks = [t for t in self.tracks if t['confirmed'] or
                       stamp_ns - t['first_stamp_ns'] <= self.window_ns]
        closest = None
        limit = self.radius
        for track in self.tracks:
            distance = math.hypot(point[0] - track['x'], point[1] - track['y'])
            if distance <= limit:
                closest, limit = track, distance
        if closest is None:
            self.tracks.append(dict(x=point[0], y=point[1], z=point[2], hits=1,
                                    first_stamp_ns=stamp_ns, last_stamp_ns=stamp_ns,
                                    confirmed=False))
            return False
        if stamp_ns <= closest['last_stamp_ns']:
            return False
        closest['last_stamp_ns'] = stamp_ns
        closest['hits'] += 1
        for key, value in zip(('x', 'y', 'z'), point):
            closest[key] += (value - closest[key]) / closest['hits']
        if not closest['confirmed'] and closest['hits'] >= self.min_hits:
            closest.update(confirmed=True, uid=self.next_uid)
            self.next_uid += 1
        return closest['confirmed']

    def confirmed(self):
        return [dict(t) for t in self.tracks if t['confirmed']]


def planar_yaw(quaternion):
    x, y, z, w = quaternion
    if (not all(finite(v) for v in quaternion) or abs(x) > 1e-5 or abs(y) > 1e-5 or
            abs(sum(v * v for v in quaternion) - 1) > 1e-4):
        raise ValueError('Expected a normalized planar map-origin quaternion')
    return math.atan2(2 * w * z, 1 - 2 * z * z)


def image_position(point, origin, resolution, width, height):
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    x, y = (c * dx + s * dy) / resolution, (-s * dx + c * dy) / resolution
    if not (0 <= x < width and 0 <= y < height):
        raise ValueError('Confirmed target outside the saved map')
    return x, height - y


def _trinary(value):
    if value == 255 or 20 <= value < 65:
        return 205
    if 0 <= value < 20:
        return 254
    if 65 <= value <= 100:
        return 0
    return 1  # Invalid occupancy value.


PIXELS = b''.join(struct.pack('B', _trinary(v)) for v in range(256))


def _png_chunk(kind, payload):
    crc = binascii.crc32(kind + payload) & 0xffffffff
    return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', crc)


def _svg(width, height, rows, projected, class_id):
    # Embed grayscale PNG so the browser needs neither a PGM decoder nor a sibling file.
    header = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    pixels = zlib.compress(b''.join(b'\0' + row for row in rows), 3)
    png = b'\x89PNG\r\n\x1a\n' + _png_chunk(b'IHDR', header)
    png += _png_chunk(b'IDAT', pixels) + _png_chunk(b'IEND', b'')
    pieces = [
        u'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
        u'width="1000" viewBox="0 0 {0} {1}">'.format(width, height),
        u'<title>Map and confirmed targets</title>',
        u'<image width="{0}" height="{1}" xlink:href="data:image/png;base64,{2}"/>'.format(
            width, height, base64.b64encode(png).decode('ascii'))]
    radius = max(1.0, max(width, height) / 180.0)
    for target, x, y in projected:
        label = u'#{0} {1}'.format(target['uid'], escape(class_id))
        side = -1 if x > width / 2 else 1
        pieces.append(u'<circle cx="{0:.8g}" cy="{1:.8g}" r="{2:.5g}" fill="#d9480f"/>'
                      .format(x, y, radius))
        pieces.append(u'<text x="{0:.8g}" y="{1:.8g}" text-anchor="{2}" font-size="{3:.5g}" '
                      u'fill="#982400" stroke="white" stroke-width="{4:.5g}" '
                      u'paint-order="stroke">{5}</text>'.format(
                          x + side * radius * 1.5, max(2 * radius, y - radius),
                          'end' if side < 0 else 'start', 2.5 * radius, .3 * radius, label))
    return (u'\n'.join(pieces) + u'\n</svg>\n').encode('utf-8')


def save_bundle(output, width, height, resolution, origin, data, targets,
                frame, stamp_ns, session, class_id, observations=None):
    if (width <= 0 or height <= 0 or len(data) != width * height or
            not finite(resolution) or resolution <= 0 or len(origin) != 3 or
            not all(finite(v) for v in origin) or not frame or stamp_ns <= 0):
        raise ValueError('Invalid occupancy grid or header')
    projected = [(t,) + image_position((t['x'], t['y']), origin, resolution, width, height)
                 for t in targets]
    signed = array('b', data)
    raw = signed.tobytes() if hasattr(signed, 'tobytes') else signed.tostring()
    raster = raw.translate(PIXELS)
    if b'\x01' in raster:
        raise ValueError('Invalid occupancy value (expected -1 or 0..100)')
    rows = [raster[y * width:(y + 1) * width] for y in reversed(range(height))]
    yaml = ('image: map.pgm\nresolution: {0!r}\norigin: [{1!r}, {2!r}, {3!r}]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
            .format(resolution, *origin))
    target_data = dict(frame_id=frame, map_stamp_ns=stamp_ns, map_session=session,
                       resolution_m=resolution, origin=list(origin),
                       class_id=class_id, confirmed_target_count=len(targets),
                       all_targets_found=None, observations=observations, targets=targets)
    payloads = {
        'map.pgm': ('P5\n%d %d\n255\n' % (width, height)).encode('ascii') + b''.join(rows),
        'map.yaml': yaml.encode('ascii'),
        'targets.json': (json.dumps(target_data, indent=2, allow_nan=False) + '\n').encode('ascii'),
        'annotated.svg': _svg(width, height, rows, projected, class_id)}
    parent = os.path.abspath(os.path.expanduser(output))
    try:
        os.makedirs(parent)
    except OSError as exc:
        if exc.errno != errno.EEXIST or not os.path.isdir(parent):
            raise
    prefix = time.strftime('map_%Y%m%d_%H%M%S_', time.gmtime())
    destination = os.path.join(parent, prefix + uuid.uuid4().hex)
    pending = tempfile.mkdtemp(prefix='.partial-', dir=parent)
    try:
        for name, content in payloads.items():
            with open(os.path.join(pending, name), 'wb') as stream:
                stream.write(content)
        os.rename(pending, destination)
    finally:
        if os.path.isdir(pending):
            shutil.rmtree(pending)
    return destination
