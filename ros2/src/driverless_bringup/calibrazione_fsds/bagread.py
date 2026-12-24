"""Lettore minimo di bag ROS 2 in formato MCAP non compresso, con decodifica CDR dei messaggi usati
nella calibrazione (Imu, NavSatFix, TwistWithCovarianceStamped, Odometry). Nessuna dipendenza ROS."""
import struct
import numpy as np


class Cdr:
    def __init__(self, b):
        self.b = b
        self.o = 4  # dopo l'header di incapsulamento CDR

    def _al(self, n):
        r = (self.o - 4) % n
        if r:
            self.o += n - r

    def u8(self):
        v = self.b[self.o]; self.o += 1; return v

    def i8(self):
        v = struct.unpack_from('<b', self.b, self.o)[0]; self.o += 1; return v

    def u16(self):
        self._al(2); v = struct.unpack_from('<H', self.b, self.o)[0]; self.o += 2; return v

    def i32(self):
        self._al(4); v = struct.unpack_from('<i', self.b, self.o)[0]; self.o += 4; return v

    def u32(self):
        self._al(4); v = struct.unpack_from('<I', self.b, self.o)[0]; self.o += 4; return v

    def f64(self, n=1):
        self._al(8); v = struct.unpack_from(f'<{n}d', self.b, self.o); self.o += 8 * n
        return v if n > 1 else v[0]

    def string(self):
        n = self.u32(); s = self.b[self.o:self.o + n - 1].decode(errors='replace'); self.o += n; return s

    def header(self):
        sec = self.i32(); nsec = self.u32(); frame = self.string()
        return sec + nsec * 1e-9, frame


def read_mcap(path):
    """Restituisce {topic: [(log_time_s, data_bytes), ...]}"""
    d = open(path, 'rb').read()
    assert d[:8] == b'\x89MCAP0\r\n'
    channels, out = {}, {}

    def records(buf, i, end):
        while i < end:
            op = buf[i]; ln = struct.unpack_from('<Q', buf, i + 1)[0]
            yield op, i + 9, ln
            i += 9 + ln

    def handle(buf, op, c, ln):
        if op == 4:  # Channel
            cid, sid = struct.unpack_from('<HH', buf, c); p = c + 4
            tl = struct.unpack_from('<I', buf, p)[0]; topic = buf[p + 4:p + 4 + tl].decode()
            channels[cid] = topic
        elif op == 5:  # Message
            cid, seq, lt, pt = struct.unpack_from('<HIQQ', buf, c)
            data = buf[c + 22:c + ln]
            out.setdefault(channels.get(cid, cid), []).append((lt * 1e-9, data))
        elif op == 6:  # Chunk
            p = c + 8 + 8 + 8 + 4
            sl = struct.unpack_from('<I', buf, p)[0]; comp = buf[p + 4:p + 4 + sl]; p += 4 + sl
            assert comp == b'', f'chunk compresso ({comp}): non supportato'
            rl = struct.unpack_from('<Q', buf, p)[0]; p += 8
            for op2, c2, ln2 in records(buf, p, p + rl):
                handle(buf, op2, c2, ln2)

    for op, c, ln in records(d, 8, len(d) - 8):
        if op == 2:  # Footer
            break
        handle(d, op, c, ln)
    return out


def parse_imu(b):
    r = Cdr(b); t, _ = r.header()
    q = r.f64(4); r.f64(9); w = r.f64(3); r.f64(9); a = r.f64(3)
    return t, q, w, a


def parse_navsat(b):
    r = Cdr(b); t, _ = r.header()
    r.i8(); r.u16()
    lat, lon, alt = r.f64(), r.f64(), r.f64()
    return t, lat, lon, alt


def parse_twist_cov_stamped(b):
    r = Cdr(b); t, _ = r.header()
    lin = r.f64(3); ang = r.f64(3)
    return t, lin, ang


def parse_odom(b):
    r = Cdr(b); t, frame = r.header(); child = r.string()
    pos = r.f64(3); q = r.f64(4); r.f64(36); lin = r.f64(3); ang = r.f64(3)
    return t, pos, q, lin, ang


def yaw(q):
    x, y, z, w = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def load(path):
    raw = read_mcap(path)
    res = {}
    res['imu'] = np.array([(lt, *[v for v in (lambda p: (p[0], *p[2], *p[3]))(parse_imu(b))])
                           for lt, b in raw.get('/fsds/imu', [])])  # log, stamp, wx,wy,wz, ax,ay,az
    res['gps'] = np.array([(lt, *parse_navsat(b)) for lt, b in raw.get('/fsds/gps', [])])  # log, stamp, lat, lon, alt
    res['gss'] = np.array([(lt, (p := parse_twist_cov_stamped(b))[0], *p[1], *p[2])
                           for lt, b in raw.get('/fsds/gss', [])])  # log, stamp, vx,vy,vz, wx,wy,wz
    od = []
    for lt, b in raw.get('/fsds/testing_only/odom', []):
        t, pos, q, lin, ang = parse_odom(b)
        od.append((lt, t, pos[0], pos[1], yaw(q), lin[0], lin[1], ang[2]))
    res['odom'] = np.array(od)  # log, stamp, x, y, yaw, vx, vy, wz
    return res
