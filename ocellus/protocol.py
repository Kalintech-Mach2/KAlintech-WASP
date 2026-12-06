"""Serial packets from the OCELLUS 2 firmware (firmware/ocellus/ocellus.ino).

    A5 5A | type | len (u16 LE) | payload | crc8(type, len, payload)
"""
import struct

SYNC = b"\xA5\x5A"
P_SAMPLES, P_FRAME, P_STATUS, P_SLICE_DONE, P_TEXT = 1, 2, 3, 4, 5
MODES = {0: "idle", 1: "raw", 2: "live", 3: "scan"}
LIVE_SLICE = 0xFFFF
NPIX = 128


def crc8(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(ptype, payload):
    head = bytes([ptype]) + struct.pack("<H", len(payload))
    return SYNC + head + payload + bytes([crc8(head + payload)])


def samples_payload(slice_id, pan_deg, samples):
    """samples: iterable of (angle16, centroid_q6, peak, saturated)."""
    samples = list(samples)
    out = struct.pack("<HhB", slice_id, int(round(pan_deg * 100)), len(samples))
    for a, c, p, sat in samples:
        out += struct.pack("<HHH", int(a) & 0xFFFF, int(c), min(int(p), 0x7FFF) | (0x8000 if sat else 0))
    return out


def parse(ptype, payload):
    if ptype == P_SAMPLES:
        slice_id, pan_c, n = struct.unpack_from("<HhB", payload)
        raw = struct.unpack_from("<" + "HHH" * n, payload, 5)
        return {"type": "samples", "slice": None if slice_id == LIVE_SLICE else slice_id, "pan_deg": pan_c / 100.0,
                "angle16": raw[0::3], "centroid_q6": raw[1::3],
                "peak": tuple(p & 0x7FFF for p in raw[2::3]), "saturated": tuple(bool(p & 0x8000) for p in raw[2::3])}
    if ptype == P_FRAME:
        v = struct.unpack_from("<" + "H" * (2 * NPIX + 1), payload)
        return {"type": "frame", "on": v[:NPIX], "off": v[NPIX:2 * NPIX], "angle16": v[-1]}
    if ptype == P_STATUS:
        rev, pan_c, mode, exp, sps, valid, flags = struct.unpack_from("<HhBHHBB", payload)
        return {"type": "status", "rev_s": rev / 100.0, "pan_deg": pan_c / 100.0, "mode": MODES.get(mode, mode),
                "exposure_us": exp, "samples_per_s": sps, "valid_pct": valid,
                "magnet_ok": bool(flags & 1), "homed": bool(flags & 2), "pan_moving": bool(flags & 4)}
    if ptype == P_SLICE_DONE:
        s, n = struct.unpack_from("<HH", payload)
        return {"type": "slice_done", "slice": s, "slices": n}
    if ptype == P_TEXT:
        return {"type": "text", "text": payload.decode("ascii", "replace")}
    return {"type": "unknown", "ptype": ptype, "payload": payload}


class Decoder:
    """Feed it bytes in any chunks; it hands back whole, CRC-checked packets."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < 5:
                return out
            ptype = self.buf[2]
            n = struct.unpack_from("<H", self.buf, 3)[0]
            if n > 4096:                                   # garbage that happened to look like a sync
                self.bad += 1
                del self.buf[:2]
                continue
            if len(self.buf) < 5 + n + 1:
                return out
            body = bytes(self.buf[2:5 + n])
            if crc8(body) != self.buf[5 + n]:
                self.bad += 1
                del self.buf[:2]
                continue
            out.append(parse(ptype, bytes(self.buf[5:5 + n])))
            del self.buf[:6 + n]
