"""Serial packets from the HUMM firmware (firmware/humm/humm.ino). Same wire format as OCELLUS:

    A5 5A | type | len (u16 LE) | payload | crc8(type, len, payload)      crc8 poly 0x07
"""
import struct

import numpy as np

SYNC = b"\xA5\x5A"
P_CSI, P_STATUS, P_TEXT = 1, 3, 5


def crc8(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(ptype, payload):
    head = bytes([ptype]) + struct.pack("<H", len(payload))
    return SYNC + head + payload + bytes([crc8(head + payload)])


def csi_payload(ts_us, rssi, noise, iq_int8):
    iq = np.asarray(iq_int8, dtype=np.int8)
    return struct.pack("<IbbB", ts_us & 0xFFFFFFFF, int(rssi), int(noise), len(iq)) + iq.tobytes()


def status_payload(csi_rate, ping_ok, rssi, channel, connected):
    return struct.pack("<HHbBB", csi_rate, ping_ok, int(rssi), channel, 1 if connected else 0)


def parse(ptype, payload):
    if ptype == P_CSI:
        ts, rssi, noise, n = struct.unpack_from("<IbbB", payload)
        iq = np.frombuffer(payload, dtype=np.int8, count=n, offset=7)
        return {"type": "csi", "ts_us": ts, "rssi": rssi, "noise": noise, "iq": iq}
    if ptype == P_STATUS:
        rate, ok, rssi, ch, conn = struct.unpack_from("<HHbBB", payload)
        return {"type": "status", "csi_rate": rate, "ping_ok": ok, "rssi": rssi, "channel": ch, "connected": bool(conn)}
    if ptype == P_TEXT:
        return {"type": "text", "text": payload.decode("ascii", "replace")}
    return {"type": "unknown", "ptype": ptype}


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
            n = struct.unpack_from("<H", self.buf, 3)[0]
            if n > 1024:
                self.bad += 1
                del self.buf[:2]
                continue
            if len(self.buf) < 6 + n:
                return out
            body = bytes(self.buf[2:5 + n])
            if crc8(body) != self.buf[5 + n]:
                self.bad += 1
                del self.buf[:2]
                continue
            out.append(parse(self.buf[2], bytes(self.buf[5:5 + n])))
            del self.buf[:6 + n]
