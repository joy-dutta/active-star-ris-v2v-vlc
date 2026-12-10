"""Bind alert/reception identities to the DAOWS framing and signature subset."""

from functools import lru_cache
import hashlib
import math
import struct
import time

from standards_framing import StandardWire
from daows_parts import phy_i


ALERT = struct.Struct(">BII8s")
PILOT = struct.Struct(">BIIci")
CHIP_RATE = 200_000
PAYLOAD_BYTES = 256


class Wire:
    chip_rate = CHIP_RATE
    feedback_ttl_s = 1.0

    def __init__(self, cpu=None, *, schema):
        self.adapter = StandardWire(schema)
        self.cpu = self._calibrate() if cpu is None else cpu
        self.sign_seconds = self.cpu["sign_p95_s"]
        self.verify_seconds = self.cpu["verify_p95_s"]

    def data_payload(self, layout, seed, scenario, release):
        label = hashlib.blake2s(f"{layout}/{scenario}".encode(), digest_size=8).digest()
        header = ALERT.pack(1, seed, round(release * 1000), label)
        return header + hashlib.shake_256(header).digest(PAYLOAD_BYTES - len(header))

    def pilot_payload(self, episode, vehicle, when, measurement):
        return PILOT.pack(2, episode.seed, round(when * 1000), vehicle.encode(),
                          round(measurement * 1_000_000))

    def pilot_value(self, payload):
        return PILOT.unpack(payload)[-1] / 1_000_000

    @staticmethod
    def generated(payload):
        return struct.unpack_from(">I", payload, offset=5)[0] / 1000

    @lru_cache(maxsize=20000)
    def signed(self, sender, payload):
        return self.adapter.sign(sender, payload, self.generated(payload),
                                 kind="alert" if payload[0] == 1 else "pilot")

    def frame(self, secure, sequence=0):
        return phy_i.encode_frame(secure, sequence, 0)

    @lru_cache(maxsize=40000)
    def _check(self, sender, secure, payload):
        return self.adapter.is_valid(sender, secure, payload, self.generated(payload) + .15)

    def authenticates(self, sender, secure, payload, when=None):
        if when is not None:
            age = when - self.generated(payload)
            ceiling = .15 if payload[0] == 1 else self.feedback_ttl_s
            if not -1e-9 <= age <= ceiling + 1e-9:
                return False
        return self._check(sender, secure, payload)

    def _calibrate(self):
        sign = []
        verify = []
        frame_sizes = set()
        pilot_sizes = set()
        signed_sizes = set()
        for index in range(82):
            t = 4.5 + index / 100
            alert = self.data_payload("calibration", 0, "straight", t)
            report = PILOT.pack(2, 0, round(t * 1000), b"r", index)
            pair = (("tx", alert, "alert"), ("r", report, "pilot"))
            for sender, payload, kind in pair:
                a = time.perf_counter_ns()
                packet = self.adapter.sign(sender, payload, t, kind=kind)
                b = time.perf_counter_ns()
                ok = self.adapter.is_valid(sender, packet, payload, t + .01)
                c = time.perf_counter_ns()
                assert ok
                if index >= 2:
                    sign.append((b - a) / 1e9)
                    verify.append((c - b) / 1e9)
                if kind == "alert":
                    signed_sizes.add(len(packet))
                    frame_sizes.add(len(self.frame(packet)))
                else:
                    pilot_sizes.add(len(packet))
        assert not self.adapter.is_valid("t", packet, payload, t + .01)
        tampered = packet[:-1] + bytes([packet[-1] ^ 1])
        assert not self.adapter.is_valid("r", tampered, payload, t + .01)
        assert not self.authenticates("r", packet, payload, t + self.feedback_ttl_s + .01)

        def ceil_percentile(samples, p):
            observed = sorted(samples)[math.ceil(p * len(samples)) - 1]
            return math.ceil(observed * 1e6) / 1e6

        return dict(timing_samples=len(sign), sign_p95_s=ceil_percentile(sign, .95),
                    verify_p95_s=ceil_percentile(verify, .95), data_application_bytes=PAYLOAD_BYTES,
                    signed_alert_bytes=sorted(signed_sizes), signed_pilot_bytes=sorted(pilot_sizes),
                    frame_chips=sorted(frame_sizes), alert_optical_airtime_s=[n / CHIP_RATE for n in sorted(frame_sizes)],
                    tests=["wrong sender rejected", "tampered signature rejected", "expired pilot rejected"])

    def metadata(self):
        return self.cpu
