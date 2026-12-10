"""Use DAOWS's IEEE 1609.2-2022 SignedData subset for the local STAR-RIS replay.

DAOWS source revision: 72702e98f9719212d022102d12145191ad12d58b. Its exact
codec and its security adapter are in daows_parts under the DAOWS MIT license.
The adapter uses a local relative import of the required protocol.py excerpt.
The official IEEE ASN.1 schemas are read from a separately downloaded ZIP and
checked against the hash enforced by the original DAOWS adapter.
"""

import base64
import math
from pathlib import Path

from cryptography.exceptions import InvalidSignature

from daows_parts.ieee1609_security import Ieee1609KeyStore


MESSAGE_TYPE = {
    ("tx", "alert"): "response",
    ("tx", "pilot"): "optical_probe",
    ("r", "pilot"): "witness_report",
    ("t", "pilot"): "witness_report",
}
ROLE = {"tx": "requester", "r": "witness", "t": "witness"}


def simulation_us(time_s):
    if not math.isfinite(time_s) or time_s < 0:
        raise ValueError("Expected a finite nonnegative simulation time")
    return round(time_s * 1_000_000)


def b64(payload):
    if not isinstance(payload, bytes) or not payload:
        raise ValueError("Expected nonempty application bytes")
    return base64.b64encode(payload).decode("ascii")


class StandardWire:
    """Provision three test signers and a verification-only credential store."""

    def __init__(self, archive):
        archive = Path(archive)
        self.sender_keys = Ieee1609KeyStore(archive)
        self.receiver_keys = Ieee1609KeyStore(archive, trust_anchor=self.sender_keys.ca_bytes)
        for identity, role in ROLE.items():
            self.sender_keys.add(identity, {role})
            self.receiver_keys.provision(self.sender_keys.certificates[identity][0])

    def sign(self, sender, payload, time_s, kind="alert"):
        message_type = MESSAGE_TYPE.get((sender, kind))
        if message_type is None:
            raise ValueError("Signer is not assigned this message type")
        self.sender_keys.set_time(simulation_us(time_s))
        return self.sender_keys.sign(sender, {"type": message_type, "payload": b64(payload)})

    def is_valid(self, sender, envelope, expected_payload, time_s):
        if sender not in ROLE:
            return False
        try:
            self.receiver_keys.set_time(simulation_us(time_s))
            identity, body = self.receiver_keys.verify(envelope, role=ROLE[sender])
            valid_types = {value for (node, _), value in MESSAGE_TYPE.items() if node == sender}
            return (identity == sender and set(body) == {"type", "payload"}
                    and body["type"] in valid_types and body["payload"] == b64(expected_payload))
        except (InvalidSignature, ValueError, TypeError, KeyError):
            return False
