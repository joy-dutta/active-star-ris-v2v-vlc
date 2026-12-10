"""Credential store and canonical serialization excerpt from DAOWS protocol.py."""

import json


def canonical(value: dict) -> bytes:
    return json.dumps(
        value, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False
    ).encode("ascii")



class KeyStore:
    """Pre-provisioned identities and permissions, not a simulated PKI."""

    def __init__(self):
        self.private = {}
        self.public = {}
        self.permissions = {}
        self.timings_ns = []

    def permits(self, identity, role):
        return role in self.permissions.get(identity, ())
