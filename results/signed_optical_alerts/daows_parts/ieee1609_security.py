"""IEEE 1609.2-2022 SignedData for an isolated DAOWS test deployment.

One pre-provisioned test CA issues explicit NIST P-256 certificates. The
application uses IEEE's testing PSID, cached certificates and a local SSP.
The supported profile carries application JSON as the opaque signed payload.
"""

from datetime import datetime, timezone
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import time
from zipfile import ZipFile

from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec, utils

from .protocol import KeyStore, canonical


ARCHIVE_SHA256 = "8af5b5b6ddb2c8c868880c2f4c8731fc0f684ecae13fa131e3ba401cc45d7e8f"
TEST_PSID = 0x7F
ROLE_BITS = {"rsu": 1, "requester": 2, "witness": 4}
MESSAGE_ROLES = {
    "request": "requester",
    "direct_response": "requester",
    "response": "requester",
    "direct_challenge": "rsu",
    "grant": "rsu",
    "decision": "rsu",
    "optical_receipt": "witness",
    "witness_report": "witness",
    "recovery_context": "rsu",
    "optical_probe": "requester",
    "discovery_feedback": "witness",
    "candidate_bundle": "requester",
}
# Time64 counts TAI microseconds from 2004-01-01 UTC. Five leap seconds elapsed
# from that epoch to the fixed date used for these simulated exchanges.
TEST_EPOCH_S = (
    int(
        (
            datetime(2026, 11, 5, tzinfo=timezone.utc) - datetime(2004, 1, 1, tzinfo=timezone.utc)
        ).total_seconds()
    )
    + 5
)
VALID_HOURS = 2
SIGNATURE_TYPE = "ecdsaNistP256Signature"


def sha256(data):
    return hashlib.sha256(data).digest()


@lru_cache(maxsize=2)
def ieee_schema(archive: Path):
    import asn1tools

    if sha256(archive.read_bytes()).hex() != ARCHIVE_SHA256:
        raise ValueError("Unexpected IEEE 1609.2-2022 source archive")
    with ZipFile(archive) as files:
        schema = "\n".join(
            files.read(f"1609.2 Downloads/{name}.asn").decode("latin-1")
            for name in ("Ieee1609Dot2", "Ieee1609Dot2BaseTypes", "EtsiTs103097ExtensionModule")
        )
    modules = asn1tools.parse_string(schema)
    # The compiler lacks information object set resolution. These two aliases
    # are reached only by extensions excluded from this profile. The supported
    # security messages use the original root schema and no open-type fields.
    modules["Ieee1609Dot2BaseTypes"]["types"]["OpenType"] = {"type": "OCTET STRING"}
    extension = "IEEE1609DOT2-HEADERINFO-CONTRIBUTED-EXTENSION.&Extn"
    modules["Ieee1609Dot2"]["types"][extension] = {"type": "OCTET STRING"}
    # asn1tools expands the named default to one bit. Preserve the schema's
    # eight-bit EndEntityType size when it materializes the omitted default.
    for field in modules["Ieee1609Dot2"]["types"]["PsidGroupPermissions"]["members"]:
        if field["name"] == "eeType":
            field["default"] = (b"\x80", 8)
    return asn1tools.compile_dict(modules, codec="oer")


def signed_input(tbs, issuer_bytes):
    # ECDSA(SHA-256) hashes this concatenation once more, as specified for
    # certificate-bound signatures. rSig is transmitted in canonical x-only form.
    return sha256(tbs) + sha256(issuer_bytes)


def make_signature(key, tbs, issuer_bytes):
    r, s = utils.decode_dss_signature(
        key.sign(signed_input(tbs, issuer_bytes), ec.ECDSA(hashes.SHA256()))
    )
    return SIGNATURE_TYPE, {
        "rSig": ("x-only", r.to_bytes(32, "big")),
        "sSig": s.to_bytes(32, "big"),
    }


def check_signature(key, signature, tbs, issuer_bytes):
    kind, values = signature
    form, r = values["rSig"]
    if kind != SIGNATURE_TYPE or form != "x-only":
        raise ValueError("Unsupported or noncanonical P-256 signature")
    der = utils.encode_dss_signature(
        int.from_bytes(r, "big"), int.from_bytes(values["sSig"], "big")
    )
    key.verify(der, signed_input(tbs, issuer_bytes), ec.ECDSA(hashes.SHA256()))


def key_indicator(key):
    point = key.public_bytes(
        serialization.Encoding.X962, serialization.PublicFormat.CompressedPoint
    )
    return "verificationKey", ("ecdsaNistP256", (f"compressed-y-{point[0] - 2}", point[1:]))


def extract_key(tbs):
    indicator, (curve, (form, x)) = tbs["verifyKeyIndicator"]
    if (
        indicator != "verificationKey"
        or curve != "ecdsaNistP256"
        or form not in {"compressed-y-0", "compressed-y-1"}
    ):
        raise ValueError("Unsupported certificate public key")
    return ec.EllipticCurvePublicKey.from_encoded_point(
        ec.SECP256R1(), bytes([2 + int(form[-1])]) + x
    )


class Ieee1609KeyStore(KeyStore):
    """Credential cache with a pinned test CA and explicit role enforcement."""

    def __init__(self, archive, trust_anchor=None):
        super().__init__()
        self.schema = ieee_schema(Path(archive).resolve())
        self.now_us = TEST_EPOCH_S * 1_000_000
        self.certificates = {}
        self.signers = {}
        self.ca_private = None
        if trust_anchor is None:
            self.ca_private = ec.generate_private_key(ec.SECP256R1())
            permissions = {
                "subjectPermissions": ("explicit", [{"psid": TEST_PSID, "sspRange": ("all", None)}])
            }
            trust_anchor = self._issue(
                "DAOWS test CA",
                self.ca_private.public_key(),
                {"certIssuePermissions": [permissions]},
                b"",
            )
        self.ca_bytes = trust_anchor
        ca = self._decode("CertificateBase", trust_anchor)
        if ca["issuer"] != ("self", "sha256") or ca["type"] != "explicit" or ca["version"] != 3:
            raise ValueError("Invalid test trust anchor")
        self.ca_tbs = ca["toBeSigned"]
        self.ca_public = extract_key(self.ca_tbs)
        self.ca_digest = sha256(trust_anchor)[-8:]
        permissions = self.ca_tbs.get("certIssuePermissions", [])
        if permissions != [
            {
                "subjectPermissions": (
                    "explicit",
                    [{"psid": TEST_PSID, "sspRange": ("all", None)}],
                ),
                "minChainLength": 1,
                "chainLengthRange": 0,
                "eeType": (b"\x80", 8),
            }
        ]:
            raise ValueError("Unexpected test CA issue permissions")
        check_signature(
            self.ca_public, ca["signature"], self._encode("ToBeSignedCertificate", self.ca_tbs), b""
        )

    def _encode(self, kind, value):
        return self.schema.encode(kind, value, check_constraints=True)

    def _decode(self, kind, data):
        from asn1tools import DecodeError, EncodeError
        from asn1tools.codecs import ConstraintsError

        try:
            value = self.schema.decode(kind, data, check_constraints=True)
            if self._encode(kind, value) != data:
                raise ValueError("Unexpected extension, trailing bytes or noncanonical encoding")
            return value
        except (DecodeError, EncodeError, ConstraintsError, IndexError, TypeError) as exc:
            raise ValueError("Malformed IEEE 1609.2 OER input") from exc

    def _issue(self, identity, public, permissions, issuer_bytes):
        tbs = {
            "id": ("name", identity),
            "cracaId": sha256(issuer_bytes)[-3:] if issuer_bytes else bytes(3),
            "crlSeries": 0,
            "validityPeriod": {"start": TEST_EPOCH_S, "duration": ("hours", VALID_HOURS)},
            "verifyKeyIndicator": key_indicator(public),
            **permissions,
        }
        issuer = (
            ("sha256AndDigest", sha256(issuer_bytes)[-8:]) if issuer_bytes else ("self", "sha256")
        )
        signature = make_signature(
            self.ca_private, self._encode("ToBeSignedCertificate", tbs), issuer_bytes
        )
        return self._encode(
            "CertificateBase",
            {
                "version": 3,
                "type": "explicit",
                "issuer": issuer,
                "toBeSigned": tbs,
                "signature": signature,
            },
        )

    def set_time(self, elapsed_us):
        self.now_us = TEST_EPOCH_S * 1_000_000 + elapsed_us

    @staticmethod
    def _validity(tbs):
        period = tbs["validityPeriod"]
        unit, length = period["duration"]
        if unit != "hours" or length <= 0:
            raise ValueError("Unexpected duration in test certificate")
        start = period["start"] * 1_000_000
        return start, start + length * 3_600_000_000

    def provision(self, encoded):
        cert = self._decode("CertificateBase", encoded)
        tbs = cert["toBeSigned"]
        if (
            cert["version"] != 3
            or cert["type"] != "explicit"
            or cert["issuer"] != ("sha256AndDigest", self.ca_digest)
            or set(tbs)
            != {
                "id",
                "cracaId",
                "crlSeries",
                "validityPeriod",
                "verifyKeyIndicator",
                "appPermissions",
            }
            or tbs["cracaId"] != self.ca_digest[-3:]
            or tbs["crlSeries"] != 0
        ):
            raise ValueError("Certificate falls outside the test issuance profile")
        form, identity = tbs["id"]
        if form != "name" or identity in self.public:
            raise ValueError("Invalid or repeated test certificate identity")
        permissions = tbs["appPermissions"]
        if len(permissions) != 1 or permissions[0]["psid"] != TEST_PSID:
            raise ValueError("Invalid test certificate PSID")
        kind, bits = permissions[0]["ssp"]
        if kind != "opaque" or len(bits) != 1 or not 0 < bits[0] <= 7:
            raise ValueError("Unknown DAOWS SSP")
        start, end = self._validity(tbs)
        ca_start, ca_end = self._validity(self.ca_tbs)
        if not ca_start <= start <= self.now_us < end <= ca_end:
            raise ValueError("Certificate validity exceeds issuance policy or simulation time")
        check_signature(
            self.ca_public,
            cert["signature"],
            self._encode("ToBeSignedCertificate", tbs),
            self.ca_bytes,
        )
        cert_digest = sha256(encoded)[-8:]
        if cert_digest in self.signers:
            raise ValueError("Certificate digest collision")
        self.public[identity] = extract_key(tbs)
        self.permissions[identity] = frozenset(
            role for role, bit in ROLE_BITS.items() if bits[0] & bit
        )
        self.certificates[identity] = (encoded, cert_digest, start, end)
        self.signers[cert_digest] = identity

    def add(self, identity, roles):
        if self.ca_private is None:
            raise ValueError("Verifier cannot issue certificates")
        private = ec.generate_private_key(ec.SECP256R1())
        bits = sum(ROLE_BITS[role] for role in set(roles))
        permission = {"appPermissions": [{"psid": TEST_PSID, "ssp": ("opaque", bytes([bits]))}]}
        self.provision(self._issue(identity, private.public_key(), permission, self.ca_bytes))
        self.private[identity] = private

    def save_credentials(self, path):
        path.write_text(
            json.dumps(
                {
                    "profile": "IEEE1609.2-2022 DAOWS cached test certificates",
                    "schema_sha256": ARCHIVE_SHA256,
                    "testing_psid": TEST_PSID,
                    "trust_anchor_coer": self.ca_bytes.hex(),
                    "certificates_coer": {
                        i: entry[0].hex() for i, entry in self.certificates.items()
                    },
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )

    def sign(self, identity, body):
        started = time.perf_counter_ns()
        role = MESSAGE_ROLES[body["type"]]
        encoded, cert_digest, start, end = self.certificates[identity]
        if not self.permits(identity, role) or not start <= self.now_us < end:
            raise ValueError("Signer lacks permission or current certificate")
        tbs = {
            "payload": {
                "data": {"protocolVersion": 3, "content": ("unsecuredData", canonical(body))}
            },
            "headerInfo": {"psid": TEST_PSID, "generationTime": self.now_us},
        }
        signature = make_signature(
            self.private[identity], self._encode("ToBeSignedData", tbs), encoded
        )
        packet = self._encode(
            "Ieee1609Dot2Data",
            {
                "protocolVersion": 3,
                "content": (
                    "signedData",
                    {
                        "hashId": "sha256",
                        "tbsData": tbs,
                        "signer": ("digest", cert_digest),
                        "signature": signature,
                    },
                ),
            },
        )
        self.timings_ns.append(("sign", identity, time.perf_counter_ns() - started, len(packet)))
        return packet

    def verify(self, packet, role=None):
        started = time.perf_counter_ns()
        value = self._decode("Ieee1609Dot2Data", packet)
        kind, signed = value["content"]
        if value["protocolVersion"] != 3 or kind != "signedData" or signed["hashId"] != "sha256":
            raise ValueError("Unexpected security envelope")
        form, cert_digest = signed["signer"]
        if form != "digest" or cert_digest not in self.signers:
            raise ValueError("Missing pre-provisioned signing certificate")
        identity = self.signers[cert_digest]
        tbs = signed["tbsData"]
        header = tbs["headerInfo"]
        encoded, _, start, end = self.certificates[identity]
        if (
            set(header) != {"psid", "generationTime"}
            or header["psid"] != TEST_PSID
            or not start <= header["generationTime"] <= self.now_us < end
        ):
            raise ValueError("Invalid PSID, generation time or certificate validity")
        if set(tbs["payload"]) != {"data"}:
            raise ValueError("Unexpected signed payload fields")
        payload = tbs["payload"]["data"]
        if payload["protocolVersion"] != 3 or payload["content"][0] != "unsecuredData":
            raise ValueError("Unexpected application data envelope")
        raw = payload["content"][1]
        body = json.loads(raw)
        if not isinstance(body, dict) or canonical(body) != raw:
            raise ValueError("Unexpected application data representation")
        required_role = MESSAGE_ROLES.get(body.get("type"))
        if (
            required_role is None
            or not self.permits(identity, required_role)
            or (role and role != required_role)
        ):
            raise ValueError("Application permission denied")
        check_signature(
            self.public[identity], signed["signature"], self._encode("ToBeSignedData", tbs), encoded
        )
        self.timings_ns.append(("verify", identity, time.perf_counter_ns() - started, len(packet)))
        return identity, body


def load_public_credentials(archive, path):
    saved = json.loads(path.read_text(encoding="utf-8"))
    keys = Ieee1609KeyStore(archive, trust_anchor=bytes.fromhex(saved["trust_anchor_coer"]))
    for identity, raw in saved["certificates_coer"].items():
        keys.provision(bytes.fromhex(raw))
        if identity not in keys.public:
            raise ValueError("Saved certificate name disagrees with its identity")
    return keys
