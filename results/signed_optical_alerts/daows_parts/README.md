# Reused frame and signature code

We use the optical frame codec and the SignedData implementation from [DAOWS, commit 72702e9](https://github.com/joy-dutta/DAOWS/tree/72702e98f9719212d022102d12145191ad12d58b), under its [MIT license](../../../LICENSE).

| File | Role here |
| --- | --- |
| [phy_i.py](phy_i.py) | Selected optical broadcast frame encoder and decoder from DAOWS. |
| [ieee1609_security.py](ieee1609_security.py) | SignedData processing with test certificates. The import points to the local excerpt. |
| [protocol.py](protocol.py) | Only the original canonical JSON formatter and credential-store fields and permission check required by the signer. |

The [reproduction guide](../../../docs/reproduction.md#run-the-signed-alert-experiment) shows where to obtain the official IEEE ASN.1 archive.
