"""Bounded IEEE 802.15.7-2018 PHY I OOK broadcast frame model.

MCS 4 data and MCS 0 header, single frames, fixed band, no dimming extension
or link-layer acknowledgement. Clause 5.2, 8.6, 10, and Annex C.
"""
from functools import lru_cache

import numpy as np


CLOCK = 200_000
CHIP_S = 1 / CLOCK
TDP = bytes(int(bit) for bit in "010000110100101")
PREAMBLE = bytes((1, 0)) * 32 + (TDP + bytes(1 - b for b in TDP)) * 2
FRAME_CONTROL = (0x5041).to_bytes(2, "little")
HEADER_CHIPS = 944
GF_EXP = [1]
for _ in range(14):
    _value = GF_EXP[-1] << 1
    GF_EXP.append(_value ^ 0x13 if _value & 16 else _value)
GF_LOG = {v: i for i, v in enumerate(GF_EXP)}
RS_GENERATOR = [1] + [GF_EXP[i] for i in (14, 2, 4, 2, 13, 5, 11, 6)]


def _mul(left, right):
    return GF_EXP[(GF_LOG[left] + GF_LOG[right]) % 15] if left and right else 0


def _evaluate(coefficients, point):
    value = 0
    for coefficient in coefficients:
        value = _mul(value, point) ^ coefficient
    return value


RS_ROOTS = tuple(i for i, a in enumerate(GF_EXP) if _evaluate(RS_GENERATOR, a) == 0)


def _crc(data):
    register = 0xFFFF
    for octet in data:
        register ^= octet
        for _ in range(8):
            register = (register >> 1) ^ (0x8408 if register & 1 else 0)
    return register.to_bytes(2, "little")


def _rs_encode(symbols):
    rest = list(symbols) + [0] * 8
    for i in range(len(symbols)):
        coefficient = rest[i]
        for j, generator in enumerate(RS_GENERATOR):
            rest[i + j] ^= _mul(coefficient, generator)
    return list(symbols) + rest[-8:]


def _rs_decode(symbols):
    """Correct at most four GF(16) symbols via locator and magnitude solving."""
    syndromes = [_evaluate(symbols, GF_EXP[root]) for root in RS_ROOTS]
    if not any(syndromes):
        return symbols[:-8]
    locator, previous = [1] + [0] * 8, [1] + [0] * 8
    degree, shift, last = 0, 1, 1
    for i in range(8):
        delta = syndromes[i]
        for j in range(1, degree + 1):
            delta ^= _mul(locator[j], syndromes[i - j])
        if not delta:
            shift += 1
            continue
        saved = locator.copy()
        scale = _mul(delta, GF_EXP[-GF_LOG[last] % 15])
        for j in range(9 - shift):
            locator[j + shift] ^= _mul(scale, previous[j])
        if 2 * degree <= i:
            degree, previous, last, shift = i + 1 - degree, saved, delta, 1
        else:
            shift += 1
    if not 1 <= degree <= 4:
        raise ValueError("Uncorrectable RS header")
    positions = [
        i for i in range(len(symbols))
        if _evaluate(reversed(locator[:degree + 1]), GF_EXP[(i + 1 - len(symbols)) % 15]) == 0
    ]
    if len(positions) != degree:
        raise ValueError("Invalid RS error locations")
    matrix = [
        [GF_EXP[((len(symbols) - 1 - p) * root) % 15] for p in positions] + [syndrome]
        for root, syndrome in zip(RS_ROOTS[:degree], syndromes)
    ]
    for col in range(degree):
        pivot = next((i for i in range(col, degree) if matrix[i][col]), None)
        if pivot is None:
            raise ValueError("Singular RS magnitude system")
        matrix[col], matrix[pivot] = matrix[pivot], matrix[col]
        inverse = GF_EXP[-GF_LOG[matrix[col][col]] % 15]
        matrix[col] = [_mul(v, inverse) for v in matrix[col]]
        for row in range(degree):
            if row != col:
                scale = matrix[row][col]
                matrix[row] = [v ^ _mul(scale, m) for v, m in zip(matrix[row], matrix[col])]
    corrected = list(symbols)
    for position, row in zip(positions, matrix):
        corrected[position] ^= row[-1]
    if any(_evaluate(corrected, GF_EXP[root]) for root in RS_ROOTS):
        raise ValueError("RS syndrome remains nonzero")
    return corrected[:-8]


def _bits(data):
    return np.unpackbits(np.frombuffer(data, dtype=np.uint8), bitorder="little")


def _manchester(bits):
    chips = np.empty(2 * len(bits), dtype=np.uint8)
    chips[::2], chips[1::2] = bits, 1 - bits
    return chips.tobytes()


# For the 48-bit header the RS codewords have 15 and 13 symbols. Interleave
# columns and omit the last two padding slots in the shortened second word.
INTERLEAVE = [i for column in range(15) for i in (column, 15 + column) if i < 28]
REG = np.arange(128)
OUTPUTS = np.array([[(x & tap).bit_count() % 2 for tap in (0o133, 0o171)] for x in range(128)])
# Figure 146 places the present bit at the most significant tap.
PREV = (REG[:64, None] * 2 + np.array([0, 1])) & 63
IN_REG = PREV | ((REG[:64, None] >> 5) << 6)
EXPECTED = np.repeat(OUTPUTS[IN_REG], 2, axis=2)


@lru_cache(maxsize=2048)
def encode_header(length, band):
    # Header table has 32 information bits, followed by the 16-bit HCS.
    phr = ((band << 1) | (4 << 4) | (length << 10)).to_bytes(4, "little")
    data = phr + _crc(phr)
    symbols = [nibble for octet in data for nibble in (octet & 15, octet >> 4)]
    blocks = _rs_encode(symbols[:7]) + _rs_encode(symbols[7:])
    state, encoded = 0, []
    for bit in [((blocks[i] >> j) & 1) for i in INTERLEAVE for j in range(4)] + [0] * 6:
        reg = state | (bit << 6)
        a, b = OUTPUTS[reg]
        encoded.extend((a, a, b, b))
        state = reg >> 1
    return _manchester(np.array(encoded, dtype=np.uint8))


def decode_header(observed):
    # 2 is a Manchester erasure. Rate 1/4 repetition and the terminated trellis
    # are decoded jointly before reversing the RS interleaver.
    if len(observed) != HEADER_CHIPS // 2:
        raise ValueError("Wrong coded header length")
    steps = np.asarray(observed).reshape(-1, 4)
    scores = np.full(64, 1_000_000)
    scores[0] = 0
    pointers = []
    for symbol in steps:
        mismatch = ((EXPECTED != symbol) & (symbol != 2)).sum(axis=2)
        candidates = scores[PREV] + mismatch
        branch = candidates.argmin(axis=1)
        scores = candidates[REG[:64], branch]
        pointers.append(PREV[REG[:64], branch])
    state, bits = 0, []
    for pointer in reversed(pointers):
        bits.append(state >> 5)
        state = int(pointer[state])
    bits.reverse()
    if state or any(bits[-6:]):
        raise ValueError("Invalid convolutional termination")
    symbols = [0] * 28
    for offset, i in enumerate(INTERLEAVE):
        symbols[i] = sum(bits[4 * offset + j] << j for j in range(4))
    data = _rs_decode(symbols[:15]) + _rs_decode(symbols[15:])
    raw = bytes(data[i] | (data[i + 1] << 4) for i in range(0, len(data), 2))
    if _crc(raw[:4]) != raw[4:]:
        raise ValueError("Bad PHY header check sequence")
    value = int.from_bytes(raw[:4], "little")
    if value & 1 or (value >> 4) & 63 != 4 or value >> 26:
        raise ValueError("Unsupported PHY header")
    return (value >> 10) & 0xFFFF, (value >> 1) & 7


def encode_frame(payload, sequence, band):
    if not 1 <= len(payload) <= 1018 or not 0 <= band <= 7:
        raise ValueError("Unsupported PHY I payload length or band")
    mac = FRAME_CONTROL + bytes([sequence % 256]) + payload
    psdu = mac + _crc(mac)
    return PREAMBLE + encode_header(len(psdu), band) + _manchester(_bits(psdu))


def decode_frame(chips, band):
    if not chips.startswith(PREAMBLE) or len(chips) < len(PREAMBLE) + HEADER_CHIPS:
        raise ValueError("Missing broadcast preamble")
    array = np.frombuffer(chips[len(PREAMBLE):], dtype=np.uint8)
    if len(array) % 2 or np.any(array > 1):
        raise ValueError("Invalid optical chips")
    pairs = array.reshape(-1, 2)
    bits = np.where(pairs[:, 0] != pairs[:, 1], pairs[:, 0], 2)
    count, decoded_band = decode_header(bits[:HEADER_CHIPS // 2])
    payload = bits[HEADER_CHIPS // 2:]
    if decoded_band != band or count * 8 != len(payload) or not 6 <= count <= 1023:
        raise ValueError("Wrong optical band or PSDU length")
    if np.any(payload == 2):
        raise ValueError("Manchester payload erasure")
    mac = np.packbits(payload.astype(np.uint8), bitorder="little").tobytes()
    if mac[:2] != FRAME_CONTROL or _crc(mac[:-2]) != mac[-2:]:
        raise ValueError("Bad optical MAC frame")
    return mac[2], mac[3:-2]


def psdu_size(chips):
    return (len(chips) - len(PREAMBLE) - HEADER_CHIPS) // 16


def duration_s(payload_bytes):
    if not 1 <= payload_bytes <= 1018:
        raise ValueError("Unsupported PHY I payload length")
    return (len(PREAMBLE) + HEADER_CHIPS + 16 * (payload_bytes + 5)) / CLOCK
