import binascii
import struct
import time


def encode_feedback(kind, payload):
    raw = bytes([1, kind, len(payload)]) + payload
    raw += struct.pack('<H', binascii.crc_hqx(raw, 0xffff))
    return b''.join(bytes([len(block) + 1]) + block for block in raw.split(b'\x00')) + b'\x00'


def drive_feedback(sequence=0, status=0, *, sample_time_us=None, wheels=(0, 0, 0, 0)):
    """wheels is (left position, right position, left speed, right speed)."""
    if sample_time_us is None:
        sample_time_us = time.monotonic_ns() // 1000
    payload = struct.pack('<IQffffIB', 1, sample_time_us, *wheels, sequence, status)
    return encode_feedback(2, payload)


def imu_feedback(*, boot_id=1, sample_time_us=None, angular=(0, 0, 0), linear=(0, 0, 0)):
    if sample_time_us is None:
        sample_time_us = time.monotonic_ns() // 1000
    return encode_feedback(5, struct.pack('<IQ6f', boot_id, sample_time_us, *angular, *linear))


def gripper_feedback(sequence=0, status=0, *, boot_id=1, sample_time_us=None, rotation_rad=0.0,
                     suction=0):
    """suction has bit N set while cup N's vacuum sensor detects a held part."""
    if sample_time_us is None:
        sample_time_us = time.monotonic_ns() // 1000
    payload = struct.pack('<IQfBIB', boot_id, sample_time_us, rotation_rad, suction, sequence,
                          status)
    return encode_feedback(7, payload)


def sync_reply(frame):
    request_id = struct.unpack('<I', frame[3:-2])[0]
    return encode_feedback(4, struct.pack('<IIQ', request_id, 1, time.monotonic_ns() // 1000))


def consume_frames(pending):
    while 0 in pending:
        end = pending.index(0)
        encoded = pending[:end]
        del pending[:end + 1]
        frame = bytearray()
        pos = 0
        while pos < len(encoded):
            code = encoded[pos]
            assert pos + code <= len(encoded)
            frame.extend(encoded[pos + 1:pos + code])
            pos += code
            if code < 255 and pos < len(encoded):
                frame.append(0)
        assert len(frame) >= 5 and len(frame) == 5 + frame[2]
        assert frame[0] == 1
        assert binascii.crc_hqx(frame[:-2], 0xffff) == int.from_bytes(frame[-2:], 'little')
        yield frame
