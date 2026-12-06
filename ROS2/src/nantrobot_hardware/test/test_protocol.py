import struct

from _mcu import Decoder, Encoder
from simulated_wire import drive_feedback, encode_feedback, gripper_feedback, imu_feedback


def test_outgoing_frames_match_wire_format():
    encoder = Encoder(1)
    assert bytes(encoder.drive(0x12345678, 1.5, -0.25, 1)) == bytes.fromhex(
        '08 01 01 0d 78 56 34 12 01 03 c0 3f 01 06 80 be 01 fa e4 00')
    assert encoder.drive(1, 0, 0, 0xff) == encoder.drive(1, 0, 0, 1)
    assert bytes(encoder.sync(0x89abcdef)) == bytes.fromhex('0a 01 03 04 ef cd ab 89 ce fb 00')


def test_gripper_command_wire_format_and_reserved_bits():
    encoder = Encoder(1)
    # Cups 0 and 2 on, rotation enabled.
    payload = struct.pack('<IfBB', 0x12345678, -0.5, 0b101, 1)
    assert bytes(encoder.gripper(0x12345678, -0.5, 0b101, 1)) == encode_feedback(6, payload)
    assert encoder.gripper(1, 0, 0xff, 0xff) == encoder.gripper(1, 0, 0x07, 0x01)


def test_gripper_feedback_decoding_and_corrupt_frame_recovery():
    decoder = Decoder(1)
    frame = gripper_feedback(12, 0b111, boot_id=9, sample_time_us=123456, rotation_rad=-0.5,
                             suction=0b110)
    corrupt = frame[:-2] + bytes([frame[-2] ^ 1, 0])
    assert decoder.consume_gripper(corrupt + frame[:-1]) == []
    assert decoder.consume_gripper(frame[-1:]) == [
        (9, 123456, -0.5, 0b110, 12, 0b111)]


def test_drive_feedback_decoding():
    frame = drive_feedback(5, 0b11, sample_time_us=123456, wheels=(1.5, -2.5, 0.5, -0.25))
    assert Decoder(1).consume_drive(frame) == [(1, 123456, 1.5, -2.5, 0.5, -0.25, 5, 0b11)]


def test_imu_feedback_decoding():
    frame = imu_feedback(boot_id=3, sample_time_us=99, angular=(0.125, 0.25, -0.5),
                         linear=(1.0, -2.0, 9.5))
    assert Decoder(1).consume_imu(frame) == [(3, 99, 0.125, 0.25, -0.5, 1.0, -2.0, 9.5)]


def test_recovers_from_bad_checksum_and_split_reply():
    decoder = Decoder(1)
    reply = bytes.fromhex('05 01 04 10 07 01 01 02 09 01 01 05 15 cd 5b 07 01 01 01 03 6d ce 00')
    corrupt = reply[:-2] + bytes([reply[-2] ^ 1, 0])
    assert decoder.consume_replies(corrupt + reply[:-1]) == []
    assert decoder.consume_replies(reply[-1:]) == [(7, 9, 123456789)]

    # An oversized candidate stays discarded across reads until its delimiter.
    assert decoder.consume_replies(b'\x01' * 100 + reply[:-1]) == []
    malformed = bytes.fromhex('00 05 01 00')
    assert decoder.consume_replies(reply[-1:] + malformed + reply * 2) == [
        (7, 9, 123456789), (7, 9, 123456789)]
