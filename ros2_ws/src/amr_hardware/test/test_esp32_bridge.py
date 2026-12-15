"""Unit tests for config-driven ESP32 frame parsing in amr_hardware.esp32_bridge."""

import copy
import os

import pytest
import yaml

from amr_hardware.esp32_bridge import FrameParser, FrameSchema


def _load_repo_frame_cfg():
    here = os.path.dirname(os.path.realpath(__file__))
    sensor_yaml = os.path.abspath(
        os.path.join(here, '..', '..', '..', '..', 'config', 'sensor_params.yaml')
    )
    with open(sensor_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data['sensors']['esp32_bridge']['frame']


SAMPLE_VALUES = {
    'imu.ax': 0.12,
    'imu.ay': -0.05,
    'imu.az': 9.81,
    'imu.gx': 0.01,
    'imu.gy': -0.02,
    'imu.gz': 0.25,
    'range.distance_m': 1.45,
    'encoders.left_ticks': 2048,
    'encoders.right_ticks': -512,
    'encoders.dt_ms': 20,
}


def test_binary_round_trip_with_repo_schema():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    wire = schema.encode_frame(SAMPLE_VALUES)
    frames = parser.feed(wire)

    assert len(frames) == 1
    assert parser.rx_ok == 1
    for key, expected in SAMPLE_VALUES.items():
        assert frames[0][key] == pytest.approx(expected, rel=1e-5, abs=1e-5)


def test_bad_version_and_length_rejected():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    bad_ver = bytearray(schema.encode_frame(SAMPLE_VALUES))
    bad_ver[2] = 99
    assert parser.feed(bytes(bad_ver)) == []
    assert parser.rx_bad_version == 1

    bad_len = bytearray(schema.encode_frame(SAMPLE_VALUES))
    bad_len[3] = 5
    assert parser.feed(bytes(bad_len)) == []
    assert parser.rx_bad_length == 1


def test_partial_chunks_and_garbage_resync():
    schema = FrameSchema.from_config(_load_repo_frame_cfg())
    parser = FrameParser(schema)

    valid = schema.encode_frame(SAMPLE_VALUES)
    stream = b'\x00\x13\xAA\x99garbage' + valid + b'\xFF\x01' + valid

    decoded = []
    for i in range(0, len(stream), 3):
        decoded.extend(parser.feed(stream[i : i + 3]))

    assert len(decoded) == 2
    assert parser.rx_ok == 2


def test_ascii_csv_mode():
    cfg = copy.deepcopy(_load_repo_frame_cfg())
    cfg['format'] = 'ascii_csv'
    schema = FrameSchema.from_config(cfg)
    parser = FrameParser(schema)

    wire = schema.encode_frame(SAMPLE_VALUES)
    frames = parser.feed(b'bad,line\n' + wire)
    assert len(frames) == 1
    assert parser.rx_ok == 1
    assert parser.rx_bad_length == 1
    assert frames[0]['range.distance_m'] == pytest.approx(1.45)
