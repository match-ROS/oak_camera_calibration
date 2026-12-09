from datetime import timedelta
import fcntl
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import cv2
import numpy as np


WORKER = Path(__file__).resolve().parents[1] / 'tools/usb_oak_stereo_calibration_worker.py'
spec = importlib.util.spec_from_file_location('stereo_worker', WORKER)
stereo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stereo)


class Frame:
    def __init__(self, sequence, stamp, intensity):
        self.sequence = sequence
        self.stamp = timedelta(milliseconds=stamp)
        self.image = np.full((800, 1280), intensity, dtype=np.uint8)

    def getTimestamp(self, offset):
        assert offset == 'start'
        return self.stamp + timedelta(seconds=20)

    def getTimestampDevice(self, offset):
        assert offset == 'start'
        return self.stamp

    def getSequenceNum(self):
        return self.sequence

    def getExposureTime(self):
        return timedelta(milliseconds=3)

    def getCvFrame(self):
        return self.image


def test_pairing_discards_older_frame_and_uses_device_timestamps():
    latest = dict(left=Frame(4, 800, 50), right=Frame(5, 1000, 150))
    assert stereo.take_pair(latest, 'start') is None
    assert latest['left'] is None and latest['right'].sequence == 5

    latest['left'] = Frame(7, 1002, 50)
    pair = stereo.take_pair(latest, 'start')
    assert tuple(frame.sequence for frame in pair) == (7, 5)
    assert list(latest.values()) == [None, None]
    assert stereo.fresh_pair(pair, timedelta(seconds=20.999), 'start')
    assert not stereo.fresh_pair(pair, timedelta(seconds=21), 'start')


def test_commands_preserve_partial_lines_and_shutdown_on_eof():
    read_fd, write_fd = os.pipe()
    try:
        os.write(write_fd, b'{"type":"capture","request_id":"')
        remainder, commands = stereo.receive_commands(read_fd, b'')
        assert not commands
        os.write(write_fd, b'test"}\n')
        leftover, commands = stereo.receive_commands(read_fd, remainder)
        assert not leftover
        assert [json.loads(line) for line in commands] == [{'type': 'capture', 'request_id': 'test'}]
    finally:
        os.close(write_fd)
        try:
            _, commands = stereo.receive_commands(read_fd, b'')
            assert [json.loads(line)['type'] for line in commands] == ['shutdown']
        finally:
            os.close(read_fd)


def test_serve_previews_but_saves_only_new_native_pair(monkeypatch):
    frames = {'left': iter([Frame(1, 800, 50), Frame(2, 1000, 60)]),
              'right': iter([Frame(1, 801, 150), Frame(2, 1001, 160)])}
    queues = {side: SimpleNamespace(tryGet=iterator.__next__) for side, iterator in frames.items()}
    requests = iter([[b'{"type":"capture","request_id":"r1"}'], [], [b'{"type":"shutdown"}']])
    monkeypatch.setattr(stereo, 'receive_commands', lambda *_: (b'', next(requests)))
    dai = SimpleNamespace(CameraExposureOffset=SimpleNamespace(START='start'),
                          Clock=SimpleNamespace(now=lambda: timedelta(seconds=20.9)))
    packet = io.BytesIO()
    stereo.serve(SimpleNamespace(isRunning=lambda: True), queues, dai, cv2, packet, 0, lambda: False,
                 dict(device_id=stereo.DEVICE_ID, native_size=[1280, 800], rectified=False))
    packet.seek(0)
    messages = []
    for line in iter(packet.readline, b''):
        header = json.loads(line)
        images = [cv2.imdecode(np.frombuffer(packet.read(header.get(side+'_bytes', 0)), dtype=np.uint8),
                              cv2.IMREAD_GRAYSCALE)
                  for side in ('left', 'right') if side+'_bytes' in header]
        messages.append((header, images))
    assert [header['type'] for header, _ in messages] == ['status', 'preview', 'capture', 'preview']
    assert messages[1][1][0].shape == (600, 960)
    header, images = messages[2]
    assert header['request_id'] == 'r1'
    assert (header['left_sequence'], header['right_sequence']) == (2, 2)
    assert header['native_size'] == [1280, 800] and header['rectified'] is False
    assert header['skew_ms'] < 5 and header['left_exposure_us'] == 3000
    for image, value in zip(images, (60, 160)):
        assert image.shape == (800, 1280)
        assert np.all(image == value)


def test_worker_uses_existing_usb_camera_lease(tmp_path):
    camera_dir = tmp_path / 'uwa-camera'
    camera_dir.mkdir()
    source = ('from pathlib import Path\n'
              f'Path.home = staticmethod(lambda: Path({str(tmp_path)!r}))\n' + WORKER.read_text())
    with (camera_dir / '.camera.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = subprocess.run([sys.executable, '-u', '-c', source], input=b'',
                                stdout=subprocess.PIPE, check=False, timeout=4)
    assert result.returncode == 1
    assert json.loads(result.stdout)['state'] == 'busy'
