from datetime import timedelta
import fcntl
import io
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock, call

import numpy as np
import pytest


WORKER = Path(__file__).resolve().parents[1] / 'tools' / 'oak_live_depth_worker.py'
sys.path.insert(0, str(WORKER.parent))
from oak_live_depth_worker import depth_projection, send_frame, use_projector


DAI = SimpleNamespace(CameraBoardSocket=SimpleNamespace(CAM_A='rgb'),
                      LengthUnit=SimpleNamespace(METER='m'))


def frame(reference):
    depth_pose = np.eye(4)
    depth_pose[0, 3] = .037
    extrinsics = Mock(toDeviceId='oak', toCameraSocket=reference)
    extrinsics.getTransformationMatrix.return_value = depth_pose
    transform = Mock()
    transform.getSize.return_value = (640, 400)
    transform.getIntrinsicMatrix.return_value = np.eye(3)
    transform.getExtrinsics.return_value = extrinsics
    message = Mock()
    message.getTransformation.return_value = transform
    message.getFrame.return_value = np.full((400, 640), 1025, dtype=np.uint16)
    message.getSequenceNum.return_value = 12
    message.getTimestampDevice.return_value = timedelta(seconds=2)
    return message


def test_rgb_reference_and_wire_format():
    output = io.BytesIO()
    calibration = Mock()
    send_frame(frame('rgb'), calibration, DAI, 'oak', output)
    calibration.getCameraExtrinsics.assert_not_called()
    output.seek(0)
    header = json.loads(output.readline())
    assert header['sequence'] == 12
    assert header['device_time_s'] == 2
    assert header['rgb_from_depth'][0][3] == .037
    assert header['k'] == np.eye(3).tolist()
    payload = output.read()
    assert len(payload) == header['bytes'] == 640 * 400 * 2
    assert payload[:2] == b'\x01\x04'


def test_other_reference_socket_composes_factory_transform():
    calibration = Mock()
    rgb_from_reference = np.eye(4)
    rgb_from_reference[:2, :2] = [[0, -1], [1, 0]]
    calibration.getCameraExtrinsics.return_value = rgb_from_reference
    _, rgb_from_depth = depth_projection(frame('right'), calibration, DAI, 'oak')
    calibration.getCameraExtrinsics.assert_called_once_with('right', 'rgb', unit='m')
    np.testing.assert_allclose(np.asarray(rgb_from_depth)[:3, 3], [0, .037, 0])


def test_remote_worker_reports_busy_from_the_shared_lease(tmp_path):
    lock = tmp_path / '.camera.lock'
    with lock.open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = subprocess.run(
            [sys.executable, '-u', '-c', WORKER.read_text(), '--device-id', 'oak',
             '--lock', str(lock)],
            capture_output=True, timeout=5, input=b'',
        )
    assert result.returncode == 1
    assert json.loads(result.stdout)['state'] == 'BUSY'


def test_closed_stdin_leaves_no_camera_lease(tmp_path):
    lock = tmp_path / '.camera.lock'
    result = subprocess.run(
        [sys.executable, str(WORKER), '--device-id', 'oak', '--lock', str(lock)],
        capture_output=True, timeout=5, input=b'',
    )
    assert result.returncode == 0
    assert result.stdout == b''
    with lock.open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)


def test_projector_off_after_acquisition_error():
    device = Mock()
    device.setIrLaserDotProjectorIntensity.return_value = True
    output = io.BytesIO()
    with pytest.raises(RuntimeError, match='Stream interrupted'):
        with use_projector(device, output, 0.35):
            assert json.loads(output.getvalue()) == {'type': 'ir', 'intensity': 0.35, 'detail': ''}
            raise RuntimeError('Stream interrupted')
    assert device.setIrLaserDotProjectorIntensity.call_args_list == [call(0.35), call(0.0)]


def test_failed_projector_enable_resets_before_passive_fallback():
    device = Mock()
    device.setIrLaserDotProjectorIntensity.side_effect = [RuntimeError('driver not found'), True]
    output = io.BytesIO()
    with use_projector(device, output, 0.35):
        event = json.loads(output.getvalue())
        assert event['type'] == 'ir'
        assert event['intensity'] == 0.0
        assert 'driver not found' in event['detail']
        assert device.setIrLaserDotProjectorIntensity.call_args_list == [call(0.35), call(0.0)]
    assert device.setIrLaserDotProjectorIntensity.call_count == 2


def test_passive_mode_skips_projector_control():
    device = Mock()
    output = io.BytesIO()
    with use_projector(device, output, 0.0):
        assert json.loads(output.getvalue()) == {'type': 'ir', 'intensity': 0.0, 'detail': ''}
    device.setIrLaserDotProjectorIntensity.assert_not_called()
