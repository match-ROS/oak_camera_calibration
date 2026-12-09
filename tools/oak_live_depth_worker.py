#!/usr/bin/env python3
"""Stream rectified OAK stereo depth until the viewer closes stdin."""
import argparse
from contextlib import contextmanager
import fcntl
from ipaddress import IPv4Address
import json
import os
from pathlib import Path
import select
import signal
import sys

import numpy as np


SIZE = (640, 400)
FPS = 10
IR_INTENSITY = 0.35


def send(stream, header, payload=b''):
    stream.write(json.dumps(header, allow_nan=False).encode() + b'\n')
    stream.write(payload)
    stream.flush()


def status(stream, state, detail):
    send(stream, {'type': 'status', 'state': state, 'detail': detail})


def normalized_intensity(value):
    try:
        intensity = float(value)
    except ValueError:
        raise argparse.ArgumentTypeError('Expected an IR intensity between 0 and 1') from None
    if not 0.0 <= intensity <= 1.0:
        raise argparse.ArgumentTypeError('Expected an IR intensity between 0 and 1')
    return intensity


def set_projector(device, intensity):
    try:
        accepted = device.setIrLaserDotProjectorIntensity(intensity)
    except (AttributeError, OSError, RuntimeError) as error:
        return f'IR projector request failed: {error}'
    if not accepted:
        return 'IR projector unavailable or command rejected'
    return ''


@contextmanager
def use_projector(device, stream, requested):
    """Scope the projector to the running stereo pipeline and its camera lease."""
    intensity = 0.0
    detail = ''
    reset_on_close = requested > 0.0
    try:
        if reset_on_close:
            detail = set_projector(device, requested)
            if detail:
                # Account for a failed response after the request reached the device.
                reset_on_close = bool(set_projector(device, 0.0))
                if reset_on_close:
                    detail += '; OFF request not confirmed'
            else:
                intensity = requested
        send(stream, {'type': 'ir', 'intensity': intensity, 'detail': detail})
        yield
    finally:
        if reset_on_close:
            error = set_projector(device, 0.0)
            if error:
                print(f'IR projector OFF request not confirmed: {error}', file=sys.stderr, flush=True)


def depth_projection(frame, calibration, dai, device_id):
    transform = frame.getTransformation()
    k = np.asarray(transform.getIntrinsicMatrix(), dtype=float)
    if (tuple(transform.getSize()) != SIZE or k.shape != (3, 3)
            or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0):
        raise RuntimeError('Depth frame has no valid rectified intrinsics')
    extrinsics = transform.getExtrinsics()
    if extrinsics.toDeviceId and extrinsics.toDeviceId != device_id:
        raise RuntimeError('Depth frame references a different OAK device')
    reference = extrinsics.toCameraSocket
    rgb = dai.CameraBoardSocket.CAM_A
    rgb_from_depth = np.asarray(
        extrinsics.getTransformationMatrix(unit=dai.LengthUnit.METER), dtype=float)
    # The frame already describes the virtual rectified optical frame.
    # Only bridge the SDK reference socket to RGB when they differ.
    if reference != rgb:
        rgb_from_reference = calibration.getCameraExtrinsics(
            reference, rgb, unit=dai.LengthUnit.METER)
        rgb_from_depth = np.asarray(rgb_from_reference) @ rgb_from_depth
    if rgb_from_depth.shape != (4, 4) or not np.isfinite(rgb_from_depth).all():
        raise RuntimeError('Depth frame has no valid transform to the RGB optical frame')
    return k.tolist(), rgb_from_depth.tolist()


def device_info(args, dai):
    if args.ip:
        return dai.DeviceInfo(str(args.ip))
    devices = [device for device in dai.Device.getAllAvailableDevices()
               if 'USB' in str(device.protocol) and device.getDeviceId() == args.device_id]
    if len(devices) != 1:
        raise RuntimeError('Selected USB OAK is unavailable')
    return devices[0]


def depth_queue(device, pipeline, dai):
    rvc4 = device.getPlatform() == dai.Platform.RVC4
    stereo = pipeline.create(dai.node.StereoDepth)
    stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.FAST_ACCURACY)
    stereo.setDepthAlign(dai.StereoDepthConfig.AlgorithmControl.DepthAlign.RECTIFIED_RIGHT)
    stereo.setExtendedDisparity(False)
    stereo.setLeftRightCheck(True)
    config = stereo.initialConfig
    config.setDepthUnit(dai.LengthUnit.MILLIMETER)
    config.setMedianFilter(dai.StereoDepthConfig.MedianFilter.MEDIAN_OFF)
    config.postProcessing.decimationFilter.decimationFactor = 1
    config.postProcessing.spatialFilter.enable = False
    config.postProcessing.temporalFilter.enable = False
    if rvc4:
        config.algorithmControl.enableSwLeftRightCheck = True
    for socket, target in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                           (dai.CameraBoardSocket.CAM_C, stereo.right)):
        camera = pipeline.create(dai.node.Camera).build(
            socket, sensorResolution=(1280, 800) if rvc4 else None, sensorFps=FPS)
        camera.requestOutput(SIZE, type=dai.ImgFrame.Type.GRAY8, fps=FPS).link(target)
    return stereo.depth.createOutputQueue(maxSize=1, blocking=False)


def send_frame(frame, calibration, dai, device_id, stream):
    pixels = frame.getFrame()
    if pixels.dtype != np.uint16 or pixels.shape != (SIZE[1], SIZE[0]):
        raise RuntimeError(f'Expected 640x400 uint16 depth, got {pixels.shape} {pixels.dtype}')
    k, rgb_from_depth = depth_projection(frame, calibration, dai, device_id)
    payload = pixels.astype('<u2', copy=False).tobytes()
    send(stream, {'type': 'depth', 'device_id': device_id, 'width': SIZE[0], 'height': SIZE[1],
                  'sequence': int(frame.getSequenceNum()),
                  'device_time_s': frame.getTimestampDevice().total_seconds(),
                  'k': k, 'rgb_from_depth': rgb_from_depth, 'bytes': len(payload)}, payload)


def capture(args, stream, stopping):
    os.environ.setdefault('DEPTHAI_TELEMETRY', '0')
    if not args.ip:
        os.environ['DEPTHAI_PROTOCOL'] = 'usb'
    import depthai as dai

    with dai.Device(device_info(args, dai)) as device:
        device.setMaxReconnectionAttempts(0)
        if device.getDeviceId() != args.device_id:
            raise RuntimeError('OAK device ID does not match the calibrated camera')
        calibration = device.readCalibration()
        with dai.Pipeline(device) as pipeline:
            frames = depth_queue(device, pipeline, dai)
            pipeline.start()
            try:
                with use_projector(device, stream, args.ir_intensity):
                    while not stopping() and pipeline.isRunning():
                        # No commands enter this pipe. Readable stdin means the viewer closed it.
                        if select.select([sys.stdin], [], [], .01)[0]:
                            return
                        frame = frames.tryGet()
                        if frame is not None:
                            send_frame(frame, calibration, dai, args.device_id, stream)
                    if not stopping():
                        raise RuntimeError('OAK depth pipeline stopped')
            finally:
                pipeline.stop()
                pipeline.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device-id', required=True)
    parser.add_argument('--lock', type=Path, required=True)
    parser.add_argument('--ip', type=IPv4Address)
    parser.add_argument('--ir-intensity', type=normalized_intensity, default=IR_INTENSITY,
                        help='Normalized dot projector intensity, 0 for passive stereo (default: %(default)s)')
    args = parser.parse_args()

    done = False

    def stop(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # Keep native DepthAI logging off the pipe carrying the binary frames.
    with os.fdopen(os.dup(sys.stdout.fileno()), 'wb') as stream:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        try:
            with args.lock.expanduser().open('a') as lease:
                try:
                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    status(stream, 'BUSY', 'Another session is using this camera')
                    return 1
                if not done and not select.select([sys.stdin], [], [], 0)[0]:
                    status(stream, 'STARTING', 'Opening stereo camera')
                    capture(args, stream, lambda: done)
        except BrokenPipeError:
            return 0
        except (OSError, RuntimeError, ImportError, ValueError) as error:
            try:
                status(stream, 'ERROR', str(error))
            except BrokenPipeError:
                pass
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
