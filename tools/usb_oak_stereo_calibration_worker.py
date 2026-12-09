#!/usr/bin/env python3
"""Serve native USB OAK monochrome pairs and a lightweight preview over SSH."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import sys
import time


DEVICE_ID = '18443010314F3B1300'
NATIVE_SIZE = (1280, 800)
PREVIEW_SIZE = (960, 600)
FPS = 5
MAX_SKEW_S = 0.005
SIDES = ('left', 'right')


def send(output, kind, fields, images=None):
    header = dict(type=kind, **fields)
    if images is not None:
        header.update(left_bytes=len(images[0]), right_bytes=len(images[1]))
    output.write(json.dumps(header, allow_nan=False).encode() + b'\n')
    if images is not None:
        for image in images:
            output.write(image)
    output.flush()


def take_pair(latest, exposure_start):
    """Discard only the older observation when device timestamps do not pair."""
    left, right = (latest[side] for side in SIDES)
    if left is None or right is None:
        return None
    delta = (right.getTimestampDevice(exposure_start) - left.getTimestampDevice(exposure_start)).total_seconds()
    if abs(delta) > MAX_SKEW_S:
        latest['left' if delta > 0 else 'right'] = None
        return None
    latest.update(left=None, right=None)
    return left, right


def packet_info(pair, exposure_start):
    rows = {}
    for side, frame in zip(SIDES, pair):
        rows[side + '_sequence'] = int(frame.getSequenceNum())
        rows[side + '_timestamp_s'] = frame.getTimestampDevice(exposure_start).total_seconds()
        rows[side + '_exposure_us'] = round(frame.getExposureTime().total_seconds() * 1e6)
    rows['skew_ms'] = abs(rows['left_timestamp_s'] - rows['right_timestamp_s']) * 1000
    return rows


def fresh_pair(pair, triggered, exposure_start):
    return all(frame.getTimestamp(exposure_start) > triggered for frame in pair)


def receive_commands(fd, remainder):
    if not select.select([fd], [], [], 0.01)[0]:
        return remainder, []
    chunk = os.read(fd, 4096)
    if not chunk:
        return b'', [b'{"type":"shutdown"}']
    *lines, remainder = (remainder + chunk).split(b'\n')
    if len(remainder) > 4096:
        raise ValueError('Oversized command from calibration viewer')
    return remainder, lines


def handle_commands(lines, pending, clock, output):
    for line in lines:
        try:
            command = json.loads(line)
        except ValueError:
            continue
        if not isinstance(command, dict):
            continue
        if command.get('type') == 'shutdown':
            return pending, True
        request_id = command.get('request_id')
        if command.get('type') != 'capture' or not isinstance(request_id, str) or not request_id:
            continue
        if pending is not None:
            send(output, 'capture_error', dict(request_id=request_id, detail='A capture is already pending'))
        else:
            pending = request_id, clock.now()
    return pending, False


def gray_images(pair):
    images = tuple(frame.getCvFrame() for frame in pair)
    if any(image.shape != NATIVE_SIZE[::-1] or image.dtype.name != 'uint8' for image in images):
        raise ValueError('Mono cameras did not return native 1280 x 800 grayscale images')
    return images


def encode_pair(cv2, images, *, preview):
    encoded = []
    for image in images:
        if preview:
            image = cv2.resize(image, PREVIEW_SIZE, interpolation=cv2.INTER_AREA)
            success, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 88])
        else:
            success, data = cv2.imencode('.png', image, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not success:
            raise RuntimeError('Could not encode the stereo image pair')
        encoded.append(memoryview(data))
    return encoded


def camera_queues(pipeline, device, dai):
    sockets = dict(left=dai.CameraBoardSocket.CAM_B, right=dai.CameraBoardSocket.CAM_C)
    features = {sensor.socket: sensor for sensor in device.getConnectedCameraFeatures()}
    queues = {}
    for side, socket in sockets.items():
        sensor = features.get(socket)
        if sensor is None or (sensor.width, sensor.height) != NATIVE_SIZE:
            raise RuntimeError(f'Expected a native 1280 x 800 mono sensor at {socket}')
        camera = pipeline.create(dai.node.Camera).build(socket, sensorResolution=NATIVE_SIZE, sensorFps=FPS)
        camera.initialControl.setAutoExposureEnable()
        camera.initialControl.setAutoExposureLimit(10_000)
        camera.initialControl.setAutoExposureCompensation(-1)
        output = camera.requestOutput(NATIVE_SIZE, type=dai.ImgFrame.Type.GRAY8,
                                      fps=FPS, enableUndistortion=False)
        queues[side] = output.createOutputQueue(maxSize=3, blocking=False)
    return queues


def serve(pipeline, queues, dai, cv2, output, input_fd, stopping, metadata):
    exposure_start = dai.CameraExposureOffset.START
    latest = dict.fromkeys(SIDES)
    started = time.monotonic()
    pending = None
    ready = False
    remainder = b''
    while not stopping() and pipeline.isRunning():
        remainder, commands = receive_commands(input_fd, remainder)
        pending, closing = handle_commands(commands, pending, dai.Clock, output)
        if closing:
            return
        if pending is not None and (dai.Clock.now() - pending[1]).total_seconds() > 5.0:
            send(output, 'capture_error', dict(request_id=pending[0], detail='No fresh synchronized pair'))
            pending = None
        for side, queue in queues.items():
            if latest[side] is None:
                latest[side] = queue.tryGet()
        pair = take_pair(latest, exposure_start)
        if pair is None:
            if not ready and time.monotonic() - started > 8.0:
                raise RuntimeError('No synchronized mono pairs arrived from the camera')
            continue
        images = gray_images(pair)
        if not ready:
            send(output, 'status', dict(metadata, state='ready', detail='Synchronized mono streams ready'))
            ready = True
        fields = dict(metadata, **packet_info(pair, exposure_start))
        if pending is not None and fresh_pair(pair, pending[1], exposure_start):
            request_id, _ = pending
            pending = None
            try:
                encoded = encode_pair(cv2, images, preview=False)
            except (RuntimeError, cv2.error) as error:
                send(output, 'capture_error', dict(request_id=request_id, detail=str(error)))
            else:
                send(output, 'capture', dict(fields, request_id=request_id), encoded)
        preview = encode_pair(cv2, images, preview=True)
        send(output, 'preview', dict(fields, preview_size=list(PREVIEW_SIZE)), preview)
    if not stopping():
        raise RuntimeError('USB stereo pipeline stopped')


def acquire(device_id, output, input_fd, stopping):
    os.environ['DEPTHAI_PROTOCOL'] = 'usb'
    os.environ.setdefault('DEPTHAI_TELEMETRY', '0')
    import cv2
    import depthai as dai

    cv2.setNumThreads(2)
    devices = [candidate for candidate in dai.Device.getAllAvailableDevices()
               if 'USB' in str(candidate.protocol) and candidate.getDeviceId() == device_id]
    if len(devices) != 1:
        raise RuntimeError('Selected USB OAK-D Pro is unavailable')
    with dai.Device(devices[0]) as device:
        device.setMaxReconnectionAttempts(0)
        if device.getDeviceId() != device_id or device.getPlatform() != dai.Platform.RVC2:
            raise RuntimeError('A different camera responded to the USB connection')
        metadata = dict(device_id=device_id, native_size=list(NATIVE_SIZE), rectified=False,
                        left_socket='CAM_B', right_socket='CAM_C', requested_fps=FPS)
        with dai.Pipeline(device) as pipeline:
            queues = camera_queues(pipeline, device, dai)
            pipeline.start()
            try:
                serve(pipeline, queues, dai, cv2, output, input_fd, stopping, metadata)
            finally:
                pipeline.stop()
                pipeline.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device-id', default=DEVICE_ID)
    args = parser.parse_args()
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # DepthAI's native diagnostics share stdout unless redirected before loading the SDK.
    with os.fdopen(os.dup(sys.stdout.fileno()), 'wb') as output:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        try:
            with (Path.home() / 'uwa-camera/.camera.lock').open('a') as lease:
                try:
                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    send(output, 'status', dict(state='busy', detail='USB OAK is in use by another session'))
                    return 1
                send(output, 'status', dict(state='starting', detail='Opening USB mono cameras'))
                acquire(args.device_id, output, sys.stdin.fileno(), lambda: stopped)
        except BrokenPipeError:
            return 0
        except (OSError, RuntimeError, ValueError, ImportError) as error:
            try:
                send(output, 'status', dict(state='error', detail=str(error)))
            except BrokenPipeError:
                pass
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
