#!/usr/bin/env python3
"""Stream rectified OAK stereo depth until the viewer closes stdin."""
import argparse
from contextlib import contextmanager
from datetime import timedelta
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
USB_NATIVE_SIZE = (1280, 800)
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


def depth_queue(device, pipeline, dai, *, size=SIZE, mesh=None):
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
    if mesh is not None:
        install_mesh(stereo, mesh)
    for socket, target in ((dai.CameraBoardSocket.CAM_B, stereo.left),
                           (dai.CameraBoardSocket.CAM_C, stereo.right)):
        camera = pipeline.create(dai.node.Camera).build(
            socket, sensorResolution=USB_NATIVE_SIZE if rvc4 else None, sensorFps=FPS)
        camera.requestOutput(size, type=dai.ImgFrame.Type.GRAY8, fps=FPS).link(target)
    return stereo.depth.createOutputQueue(maxSize=1, blocking=False)


def usb_rectification(factory, dai, profile):
    import cv2

    b, c, a = (dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C,
               dai.CameraBoardSocket.CAM_A)
    k = [factory.getCameraIntrinsics(socket, *USB_NATIVE_SIZE) for socket in (b, c)]
    d = [factory.getDistortionCoefficients(socket) for socket in (b, c)]
    rotation = np.asarray(profile['right_from_left_R'], dtype=float)
    translation = np.asarray(profile['right_from_left_T_m'], dtype=float).reshape(3, 1)
    baseline = float(np.linalg.norm(translation))
    if (rotation.shape != (3, 3) or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1.0) or not np.isfinite(baseline) or baseline <= 0):
        raise ValueError('Invalid USB stereo rotation or baseline')
    r1, r2, p1, p2, *_ = cv2.stereoRectify(
        np.asarray(k[0]), np.asarray(d[0]), np.asarray(k[1]), np.asarray(d[1]), USB_NATIVE_SIZE,
        rotation, translation, flags=cv2.CALIB_ZERO_DISPARITY)
    rect_to_right = np.eye(4)
    rect_to_right[:3, :3] = r2.T
    rgb_from_depth = np.asarray(factory.getCameraExtrinsics(c, a, unit=dai.LengthUnit.METER)) @ rect_to_right
    geometry = dict(mono_k=k, mono_d=d, rotations=[r1.tolist(), r2.tolist()],
                    projections=[p1.tolist(), p2.tolist()], baseline_m=baseline,
                    rgb_from_depth=rgb_from_depth.tolist())
    return geometry


def mesh_data(geometry):
    import cv2

    step = 16
    width, height = USB_NATIVE_SIZE
    cols = np.minimum(np.arange(0, width + 1, step), width - 1)
    rows = np.minimum(np.arange(0, height + 1, step), height - 1)
    grid = np.ix_(rows, cols)
    meshes = []
    for k, d, r, p in zip(*(geometry[key] for key in ('mono_k', 'mono_d', 'rotations', 'projections'))):
        x, y = cv2.initUndistortRectifyMap(np.asarray(k), np.asarray(d), np.asarray(r),
                                         np.asarray(p), USB_NATIVE_SIZE, cv2.CV_32FC1)
        # Firmware consumes float32 (y, x) pairs, including the far edge of the grid.
        meshes.append(list(np.stack((y[grid], x[grid]), axis=-1).astype('<f4').tobytes()))
    return step, meshes


def install_mesh(stereo, geometry):
    step, meshes = mesh_data(geometry)
    stereo.setMeshStep(step, step)
    stereo.setRectifyEdgeFillColor(0)
    stereo.setFocalLength(geometry['projections'][1][0][0])
    stereo.setBaseline(geometry['baseline_m'] * 100)
    stereo.setDisparityToDepthUseSpecTranslation(False)
    stereo.loadMeshData(*meshes)


def usb_mono_queue(pipeline, dai):
    sync = pipeline.create(dai.node.Sync)
    sync.setSyncThreshold(timedelta(milliseconds=5))
    for name, socket in (('left', dai.CameraBoardSocket.CAM_B), ('right', dai.CameraBoardSocket.CAM_C)):
        camera = pipeline.create(dai.node.Camera).build(socket, sensorResolution=USB_NATIVE_SIZE, sensorFps=FPS)
        camera.requestOutput(USB_NATIVE_SIZE, type=dai.ImgFrame.Type.GRAY8, fps=FPS).link(sync.inputs[name])
    return sync.out.createOutputQueue(maxSize=1, blocking=False)


def send_usb_mono(pair, device_id, stream):
    left, right = pair['left'], pair['right']
    left_time, right_time = (frame.getTimestampDevice().total_seconds() for frame in (left, right))
    if abs(left_time - right_time) > .005:
        return
    frames = [frame.getFrame() for frame in (left, right)]
    if any(im.shape != USB_NATIVE_SIZE[::-1] or im.dtype != np.uint8 for im in frames):
        raise RuntimeError('Expected two native 1280x800 monochrome images')
    payload = frames[0].tobytes() + frames[1].tobytes()
    send(stream, dict(type='mono', device_id=device_id, sequence=int(left.getSequenceNum()),
                      device_time_s=left_time, bytes=len(payload)), payload)


def send_usb_mesh(frame, geometry, device_id, stream):
    native_depth = frame.getFrame()
    if native_depth.shape != USB_NATIVE_SIZE[::-1] or native_depth.dtype != np.uint16:
        raise RuntimeError('Expected native depth in millimeters from the USB mesh')
    pixels = native_depth[::2, ::2]
    k = np.asarray(geometry['projections'][1], dtype=float)[:, :3].copy()
    k[:2] *= .5  # Pixel sampling starts at (0, 0) on the native image.
    payload = pixels.astype('<u2', copy=False).tobytes()
    send(stream, dict(type='depth', device_id=device_id, width=SIZE[0], height=SIZE[1],
                      sequence=int(frame.getSequenceNum()), device_time_s=frame.getTimestampDevice().total_seconds(),
                      k=k.tolist(), rgb_from_depth=geometry['rgb_from_depth'], bytes=len(payload)), payload)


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
            if args.usb_backend == 'device':
                frames = depth_queue(device, pipeline, dai)
            else:
                if device.getPlatform() != dai.Platform.RVC2:
                    raise RuntimeError('USB stereo profile requires an RVC2 camera')
                pipeline.setAutoCalibrationMode(dai.Pipeline.AutoCalibrationMode.OFF)
                geometry = usb_rectification(calibration, dai, args.usb_profile)
                if args.usb_backend == 'opencv':
                    frames = usb_mono_queue(pipeline, dai)
                else:
                    b, c = dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C
                    updated = dai.CalibrationHandler(calibration.getEepromData())
                    translation_cm = (100 * np.asarray(args.usb_profile['right_from_left_T_m'])).ravel().tolist()
                    updated.updateCameraExtrinsics(b, c, args.usb_profile['right_from_left_R'], translation_cm)
                    updated.setStereoLeft(b, geometry['rotations'][0])
                    updated.setStereoRight(c, geometry['rotations'][1])
                    pipeline.setCalibrationData(updated)
                    frames = depth_queue(device, pipeline, dai, size=USB_NATIVE_SIZE, mesh=geometry)
            pipeline.start()
            try:
                if args.usb_backend == 'opencv':
                    send(stream, dict(type='stereo', device_id=args.device_id, **geometry))
                with use_projector(device, stream, args.ir_intensity):
                    while not stopping() and pipeline.isRunning():
                        # No commands enter this pipe. Readable stdin means the viewer closed it.
                        if select.select([sys.stdin], [], [], .01)[0]:
                            return
                        frame = frames.tryGet()
                        if frame is not None:
                            if args.usb_backend == 'opencv':
                                send_usb_mono(frame, args.device_id, stream)
                            elif args.usb_backend == 'mesh':
                                send_usb_mesh(frame, geometry, args.device_id, stream)
                            else:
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
    parser.add_argument('--usb-backend', choices=('device', 'opencv', 'mesh'), default='device')
    parser.add_argument('--usb-profile', type=json.loads)
    parser.add_argument('--ir-intensity', type=normalized_intensity, default=IR_INTENSITY,
                        help='Normalized dot projector intensity, 0 for passive stereo (default: %(default)s)')
    args = parser.parse_args()
    if args.usb_backend != 'device':
        if (args.ip or not isinstance(args.usb_profile, dict)
                or args.usb_profile.get('device_id') != args.device_id
                or args.usb_profile.get('image_size') != list(USB_NATIVE_SIZE)):
            parser.error('USB stereo backend requires a profile for this device and native resolution')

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
        except (OSError, RuntimeError, ImportError, ValueError, KeyError) as error:
            try:
                status(stream, 'ERROR', str(error))
            except BrokenPipeError:
                pass
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
