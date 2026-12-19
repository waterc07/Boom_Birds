# ******************************************************************************
# @file           : test_load_optimizations.py
# @brief          : 验证双目原图缩放、辅助话题按需发布和深度输出约定。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

import array
import threading
from unittest.mock import Mock, patch
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from cv_bridge import CvBridge
from std_msgs.msg import Header
from sensor_msgs.msg import CompressedImage

from boom_birds_sensing.depth_node import DepthNode
from boom_birds_sensing.camera_geometry import resizeRawPair, scaledRawSize
from boom_birds_sensing.stereo_source import StereoSourceNode, rawCameraInfo


class Publisher:
    def __init__(self, count=0):
        self.count = count
        self.messages = []

    def get_subscription_count(self):
        return self.count

    def publish(self, message):
        self.messages.append(message)


@pytest.mark.parametrize("scale,size", [(1., (1280, 960)), (.75, (960, 720)), (.5, (640, 480))])
def test_raw_scaling_preserves_pair_and_camera_rays(scale, size):
    left = np.full((960, 1280), 30, np.uint8)
    right = np.full_like(left, 200)
    a, b = resizeRawPair(left, right, scale)
    assert a.shape == b.shape == size[::-1]
    assert np.all(a == 30) and np.all(b == 200)
    k = np.array([[650., 0., 630.], [0., 650., 470.], [0., 0., 1.]])
    cal = dict(image_size=np.array([1280, 960]), K1=k, K2=k,
               D1=np.zeros(5), D2=np.zeros(5), T=np.array([-.067, 0., 0.]))
    info, baseline, _ = rawCameraInfo(cal, "right", "cam1", *size)
    assert baseline == pytest.approx(.067)
    assert info.width == size[0] and info.height == size[1]
    assert info.p[3] == pytest.approx(-650 * scale * baseline)
    pixel = np.array([800., 600., 1.])
    np.testing.assert_allclose(np.linalg.inv(np.array(info.k).reshape(3, 3)) @ (pixel * [scale, scale, 1]),
                               np.linalg.inv(k) @ pixel)
    if scale == 1:
        assert a is left and b is right


@pytest.mark.parametrize("scale", [0, -1, 2, float("nan"), float("inf"), .333])
def test_invalid_scale_rejected(scale):
    with pytest.raises(ValueError):
        scaledRawSize(1280, 960, scale)


def test_aux_outputs_resume_when_subscriber_arrives_and_keep_depth_contract():
    node = DepthNode.__new__(DepthNode)
    node.priorBuffer = None
    node.output_scale = 1.
    node.min_depth = .2
    node.max_depth = 5.
    node.frame_id = "cam0_rect"
    node.bridge = CvBridge()
    node.publish_color_preview = node.publish_depth_compat = node.publish_xyz = node.publishCompact = True
    node.publish_aux_without_subscribers = False
    for name in ["pub_depth", "pub_info", "pub_preview", "pub_depth_compat", "pub_xyz", "pub_xyz_valid"]:
        setattr(node, name, Publisher())
    node.camera_info = dict(width=2, height=2, fx=100., fy=100., cx=.5, cy=.5)
    node.frames = 0
    node.stats = dict(valid_ratio_sum=0., compute_ms_sum=0., over_range=0)
    xyz = np.ones((2, 2, 3), np.float32)
    xyz[0, 1] = np.nan
    result = SimpleNamespace(depth=xyz[:, :, 2], xyz=xyz,
                             valid=np.array([[True, False], [True, True]]), timings={"compute_ms": 1.})
    stamp = Header().stamp
    aux = [node.pub_preview, node.pub_depth_compat, node.pub_xyz, node.pub_xyz_valid]
    node._publishResult(result, stamp)
    assert len(node.pub_depth.messages) == len(node.pub_info.messages) == 1
    assert all(not p.messages for p in aux)
    for p in aux:
        p.count = 1
    node._publishResult(result, stamp)
    assert all(len(p.messages) == 1 for p in aux)
    depth = node.bridge.imgmsg_to_cv2(node.pub_depth.messages[-1])
    np.testing.assert_array_equal(depth, result.depth)
    cloud = node.pub_xyz.messages[-1]
    assert cloud.header.stamp == stamp and not cloud.is_dense
    assert np.isnan(np.frombuffer(cloud.data, dtype="<f4").reshape(2, 2, 3)[0, 1]).all()
    for p in aux:
        p.count = 0
    node._publishResult(result, stamp)
    assert all(len(p.messages) == 1 for p in aux)
    node.publish_aux_without_subscribers = True
    node._publishResult(result, stamp)
    assert all(len(p.messages) == 2 for p in aux)


@pytest.mark.parametrize("divisor", [1, 2, 4])
def test_reduced_decode_preserves_stamp_and_stereo_halves(divisor, monkeypatch):
    import boom_birds_sensing.depth_node as module
    source = np.hstack([np.full((960, 1280), 40, np.uint8), np.full((960, 1280), 180, np.uint8)])
    ok, packet = cv2.imencode(".jpg", source)
    assert ok
    msg = CompressedImage()
    msg.format = "jpeg"
    msg.header.stamp.sec = 123
    msg.header.stamp.nanosec = 456
    msg.data = array.array("B", packet.tobytes())
    captured = []
    monkeypatch.setattr(module, "processStitched", lambda p, image, **kwargs: image)
    node = DepthNode.__new__(DepthNode)
    node.priorBuffer = None
    node.mjpeg_decode_divisor = divisor
    node.processor = None
    node._needsXyz = lambda: True
    node._publishResult = lambda result, stamp: captured.append((result, stamp))
    node.onPacket(msg)
    image, stamp = captured[0]
    assert image.shape == (960 // divisor, 2560 // divisor)
    assert np.all(image[:, :1280 // divisor] == 40)
    assert np.all(image[:, 1280 // divisor:] == 180)
    assert stamp == msg.header.stamp


@pytest.mark.parametrize("left_count,right_count", [(1, 1), (1, 0), (0, 1), (0, 0)])
def test_scaled_raw_keeps_original_mjpeg_and_pair_stamp(left_count, right_count):
    node = StereoSourceNode.__new__(StereoSourceNode)
    node.raw_output_scale = .75
    node.raw_decode_divisor = 1
    node.frameLeft, node.frameRight, node.frameStitched = "cam0", "cam1", "cam0"
    node.bridge = CvBridge()
    node.counters = {"frames_published": 0}
    params = dict(publish_mjpeg=True, publish_stitched=False, publish_raw_without_subscribers=False)
    node.get_parameter = lambda key: SimpleNamespace(value=params[key])
    frame = SimpleNamespace(capture_ros_s=123.25, stitched=b"unchanged JPEG payload",
                            stitched_width=2560, height=960)
    node._takeFrame = lambda: frame
    left = np.full((960, 1280), 30, np.uint8)
    node.frame_source = SimpleNamespace(decode=lambda frame: (left, left))
    node.pub_left, node.pub_right, node.pub_mjpeg = Publisher(left_count), Publisher(right_count), Publisher()
    node.pub_stitched = Publisher()
    infos = []
    node._publishCameraInfo = lambda stamp, w, h: infos.append((stamp, w, h))
    node._tickCaptured()
    assert len(node.pub_left.messages) == left_count
    assert len(node.pub_right.messages) == right_count
    for message in node.pub_left.messages + node.pub_right.messages:
        assert (message.width, message.height) == (960, 720)
        assert message.header.stamp == infos[0][0]
    # 调试订阅到来时右目恢复发布，深度用的原始 JPEG 始终保留。
    node.pub_right.count = 1
    node._tickCaptured()
    assert len(node.pub_right.messages) == right_count + 1
    assert infos[0][1:] == (960, 720)
    assert bytes(node.pub_mjpeg.messages[0].data) == frame.stitched


@pytest.mark.parametrize("divisor", [1, 2, 4])
def test_raw_reduced_decoder_checks_original_size_and_stereo_order(divisor):
    from boom_birds_sensing.camera_timestamp import decodeStitched, jpegDimensions, CameraTimestampError
    image = np.hstack([np.full((960, 1280), 40, np.uint8), np.full((960, 1280), 180, np.uint8)])
    ok, encoded = cv2.imencode(".jpg", image)
    assert ok
    data = encoded.tobytes()
    assert jpegDimensions(data) == (2560, 960)
    a, b = decodeStitched(data, 2560, 960, decode_divisor=divisor)
    assert a.shape == b.shape == (960 // divisor, 1280 // divisor)
    assert np.all(a == 40) and np.all(b == 180)
    with pytest.raises(CameraTimestampError):
        decodeStitched(data, 2560, 964, decode_divisor=divisor)


@pytest.mark.parametrize("data", [b"", b"not JPEG", b"\xff\xd8\xff", b"\xff\xd8\xff\xe0\x00\x01", b"\xff\xd8\xff\xe0\xff\xff"])
def test_malformed_jpeg_header_rejected(data):
    from boom_birds_sensing.camera_timestamp import jpegDimensions, CameraTimestampError
    with pytest.raises(CameraTimestampError):
        jpegDimensions(data)


def test_depth_pacing_keeps_latest_pending_and_shutdown_interrupts_wait():
    import time
    node = DepthNode.__new__(DepthNode)
    node.priorBuffer = None
    node.processor = SimpleNamespace(close=lambda: None)
    node.processingPeriod = .08
    first = threading.Event()
    second = threading.Event()
    seen = []
    def process(left, right):
        seen.append((left, time.monotonic()))
        (first if len(seen) == 1 else second).set()
    node.onPair = process
    from boom_birds_sensing.frame_worker import LatestFrameWorker
    node.worker = LatestFrameWorker(node._processInput, processingPeriod=node.processingPeriod, fatalErrors=True)
    try:
        node.queuePair(1, 1)
        assert first.wait(1)
        node.worker.processingPeriod = 10.
        node.queuePair(2, 2)
        node.queuePair(3, 3)
        assert second.wait(1)
        assert [x[0] for x in seen] == [1, 3]
        assert seen[1][1] - seen[0][1] >= .07
        node.queuePair(4, 4)
        time.sleep(.02)
        assert [x[0] for x in seen] == [1, 3]
    finally:
        started = time.monotonic()
        node.shutdown()
        assert time.monotonic() - started < .5
    assert node.worker.error is None


@pytest.mark.parametrize("orientation", ["sensor_ab", "upright_ba_rot180"])
def test_shared_pair_matches_both_vio_images_and_stamp_after_reduced_decode(orientation):
    node = StereoSourceNode.__new__(StereoSourceNode)
    node.raw_output_scale, node.raw_decode_divisor = .5, 2
    node.frameLeft, node.frameRight, node.frameStitched = "cam0", "cam1", "cam0"
    node.input_orientation = "sensor_ab"
    node.calibration = {"image_orientation": orientation}
    node.bridge = CvBridge()
    node.counters = {"frames_published": 0}
    params = dict(publish_mjpeg=False, publish_stitched=False, publish_raw_without_subscribers=False)
    node.get_parameter = lambda key: SimpleNamespace(value=params[key])
    frame = SimpleNamespace(capture_ros_s=123.25, stitched=b"unused",
                            stitched_width=2560, height=960)
    node._takeFrame = lambda: frame
    left = np.arange(480*640, dtype=np.uint8).reshape(480,640)
    right = np.flipud(left).copy()
    calls = []
    def decode(frame, decode_divisor):
        calls.append(decode_divisor)
        return left, right
    node.frame_source = SimpleNamespace(decode=decode)
    node.pub_left, node.pub_right = Publisher(1), Publisher(1)
    node.pub_stitched, node.pub_mjpeg = Publisher(), Publisher()
    infos, shared = [], []
    node._publishCameraInfo = lambda stamp,w,h: infos.append((stamp,w,h))
    node.decoded_sink = lambda a,b,stamp: shared.append((a,b,stamp))
    node._tickCaptured()
    assert calls == [2] and not node.pub_mjpeg.messages
    a,b,stamp = shared[0]
    for image, expected in zip((node.pub_left.messages[0],node.pub_right.messages[0]), (a,b)):
        np.testing.assert_array_equal(node.bridge.imgmsg_to_cv2(image), expected)
        assert image.header.stamp == stamp == infos[0][0]
    assert infos[0][1:] == (640,480)
    if orientation == "upright_ba_rot180":
        np.testing.assert_array_equal(a, np.rot90(right,2))
        np.testing.assert_array_equal(b, np.rot90(left,2))


def test_replay_reader_paces_relative_stamps_and_honors_stop():
    node = StereoSourceNode.__new__(StereoSourceNode)
    node.mode = "replay"
    node._queue = []
    node._queueDepth = 2
    node._queueLock = threading.Lock()
    node._stop = Mock()
    node._stop.is_set.return_value = False
    node._stop.wait.return_value = True
    node.counters = {"frames_captured": 0}
    frames = [SimpleNamespace(capture_mono_s=t, capture_ros_s=t, capture_uncertainty_s=0.)
              for t in (100., 100.05)]
    node.frame_source = Mock()
    node.frame_source.nextFrame.side_effect = frames
    with patch("boom_birds_sensing.stereo_source.time.monotonic", side_effect=[900., 900.01]):
        node._readerLoop()
    node._stop.wait.assert_called_once_with(pytest.approx(0.04))
    assert node._queue == frames[:1]
