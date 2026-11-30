"""同帧校正左图和深度生成前视停靠观测。"""
import json
import math
from pathlib import Path

from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from boom_birds_control.runtime_config import DEFAULTS

from .front_standoff_debug import annotate, latestBoxes


def pointInBox(depth, box, k):
    x0, y0, x1, y1 = box
    if not all(math.isfinite(v) for v in box):
        return None
    u, v = (x0+x1)*.5, (y0+y1)*.5
    halfWidth, halfHeight = (x1-x0)*.25, (y1-y0)*.25
    h, w = depth.shape
    if not (0 <= x0 < x1 <= w and 0 <= y0 < y1 <= h and min(halfWidth, halfHeight) >= 2):
        return None
    region = depth[int(v-halfHeight):math.ceil(v+halfHeight),
                   int(u-halfWidth):math.ceil(u+halfWidth)]
    valid = region[np.isfinite(region) & (region >= .2) & (region <= DEFAULTS.depth_max_range_m)]
    if valid.size < max(12, .40*region.size):
        return None
    near, z, far = np.percentile(valid, (10, 50, 90))
    if far-near > .20:
        return None
    fx, fy = k[0], k[4]
    if not all(math.isfinite(value) for value in k) or min(fx, fy) <= 0:
        return None
    return [float((u-k[2])*z/fx), float((v-k[5])*z/fy), float(z)]


class FrontStandoffDetector(Node):
    def __init__(self):
        super().__init__("front_standoff_detector")
        self.declare_parameter("weights_file", "")
        self.declare_parameter("candidate_limit", 1)
        self.candidateLimit = self.get_parameter("candidate_limit").value
        if not 1 <= self.candidateLimit <= 8:
            raise ValueError("front_standoff_candidate_limit")
        weights = Path(self.get_parameter("weights_file").value)
        if weights.suffix != ".pt" or not weights.is_file():
            raise ValueError("front_standoff_requires_local_pt_weights")
        from ultralytics import YOLO

        self.model = YOLO(str(weights.resolve()), task="detect")
        if self.model.names != {0: "armor"}:
            raise ValueError("front_standoff_requires_armor_weights")
        self.bridge = CvBridge()
        self.pending = None
        qos = QoSProfile(depth=3)
        self.inputs = [
            message_filters.Subscriber(self, Image, DEFAULTS.depth_topic+"/left_rect", qos_profile=qos),
            message_filters.Subscriber(self, Image, DEFAULTS.depth_topic, qos_profile=qos),
            message_filters.Subscriber(self, CameraInfo, DEFAULTS.camera_info_topic, qos_profile=qos),
        ]
        self.sync = message_filters.TimeSynchronizer(self.inputs, 3)
        self.sync.registerCallback(self.onPair)
        self.pub = self.create_publisher(String, "/boom_birds/front_standoff/observation", 1)
        self.annotatedTopic = str(self.declare_parameter(
            "annotated_topic", "/boom_birds/front_standoff/annotated").value)
        self.annotated = (self.create_publisher(Image, self.annotatedTopic, 1)
                          if self.annotatedTopic else None)
        self.create_timer(.02, self.processLatest)

    def onPair(self, left, depth, info):
        self.pending = (left, depth, info)

    def processLatest(self):
        if self.pending is None:
            return
        left, depth, info = self.pending
        self.pending = None
        stamp = info.header.stamp.sec*1_000_000_000 + info.header.stamp.nanosec
        if (stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds-stamp <= 600_000_000
                or any(msg.header.frame_id != DEFAULTS.camera_frame for msg in (left, depth, info))
                or (left.width, left.height) != (info.width, info.height)
                or (depth.width, depth.height) != (info.width, info.height)
                or left.encoding not in ("mono8", "bgr8", "rgb8") or depth.encoding != "32FC1"):
            return
        image = self.bridge.imgmsg_to_cv2(left, desired_encoding="bgr8")
        result, = self.model.predict(image, imgsz=320, conf=.55,
                                     max_det=max(2, self.candidateLimit), verbose=False)
        boxes = result.boxes.xyxy.cpu().numpy()
        point = None
        reason = "no_detection"
        if 0 < len(boxes) <= self.candidateLimit:
            values = self.bridge.imgmsg_to_cv2(depth, desired_encoding="32FC1")
            points = [candidate for box in boxes
                      if (candidate := pointInBox(values, box, info.k)) is not None]
            if self.candidateLimit > 1 and points:
                point, reason = points, "candidates"
            else:
                point = points[0] if points else None
                reason = "ok" if point is not None else "range_unavailable"
        elif len(boxes) > 1:
            reason = "ambiguous_detection"
        self.pub.publish(String(data=json.dumps(
            dict(stamp_ns=stamp, frame_id=info.header.frame_id, point_m=point, reason=reason),
            allow_nan=False)))
        # GUI 预览：把已采用/被拒的框画在同一帧校正左图上，与观测同时间戳。
        if self.annotated is not None:
            shown = latestBoxes(self.candidateLimit, boxes)
            frame = annotate(image, shown, accepted=len(shown) if point is not None and shown else 0)
            message = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            message.header = info.header
            self.annotated.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FrontStandoffDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
