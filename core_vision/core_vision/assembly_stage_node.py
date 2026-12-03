"""Publish advisory assembly stages from ROS camera frames or RTP/H.264."""

import json
from collections import deque
from math import isfinite
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from core_common import topics
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .assembly_models import SmolStageClassifier, YoloStageClassifier


class AssemblyStageNode(Node):
    def __init__(self):
        super().__init__('assembly_stage_node')
        self.receiver = None

    def configure(self):
        backend = self.declare_parameter('backend', 'yolo').value
        model_path = self.declare_parameter('model_path', '').value
        source = self.declare_parameter('source', 'raw').value
        camera_topic = self.declare_parameter('camera_topic', topics.CAMERA_COLOR).value
        udp_port = self.declare_parameter('udp_port', 5002).value
        self.roi = self.declare_parameter('roi', [0.0, 0.0, 1.0, 1.0]).value
        period = self.declare_parameter('period_seconds', 0.5).value
        frames = self.declare_parameter('confirm_frames', 3).value
        if (not model_path or backend not in ('yolo', 'smolvlm2')
                or source not in ('raw', 'compressed', 'udp') or not 1 <= udp_port <= 65535
                or not isfinite(period) or period <= 0 or not 1 <= frames <= 30
                or len(self.roi) != 4):
            raise ValueError('Invalid assembly monitoring parameters')
        left, top, right, bottom = self.roi
        if not (0 <= left < right <= 1 and 0 <= top < bottom <= 1):
            raise ValueError('ROI must be normalized [left, top, right, bottom]')
        model = Path(model_path).expanduser()
        if not model.exists():
            raise ValueError(f'Model path does not exist: {model}')
        self.classifier = (YoloStageClassifier if backend == 'yolo' else SmolStageClassifier)(model)
        self.backend, self.source = backend, source
        self.history = deque(maxlen=frames)
        self.last_confirmed = None
        self.last_frame = None
        self.idle_timeout = max(2.0, period * 2)
        self.publisher = self.create_publisher(String, topics.ASSEMBLY_STAGE, 10)
        if source == 'udp':
            from .assembly_udp import MulticastCamera

            self.receiver = MulticastCamera(None, port=udp_port, unicast=True, codec='h264')
        else:
            if source == 'raw':
                from cv_bridge import CvBridge

                self.bridge = CvBridge()
            self.create_subscription(Image if source == 'raw' else CompressedImage,
                                     camera_topic, self.receive, qos_profile_sensor_data)
        self.create_timer(period, self.process)

    def receive(self, message):
        self.last_frame = (message, monotonic())

    def process(self):
        stage = score = margin = None
        status = 'no_frame'
        try:
            frame = None
            if self.receiver:
                frame = self.receiver.read(timeout=0.01)
            elif self.last_frame:
                message, arrived = self.last_frame
                self.last_frame = None
                if monotonic() - arrived <= self.idle_timeout:
                    if self.source == 'raw':
                        frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
                    else:
                        frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        raise ValueError('Cannot decode camera frame')
            if frame is not None:
                height, width = frame.shape[:2]
                l, t, r, b = self.roi
                region = frame[round(t*height):round(b*height), round(l*width):round(r*width)]
                if not region.size:
                    raise ValueError('Selected ROI is empty')
                stage, score, margin = self.classifier.predict(region, 0.70, 0.04)
                status = 'uncertain'
        except Exception as error:
            status = 'error'
            self.get_logger().warning(f'Assembly inference failed: {error}', throttle_duration_sec=5.0)
        if status in ('no_frame', 'error'):
            self.history.clear()
        else:
            self.history.append(stage)
        confirmed = (stage is not None and len(self.history) == self.history.maxlen
                     and all(value == stage for value in self.history))
        regression = False
        if confirmed:
            status = 'confirmed'
            regression = self.last_confirmed is not None and stage < self.last_confirmed
            self.last_confirmed = stage
        self.publisher.publish(String(data=json.dumps({
            'backend': self.backend, 'status': status,
            'stage': stage if confirmed else None, 'last_confirmed': self.last_confirmed,
            'score': score, 'margin': margin, 'regression': regression,
        }, allow_nan=False)))

    def destroy_node(self):
        if self.receiver:
            self.receiver.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = AssemblyStageNode()
    try:
        node.configure()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
