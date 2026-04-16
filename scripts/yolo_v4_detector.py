#!/usr/bin/env python3

import os
import sys

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String
from yolov4 import Detector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from states import normalise_label

PERSON_CONFIDENCE_THRESHOLD = 0.6


class YoloV4DetectorNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.image_topic = rospy.get_param("~image_topic", "/camera/image")
        self.detections_topic = rospy.get_param("~detections_topic", "/part4/detections")
        self.conf_threshold = rospy.get_param("~yolo_confidence", 0.25)
        self.detection_hz = float(rospy.get_param("~detection_hz", 3.0))

        self.gpu_id = rospy.get_param("~gpu_id", 0)
        self.cfg_path = rospy.get_param("~yolo_cfg", "/opt/darknet/cfg/yolov4.cfg")
        self.weights_path = rospy.get_param("~yolo_weights", "/opt/darknet/yolov4.weights")
        self.lib_darknet_path = rospy.get_param("~lib_darknet_path", "/opt/darknet/libdarknet.so")
        meta_path = "/opt/darknet/cfg/coco.data"
        self.coco_data = rospy.get_param("~meta_path", meta_path)

        self.latest_image = None
        self.latest_image_stamp = rospy.Time(0)
        self.last_processed_stamp = rospy.Time(0)
        self.pub = rospy.Publisher(self.detections_topic, String, queue_size=1)
        rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1)
        try:
            os.chdir("/opt/darknet")
        except OSError:
            pass
        self.detector = Detector(
            self.cfg_path,
            self.weights_path,
            self.coco_data,
            self.lib_darknet_path,
            1,
            int(self.gpu_id),
        )
        period = 1.0 / self.detection_hz if self.detection_hz > 0.0 else 0.33
        self.timer = rospy.Timer(rospy.Duration(period), self.process_latest_image)

    def image_cb(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        except CvBridgeError as exc:
            rospy.loginfo_throttle(5.0, "Could not convert image from %s: %s", self.image_topic, exc)
            return
        self.latest_image_stamp = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()

    def process_latest_image(self, _event):
        if self.latest_image is None or self.latest_image_stamp == self.last_processed_stamp:
            return
        self.last_processed_stamp = self.latest_image_stamp
        self.pub.publish(String(data=",".join(self.detect_image(self.latest_image.copy()))))

    def detect_image(self, image):
        resized = cv2.resize(image, (self.detector.network_width(), self.detector.network_height()))
        detections = self.detector.perform_detect(
            image_path_or_buf=resized,
            thresh=float(self.conf_threshold),
            show_image=False,
        )

        best_confidence = {}
        for detection in detections:
            label = normalise_label(detection.class_name)
            confidence = float(getattr(detection, "confidence", getattr(detection, "class_confidence", 1.0)))
            if confidence < self.conf_threshold:
                continue
            if label == "person" and confidence < PERSON_CONFIDENCE_THRESHOLD:
                continue
            if confidence > best_confidence.get(label, 0.0):
                best_confidence[label] = confidence

        return [
            label
            for label, _confidence in sorted(
                best_confidence.items(),
                key=lambda item: (-item[1], item[0]),
            )
        ]

if __name__ == "__main__":
    rospy.init_node("yolo_v4_detector")
    YoloV4DetectorNode()
    rospy.spin()
