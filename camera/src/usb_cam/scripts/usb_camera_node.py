#!/usr/bin/env python3
"""
USB Camera ROS Publisher
========================
打开 USB 摄像头, 发布图像话题.

参数 (通过 yaml 配置或 rosparam):
  ~device_id       摄像头设备号, 默认 0 (/dev/video0)
  ~width           图像宽度, 默认 1920
  ~height          图像高度, 默认 1080
  ~fps             帧率, 默认 30
  ~exposure_ms     曝光时间 (ms), 0或负数=自动曝光, 默认 100
  ~camera_name     话题前缀, 默认 camera (发布 /<camera_name>/color/image_raw)
  ~camera_frame    坐标系名称, 默认 camera_color_optical_frame
"""

import rospy
import cv2
import numpy as np

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


class USBCameraNode:
    def __init__(self):
        rospy.init_node("usb_camera_node", anonymous=False)

        # ── 参数 ─────────────────────────────────────────────────────────
        device_id       = rospy.get_param("~device_id", 0)
        self.width      = rospy.get_param("~width", 1920)
        self.height     = rospy.get_param("~height", 1080)
        self.fps        = rospy.get_param("~fps", 30)
        self.exposure_ms = rospy.get_param("~exposure_ms", 100)
        camera_name     = rospy.get_param("~camera_name", "camera")
        self.frame_id   = rospy.get_param("~camera_frame", "camera_color_optical_frame")

        # ── 打开摄像头 ───────────────────────────────────────────────────
        self.cap = cv2.VideoCapture(device_id)
        if not self.cap.isOpened():
            rospy.logfatal("无法打开摄像头 /dev/video%d", device_id)
            rospy.signal_shutdown("Camera open failed")
            return

        # 设置分辨率和帧率
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)

        # 设置曝光
        self._set_exposure(self.exposure_ms)

        # 读取实际参数
        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        actual_exp = self.cap.get(cv2.CAP_PROP_EXPOSURE)

        rospy.loginfo("USB 摄像头已打开: /dev/video%d", device_id)
        rospy.loginfo("  分辨率:   %dx%d", actual_w, actual_h)
        rospy.loginfo("  帧率:     %.1f fps", actual_fps)
        if self.exposure_ms > 0:
            rospy.loginfo("  曝光:     %d ms (手动)", self.exposure_ms)
        else:
            rospy.loginfo("  曝光:     自动")
        rospy.loginfo("  曝光原始值: %s", actual_exp)

        self.width = actual_w
        self.height = actual_h

        # ── 发布者 ─────────────────────────────────────────────────────────
        image_topic = "/%s/color/image_raw" % camera_name
        info_topic  = "/%s/color/camera_info" % camera_name

        self.image_pub = rospy.Publisher(image_topic, Image, queue_size=1)
        self.info_pub  = rospy.Publisher(info_topic, CameraInfo, queue_size=1)

        self.bridge = CvBridge()

        # ── 构建默认 CameraInfo (未标定, 使用估计值) ─────────────────────
        self.camera_info = self._build_camera_info()

        rospy.loginfo("发布话题: %s", image_topic)
        rospy.loginfo("发布话题: %s", info_topic)

    def _set_exposure(self, exposure_ms):
        """设置曝光时间"""
        if exposure_ms > 0:
            # 关闭自动曝光
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)  # 1=手动, 3=自动
            # OpenCV V4L2 曝光值单位通常为 0.1ms, 不同摄像头可能不同
            # 先尝试直接设毫秒值
            self.cap.set(cv2.CAP_PROP_EXPOSURE, exposure_ms)
            rospy.loginfo("设置手动曝光: %d ms", exposure_ms)
        else:
            # 自动曝光
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)
            rospy.loginfo("设置自动曝光")

    def _build_camera_info(self):
        """构建默认 CameraInfo 消息"""
        info = CameraInfo()
        info.width = self.width
        info.height = self.height
        info.distortion_model = "plumb_bob"

        # 估计焦距 (假设 FOV ~60°)
        fx = self.width * 0.8
        fy = self.width * 0.8
        cx = self.width / 2.0
        cy = self.height / 2.0

        info.K = [fx, 0, cx,
                  0, fy, cy,
                  0,  0,  1]

        info.D = [0.0, 0.0, 0.0, 0.0, 0.0]

        info.R = [1, 0, 0,
                  0, 1, 0,
                  0, 0, 1]

        info.P = [fx, 0, cx, 0,
                  0, fy, cy, 0,
                  0,  0,  1, 0]

        return info

    def run(self):
        rate = rospy.Rate(self.fps)

        while not rospy.is_shutdown():
            ret, frame = self.cap.read()
            if not ret:
                rospy.logwarn("读取摄像头帧失败")
                continue

            stamp = rospy.Time.now()

            # 发布图像
            try:
                img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                img_msg.header.stamp = stamp
                img_msg.header.frame_id = self.frame_id
                self.image_pub.publish(img_msg)
            except Exception as e:
                rospy.logwarn("图像发布失败: %s", e)
                continue

            # 发布 CameraInfo
            self.camera_info.header.stamp = stamp
            self.camera_info.header.frame_id = self.frame_id
            self.info_pub.publish(self.camera_info)

            rate.sleep()

        self.cap.release()


def main():
    try:
        node = USBCameraNode()
        node.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
