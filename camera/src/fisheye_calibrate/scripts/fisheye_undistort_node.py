#!/usr/bin/env python3
"""
ROS1 鱼眼去畸变节点
  - 订阅: /camera/color/image_raw        (sensor_msgs/Image)
  - 发布: /camera/image_undistorted       (sensor_msgs/Image)
  - 发布: /camera/color/camera_info       (sensor_msgs/CameraInfo)  ← 与 RealSense 一致
  - 使用 Kannala-Brandt (KB) 鱼眼模型 + OpenCV fisheye 去畸变

参数 (通过 yaml 配置或 rosparam):
  ~calib_file         标定 YAML 文件路径
  ~focal_scale        去畸变焦距缩放比, 默认 0.4
  ~out_width          输出图像宽度, 0=与输入相同 (默认 0)
  ~out_height         输出图像高度, 0=与输入相同 (默认 0)
  ~image_topic        输入图像话题, 默认 /camera/color/image_raw
  ~output_topic       输出图像话题, 默认 /camera/image_undistorted
  ~camera_info_topic  去畸变后针孔内参话题, 默认 /camera/color/camera_info (同 RealSense)
  ~camera_frame       坐标系名称, 默认 camera_color_optical_frame
"""

import os

import cv2
import numpy as np
import yaml

import rospy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


def load_fisheye_calib(yaml_path):
    """从 YAML 文件加载鱼眼标定参数，返回 K (3x3), D (4x1), image_size (w, h)"""
    with open(yaml_path, "r") as f:
        raw = f.read()

    # OpenCV 的 %YAML:1.0 指令 PyYAML 不认识，跳过第一行
    lines = raw.split("\n")
    if lines[0].startswith("%YAML"):
        raw = "\n".join(lines[1:])

    data = yaml.safe_load(raw)

    w = data["image_width"]
    h = data["image_height"]

    intr = data["intrinsics"]
    K = np.array([
        [intr["fx"], 0.0,        intr["cx"]],
        [0.0,        intr["fy"], intr["cy"]],
        [0.0,        0.0,        1.0],
    ], dtype=np.float64)

    dist = data["distortion_coefficients"]
    D = np.array([
        [dist["k1"]],
        [dist["k2"]],
        [dist["k3"]],
        [dist["k4"]],
    ], dtype=np.float64)

    return K, D, (w, h)


class FisheyeUndistortNode:
    def __init__(self):
        rospy.init_node("fisheye_undistort_node", anonymous=False)

        # ── 参数 ─────────────────────────────────────────────────────────
        calib_file        = rospy.get_param("~calib_file", "fisheye_calib.yaml")
        focal_scale       = rospy.get_param("~focal_scale", 0.4)
        self.out_width    = rospy.get_param("~out_width", 0)    # 0 = 与输入相同
        self.out_height   = rospy.get_param("~out_height", 0)   # 0 = 与输入相同
        image_topic       = rospy.get_param("~image_topic", "/camera/color/image_raw")
        output_topic      = rospy.get_param("~output_topic", "/camera/image_undistorted")
        camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/color/camera_info")
        self.frame_id     = rospy.get_param("~camera_frame", "camera_color_optical_frame")

        # ── 加载标定参数 ─────────────────────────────────────────────────
        if not os.path.isabs(calib_file):
            # 如果不是绝对路径，在包目录下的 config/ 中查找
            import rospkg
            try:
                pkg_path = rospkg.RosPack().get_path("fisheye_calibrate")
                calib_file = os.path.join(pkg_path, "config", calib_file)
            except Exception:
                pass

        self.K, self.D, self.calib_size = load_fisheye_calib(calib_file)
        calib_w, calib_h = self.calib_size

        rospy.loginfo("加载标定文件: %s", calib_file)
        rospy.loginfo("  标定分辨率: %dx%d", calib_w, calib_h)
        rospy.loginfo("  K = [[%.4f, 0, %.4f], [0, %.4f, %.4f]]",
                       self.K[0, 0], self.K[0, 2], self.K[1, 1], self.K[1, 2])
        rospy.loginfo("  D = [%.6e, %.6e, %.6e, %.6e]",
                       self.D[0, 0], self.D[1, 0], self.D[2, 0], self.D[3, 0])
        rospy.loginfo("  focal_scale = %.2f", focal_scale)

        self.focal_scale = focal_scale
        self.bridge = CvBridge()

        # 映射表缓存（首帧时根据实际分辨率初始化）
        self.map1 = None
        self.map2 = None
        self.new_K = None
        self.current_size = None  # (w, h)

        # ── 发布者 ───────────────────────────────────────────────────────
        self.image_pub = rospy.Publisher(output_topic, Image, queue_size=1)
        # 去畸变后的针孔内参, topic 名与 RealSense 一致: /camera/color/camera_info
        self.info_pub = rospy.Publisher(camera_info_topic, CameraInfo, queue_size=1)

        # ── 订阅 ─────────────────────────────────────────────────────────
        self.image_sub = rospy.Subscriber(
            image_topic, Image, self.image_callback, queue_size=1, buff_size=2**24
        )

        self.frame_count = 0
        rospy.loginfo("鱼眼去畸变节点启动")
        rospy.loginfo("  订阅: %s", image_topic)
        rospy.loginfo("  发布图像: %s", output_topic)
        rospy.loginfo("  发布内参: %s (与 RealSense 格式一致)", camera_info_topic)

    def _init_undistort_map(self, img_w, img_h):
        """根据实际图像分辨率初始化去畸变映射表（自动缩放内参）"""
        calib_w, calib_h = self.calib_size

        # 如果实际分辨率与标定分辨率不同，按比例缩放内参
        if img_w != calib_w or img_h != calib_h:
            sx = img_w / calib_w
            sy = img_h / calib_h
            K_scaled = self.K.copy()
            K_scaled[0, 0] *= sx  # fx
            K_scaled[1, 1] *= sy  # fy
            K_scaled[0, 2] *= sx  # cx
            K_scaled[1, 2] *= sy  # cy
            rospy.logwarn(
                "图像分辨率 (%dx%d) 与标定分辨率 (%dx%d) 不同，已自动缩放内参",
                img_w, img_h, calib_w, calib_h
            )
        else:
            K_scaled = self.K.copy()

        # 确定输出分辨率
        out_w = self.out_width if self.out_width > 0 else img_w
        out_h = self.out_height if self.out_height > 0 else img_h
        self.output_size = (out_w, out_h)

        # 计算去畸变后的新内参
        new_K = np.eye(3, dtype=np.float64)
        new_K[0, 0] = K_scaled[0, 0] * self.focal_scale  # fx
        new_K[1, 1] = K_scaled[1, 1] * self.focal_scale  # fy
        new_K[0, 2] = out_w / 2.0   # cx 居中于输出图像
        new_K[1, 2] = out_h / 2.0   # cy 居中于输出图像
        self.new_K = new_K

        self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
            K_scaled, self.D, np.eye(3), new_K, (out_w, out_h), cv2.CV_16SC2
        )
        self.current_size = (img_w, img_h)
        rospy.loginfo("去畸变映射表已初始化: 输入 %dx%d → 输出 %dx%d, focal_scale=%.2f",
                       img_w, img_h, out_w, out_h, self.focal_scale)

    def image_callback(self, msg):
        # ROS Image -> OpenCV
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logwarn("图像转换失败: %s", e)
            return

        h, w = img.shape[:2]

        # 首帧或分辨率变化时重新初始化映射表
        if self.map1 is None or self.current_size != (w, h):
            self._init_undistort_map(w, h)

        # 去畸变
        undistorted = cv2.remap(
            img, self.map1, self.map2,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )

        # 发布去畸变图像
        try:
            out_msg = self.bridge.cv2_to_imgmsg(undistorted, encoding="bgr8")
            out_msg.header = msg.header
            self.image_pub.publish(out_msg)
        except Exception as e:
            rospy.logwarn("图像发布失败: %s", e)
            return

        # 发布去畸变后的 CameraInfo
        out_w, out_h = self.output_size
        info = CameraInfo()
        info.header = msg.header
        info.width = out_w
        info.height = out_h
        info.distortion_model = "plumb_bob"
        info.D = [0.0, 0.0, 0.0, 0.0, 0.0]  # 去畸变后无畸变

        nk = self.new_K
        info.K = [nk[0, 0], 0.0,     nk[0, 2],
                  0.0,      nk[1, 1], nk[1, 2],
                  0.0,      0.0,      1.0]

        info.R = [1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0]

        info.P = [nk[0, 0], 0.0,     nk[0, 2], 0.0,
                  0.0,      nk[1, 1], nk[1, 2], 0.0,
                  0.0,      0.0,      1.0,      0.0]

        self.info_pub.publish(info)

        self.frame_count += 1
        if self.frame_count % 100 == 0:
            rospy.loginfo("已处理 %d 帧", self.frame_count)


def main():
    try:
        node = FisheyeUndistortNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
