#!/usr/bin/env python3
"""
ArUco Marker Detection ROS Node
================================
参考 maxi_aruco_det_pkg (C++) 重写的 Python 版本。
订阅 RealSense 彩色图像, 检测 ArUco 标记,
发布每个标记相对于相机的 Pose (含 R 和 T).

发布话题:
  /aruco/pose        (geometry_msgs/PoseStamped)     指定 ID 标记的位姿
  ~/markers          (Aruco_detection/ArucoMarkers)  所有检测到的标记
  ~/image_result     (sensor_msgs/Image)             带标注的检测图像
  /tf                (tf2)                           每个标记的 TF 变换
"""

import rospy
import cv2
import numpy as np
import tf2_ros

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TransformStamped
from cv_bridge import CvBridge

from Aruco_detection.msg import ArucoMarker, ArucoMarkers


# ── ArUco 字典映射 (整数ID, 同 C++ 版 getPredefinedDictionary) ────────────────
ARUCO_DICT_MAP = {
    "DICT_4X4_50":       cv2.aruco.DICT_4X4_50,        # 0
    "DICT_4X4_100":      cv2.aruco.DICT_4X4_100,       # 1
    "DICT_4X4_250":      cv2.aruco.DICT_4X4_250,       # 2
    "DICT_4X4_1000":     cv2.aruco.DICT_4X4_1000,      # 3
    "DICT_5X5_50":       cv2.aruco.DICT_5X5_50,        # 4
    "DICT_5X5_100":      cv2.aruco.DICT_5X5_100,       # 5
    "DICT_5X5_250":      cv2.aruco.DICT_5X5_250,       # 6
    "DICT_5X5_1000":     cv2.aruco.DICT_5X5_1000,      # 7
    "DICT_6X6_50":       cv2.aruco.DICT_6X6_50,        # 8
    "DICT_6X6_100":      cv2.aruco.DICT_6X6_100,       # 9
    "DICT_6X6_250":      cv2.aruco.DICT_6X6_250,       # 10
    "DICT_6X6_1000":     cv2.aruco.DICT_6X6_1000,      # 11
    "DICT_7X7_50":       cv2.aruco.DICT_7X7_50,        # 12
    "DICT_7X7_100":      cv2.aruco.DICT_7X7_100,       # 13
    "DICT_7X7_250":      cv2.aruco.DICT_7X7_250,       # 14
    "DICT_7X7_1000":     cv2.aruco.DICT_7X7_1000,      # 15
}


class ArucoDetectionNode:
    def __init__(self):
        rospy.init_node("aruco_detection_node", anonymous=False)

        # ── 读取参数 (兼容参考代码的参数风格) ──────────────────────────────
        dict_name         = rospy.get_param("~aruco_dict", "DICT_5X5_1000")
        self.marker_len   = rospy.get_param("~marker_length", 0.20)      # 米
        image_topic       = rospy.get_param("~image_topic", "/camera/color/image_raw")
        camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/color/camera_info")
        self.camera_frame = rospy.get_param("~camera_frame", "camera_color_optical_frame")
        self.publish_tf   = rospy.get_param("~publish_tf", True)
        self.publish_img  = rospy.get_param("~publish_image", True)
        ecr               = rospy.get_param("~error_correction_rate", 0.0)

        # ── ArUco 字典 ──────────────────────────────────────────────────
        if dict_name not in ARUCO_DICT_MAP:
            rospy.logfatal("不支持的字典: %s, 可选: %s", dict_name, list(ARUCO_DICT_MAP.keys()))
            rospy.signal_shutdown("Invalid dictionary")
            return

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_MAP[dict_name])

        # ── 检测参数 (关键: 降低 errorCorrectionRate 防止误检) ───────────
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.aruco_params.errorCorrectionRate = ecr
        # 角点细化
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params.cornerRefinementWinSize = 5
        self.aruco_params.cornerRefinementMaxIterations = 30
        self.aruco_params.cornerRefinementMinAccuracy = 0.1
        # 自适应阈值
        self.aruco_params.adaptiveThreshWinSizeMin = 3
        self.aruco_params.adaptiveThreshWinSizeMax = 23
        self.aruco_params.adaptiveThreshWinSizeStep = 10
        self.aruco_params.adaptiveThreshConstant = 7
        # 尺寸过滤
        self.aruco_params.minMarkerPerimeterRate = 0.03
        self.aruco_params.maxMarkerPerimeterRate = 4.0
        self.aruco_params.minOtsuStdDev = 5.0
        self.aruco_params.minDistanceToBorder = 3

        rospy.loginfo("ArUco 检测节点启动")
        rospy.loginfo("  字典:       %s", dict_name)
        rospy.loginfo("  标记边长:   %.3f m", self.marker_len)
        rospy.loginfo("  纠错率:     %.2f", ecr)
        rospy.loginfo("  图像话题:   %s", image_topic)
        rospy.loginfo("  相机信息:   %s", camera_info_topic)

        # ── CV Bridge ────────────────────────────────────────────────────
        self.bridge = CvBridge()

        # ── 相机内参 (从 CameraInfo 话题获取) ────────────────────────────
        self.camera_matrix = None
        self.dist_coeffs = None

        # ── 发布者 ───────────────────────────────────────────────────────
        # 兼容参考代码: /aruco/pose 发布指定ID的 PoseStamped
        self.pose_pub    = rospy.Publisher("/aruco/pose", PoseStamped, queue_size=10)
        self.markers_pub = rospy.Publisher("~markers", ArucoMarkers, queue_size=10)
        if self.publish_img:
            self.image_pub = rospy.Publisher("~image_result", Image, queue_size=1)
        if self.publish_tf:
            self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        # ── 订阅 ─────────────────────────────────────────────────────────
        # 先通过一次回调获取相机内参
        self.camera_info_sub = rospy.Subscriber(
            camera_info_topic, CameraInfo, self.camera_info_callback, queue_size=1
        )
        self.image_sub = rospy.Subscriber(
            image_topic, Image, self.image_callback, queue_size=1
        )

        rospy.loginfo("等待图像和相机信息...")

    # ── 相机内参回调 ──────────────────────────────────────────────────────
    def camera_info_callback(self, info_msg):
        self.camera_matrix = np.array(info_msg.K, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(info_msg.D, dtype=np.float64)

    # ── 图像回调 ──────────────────────────────────────────────────────────
    def image_callback(self, img_msg):
        if self.camera_matrix is None:
            return  # 还没收到相机内参, 跳过

        # ROS Image -> OpenCV (copy 防止只读)
        try:
            frame = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8").copy()
        except Exception as e:
            rospy.logwarn("图像转换失败: %s", e)
            return

        # 转灰度 (参考代码同样先转灰度再检测)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # ── ArUco 检测 (使用旧版API, 兼容性好) ──────────────────────────
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray, self.aruco_dict, parameters=self.aruco_params
        )

        # 构建消息
        markers_msg = ArucoMarkers()
        markers_msg.header = img_msg.header

        if ids is not None and len(ids) > 0:
            # 绘制检测到的标记边框
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            # ── 姿态估计 (参考代码使用 estimatePoseSingleMarkers) ────────
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.marker_len, self.camera_matrix, self.dist_coeffs
            )

            for i, marker_id in enumerate(ids.flatten()):
                rvec = rvecs[i]
                tvec = tvecs[i]

                # 绘制坐标轴 (参考代码: drawAxis)
                cv2.drawFrameAxes(
                    frame, self.camera_matrix, self.dist_coeffs,
                    rvec, tvec, self.marker_len * 0.5
                )

                rvec_flat = rvec.flatten()
                tvec_flat = tvec.flatten()

                # 旋转向量 -> 旋转矩阵 -> 四元数 (同参考代码的 Rodrigues + 四元数转换)
                R_mat, _ = cv2.Rodrigues(rvec)
                quat = self.rotation_matrix_to_quaternion(R_mat)

                # ── 发布 PoseStamped (兼容参考代码的 /aruco/pose) ────────
                pose_msg = PoseStamped()
                pose_msg.header.stamp = img_msg.header.stamp
                pose_msg.header.frame_id = self.camera_frame
                pose_msg.pose.position.x = tvec_flat[0]
                pose_msg.pose.position.y = tvec_flat[1]
                pose_msg.pose.position.z = tvec_flat[2]
                pose_msg.pose.orientation.x = quat[0]
                pose_msg.pose.orientation.y = quat[1]
                pose_msg.pose.orientation.z = quat[2]
                pose_msg.pose.orientation.w = quat[3]
                self.pose_pub.publish(pose_msg)

                # ── 构建 ArucoMarker 消息 ────────────────────────────────
                marker_msg = ArucoMarker()
                marker_msg.id = int(marker_id)
                marker_msg.pose = pose_msg.pose
                markers_msg.markers.append(marker_msg)

                # ── 发布 TF ──────────────────────────────────────────────
                if self.publish_tf:
                    t = TransformStamped()
                    t.header.stamp = img_msg.header.stamp
                    t.header.frame_id = self.camera_frame
                    t.child_frame_id = "aruco_marker_%d" % marker_id
                    t.transform.translation.x = tvec_flat[0]
                    t.transform.translation.y = tvec_flat[1]
                    t.transform.translation.z = tvec_flat[2]
                    t.transform.rotation.x = quat[0]
                    t.transform.rotation.y = quat[1]
                    t.transform.rotation.z = quat[2]
                    t.transform.rotation.w = quat[3]
                    self.tf_broadcaster.sendTransform(t)

                # ── 终端日志 ─────────────────────────────────────────────
                rospy.loginfo(
                    "ArUco ID=%d | T=[%.3f, %.3f, %.3f] m | "
                    "R=[%.3f, %.3f, %.3f] rad",
                    marker_id,
                    tvec_flat[0], tvec_flat[1], tvec_flat[2],
                    rvec_flat[0], rvec_flat[1], rvec_flat[2],
                )

        # ── 发布标记消息 ─────────────────────────────────────────────────
        self.markers_pub.publish(markers_msg)

        # ── 仅在检测到标记时发布带标注的图像 ─────────────────────────────
        if self.publish_img and ids is not None and len(ids) > 0:
            try:
                result_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                result_msg.header = img_msg.header
                self.image_pub.publish(result_msg)
            except Exception as e:
                rospy.logwarn("图像发布失败: %s", e)

    # ── 旋转矩阵 -> 四元数 [x, y, z, w] (同参考代码的转换逻辑) ──────────
    @staticmethod
    def rotation_matrix_to_quaternion(R):
        trace = R[0, 0] + R[1, 1] + R[2, 2]
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        return [x, y, z, w]


def main():
    try:
        node = ArucoDetectionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
