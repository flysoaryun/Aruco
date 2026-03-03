#!/usr/bin/env python3
"""
USB Camera Capture Node
========================
打开 USB 摄像头显示实时画面, 按 'c' 键拍照保存。
图片按 0.jpg, 1.jpg, 2.jpg ... 顺序保存到指定目录。

参数:
  ~device_id       摄像头设备号, 默认 0
  ~width           图像宽度, 默认 1920
  ~height          图像高度, 默认 1080
  ~fps             帧率, 默认 30
  ~exposure_ms     曝光时间 (ms), 0=自动曝光, 默认 100
  ~save_dir        保存目录, 默认 ~/captures
"""

import rospy
import cv2
import os


class USBCameraCaptureNode:
    def __init__(self):
        rospy.init_node("usb_camera_capture_node", anonymous=False)

        # ── 参数 ─────────────────────────────────────────────────────────
        device_id       = rospy.get_param("~device_id", 0)
        width           = rospy.get_param("~width", 1920)
        height          = rospy.get_param("~height", 1080)
        fps             = rospy.get_param("~fps", 30)
        exposure_ms     = rospy.get_param("~exposure_ms", 100)
        self.save_dir   = rospy.get_param("~save_dir", os.path.expanduser("~/captures"))

        # 创建保存目录
        os.makedirs(self.save_dir, exist_ok=True)

        # 计算起始编号 (接着已有图片继续编号)
        self.img_count = self._get_next_index()

        # ── 打开摄像头 ───────────────────────────────────────────────────
        self.cap = cv2.VideoCapture(device_id)
        if not self.cap.isOpened():
            rospy.logfatal("无法打开摄像头 /dev/video%d", device_id)
            rospy.signal_shutdown("Camera open failed")
            return

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)

        # 设置曝光
        if exposure_ms > 0:
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, exposure_ms)
            rospy.loginfo("手动曝光: %d ms", exposure_ms)
        else:
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 3)
            rospy.loginfo("自动曝光")

        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

        rospy.loginfo("USB 摄像头已打开: /dev/video%d  %dx%d", device_id, actual_w, actual_h)
        rospy.loginfo("保存目录: %s", self.save_dir)
        rospy.loginfo("下一张编号: %d.jpg", self.img_count)
        rospy.loginfo("按 'c' 拍照, 按 'q' 退出")

    def _get_next_index(self):
        """查找目录中已有的最大编号, 返回下一个编号"""
        max_idx = -1
        if os.path.exists(self.save_dir):
            for f in os.listdir(self.save_dir):
                if f.endswith(".jpg"):
                    try:
                        idx = int(os.path.splitext(f)[0])
                        if idx > max_idx:
                            max_idx = idx
                    except ValueError:
                        pass
        return max_idx + 1

    def run(self):
        while not rospy.is_shutdown():
            ret, frame = self.cap.read()
            if not ret:
                rospy.logwarn("读取摄像头帧失败")
                continue

            # 显示画面 (缩放以适应屏幕)
            display = frame.copy()
            h, w = display.shape[:2]
            if w > 1280:
                scale = 1280.0 / w
                display = cv2.resize(display, (int(w * scale), int(h * scale)))

            # 左上角提示文字
            cv2.putText(display, "Press 'c' to capture, 'q' to quit",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(display, "Next: %d.jpg | Saved: %d" % (self.img_count, self.img_count),
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

            cv2.imshow("USB Camera Capture", display)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('c'):
                filename = os.path.join(self.save_dir, "%d.jpg" % self.img_count)
                cv2.imwrite(filename, frame)
                rospy.loginfo("已保存: %s", filename)
                self.img_count += 1

            elif key == ord('q'):
                rospy.loginfo("用户退出")
                break

        self.cap.release()
        cv2.destroyAllWindows()


def main():
    try:
        node = USBCameraCaptureNode()
        node.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == "__main__":
    main()
