#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_msgs.msg import Bool, String
import os
import subprocess

last_category = None
speech_done_pub = None
category_pub = None
qrcode_content_pub = None
sub = None  # 用于后续注销订阅

def play_audio(category_en):
    base_path = rospy.get_param("~audio_dir", os.path.expanduser("~/ucar_ws/src/speech_command/audio/all"))
    filename = "task_{}.wav".format(category_en.lower())
    filepath = os.path.join(base_path, filename)
    try:
        subprocess.run(["aplay", filepath], check=True, timeout=30)
    except (OSError, subprocess.SubprocessError) as exc:
        rospy.logerr("任务语音播放失败: %s", exc)
        return False
    speech_done_pub.publish(True)
    return True


def callback(data):
    global last_category
    if last_category is not None:
        return
    try:
        frame = bridge.imgmsg_to_cv2(data, "bgr8")
    except Exception as e:
        rospy.logwarn(f"图像转换失败: {e}")
        return

    if frame is None or frame.size == 0:
        rospy.logwarn("接收到空图像，跳过处理")
        return

    frame = cv2.flip(frame, 1)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    h, w = gray.shape[:2]
    if h <= 0 or w <= 0:
        rospy.logwarn("灰度图像尺寸无效，跳过处理")
        return

    try:
        data_str, points, _ = detector.detectAndDecode(gray)
    except Exception as e:
        rospy.logerr(f"二维码检测异常: {e}")
        return

    content_to_info = {
        "Vegetable": u"蔬菜",
        "Fruit": u"水果",
        "Dessert": u"甜品"
    }

    if data_str:
        qrcode_content_pub.publish(String(data=data_str))
        rospy.loginfo(f"已发布二维码原始内容: {data_str}")

        if data_str in content_to_info and data_str != last_category:
            last_category = data_str
            category_pub.publish(String(data=data_str))

            rospy.loginfo(f"[扫码识别] 识别到的物体：{content_to_info[data_str]}")
            rospy.loginfo(f"已设置任务类别为: {data_str}")
            if not play_audio(data_str):
                last_category = None
                return
            # 保留锁存发布者，供稍晚启动的节点获取任务类别。
            if sub is not None:
                sub.unregister()
            if display_output:
                cv2.destroyAllWindows()
            return

    if display_output:
        cv2.imshow("QR Code Scanner", frame)
        cv2.waitKey(1)


def main():
    global speech_done_pub, category_pub, qrcode_content_pub, sub, bridge, detector, display_output
    rospy.init_node("ucar_cam")
    bridge = CvBridge()
    detector = cv2.QRCodeDetector()
    display_output = rospy.get_param("~display_output", False)
    speech_done_pub = rospy.Publisher("/speech_done", Bool, queue_size=1, latch=True)
    category_pub = rospy.Publisher('/task_status/category', String, queue_size=1, latch=True)
    qrcode_content_pub = rospy.Publisher('/qrcode_content', String, queue_size=1, latch=True)

    sub = rospy.Subscriber('/usb_cam/image_raw', Image, callback, queue_size=1, buff_size=2**22)
    rospy.loginfo("二维码识别节点已启动，订阅摄像头图像流...")
    rospy.spin()

if __name__ == '__main__':
    main()
