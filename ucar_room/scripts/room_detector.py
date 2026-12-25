#!/usr/bin/env python3
# coding=utf-8

import rospy
import json
import os
import subprocess
from std_msgs.msg import String, Bool

# 分类信息（与任务类别匹配）
category_to_objects = {
    "fruit": ["apple", "banana", "watermelon"],
    "vegetable": ["tomato", "potato", "pepper"],
    "dessert": ["milk", "cake", "coke"]
}

class RoomDetector:
    def __init__(self):
        rospy.init_node("room_detector")
        self.category = None
        self.detected_object2 = None
        self.detected_room = None

        self.update_pub = rospy.Publisher("/task_update", String, queue_size=10)
        self.status = {
            key: rospy.Publisher("/task_status/" + key, String, queue_size=1, latch=True)
            for key in ("room", "object2")
        }
        self.audio_done_pub = rospy.Publisher("/audio_played_done", Bool, queue_size=10)
        self.audio_dir = rospy.get_param("~audio_dir", os.path.expanduser("~/ucar_ws/src/speech_command/audio/all"))
        self.audio_files = {room: f"sim_{room}.wav" for room in ("A", "B", "C")}

        self.sub_category = rospy.Subscriber(
            "/task_status/category",  # 任务类别话题
            String,
            self.category_cb
        )
        self.sub_detection = rospy.Subscriber(
            "/sim_detected",  # 识别结果话题
            String,
            self.detection_cb
        )
        
        # 订阅C++节点发送的音频播放指令
        self.sub_audio_command = rospy.Subscriber(
            "/play_audio_command",
            String,
            self.audio_command_cb
        )

        rospy.loginfo("【room_detector】初始化完成，等待指令...")
        rospy.loginfo(f"音频文件目录: {self.audio_dir}")
        rospy.spin()

    def category_cb(self, msg):
        self.category = msg.data.strip().lower()
        rospy.loginfo(f"当前任务类别: {self.category}")

    def detection_cb(self, msg):
        if not self.category:
            rospy.logwarn("未接收任务类别，忽略识别结果")
            return

        try:
            data = json.loads(msg.data)
            room = data.get("room", "").upper()
            detected_objects = [x.lower() for x in data.get("objects", [])]

            # 处理房间信息
            if room and room != self.detected_room:
                self.detected_room = room
                self.publish_update("room", room)

            # 处理物体信息
            for obj in detected_objects:
                if obj in category_to_objects.get(self.category, []):
                    if obj != self.detected_object2:
                        self.detected_object2 = obj
                        self.publish_update("object2", obj)
                    break

        except json.JSONDecodeError:
            rospy.logerr("识别结果不是有效的JSON格式")
        except Exception as e:
            rospy.logerr(f"解析识别结果失败: {str(e)}")

    # 处理C++节点发送的音频播放指令
    def audio_command_cb(self, msg):
        command = msg.data.strip().upper()
        if command in ["A", "B", "C"]:
            rospy.loginfo(f"收到音频播放指令: {command}")
            # 播放对应的音频文件
            self.play_audio(command)
        else:
            rospy.logwarn(f"收到无效的音频播放指令: {command}")

    def play_audio(self, audio_key):
        """播放指定音频文件并发送完成反馈"""
        path = os.path.join(self.audio_dir, self.audio_files[audio_key])
        try:
            subprocess.run(["aplay", path], check=True, timeout=30)
        except (OSError, subprocess.SubprocessError) as exc:
            rospy.logerr("房间播报失败: %s", exc)
        finally:
            # 此信号表示处理结束，保留原有的失败后继续导航行为。
            self.audio_done_pub.publish(Bool(True))

    def publish_update(self, key, value):
        msg = json.dumps({"key": key, "value": value})
        self.status[key].publish(value)
        self.update_pub.publish(msg)
        rospy.loginfo(f"发布任务更新: {key} = {value}")

if __name__ == "__main__":
    RoomDetector()
