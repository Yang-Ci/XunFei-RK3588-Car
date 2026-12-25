#!/usr/bin/env python3
import os
import subprocess
from threading import Lock

import rospy
from std_msgs.msg import Bool, String


CATEGORY_ITEMS = {
    "fruit": {"apple", "banana", "watermelon"},
    "vegetable": {"tomato", "potato", "pepper"},
    "dessert": {"milk", "cake", "coke"},
}


def final_audio(directory, category, first, second):
    items = CATEGORY_ITEMS.get(category, set())
    if first not in items or second not in items or first == second:
        return None
    # 仓库中的甜点录音使用 milk_cake 和 milk_coke 顺序。
    for a, b in ((first, second), (second, first)):
        path = os.path.join(directory, f"final_{category}_{a}_{b}.wav")
        if os.path.isfile(path):
            return path
    return None


class FinalAnnouncer:
    def __init__(self):
        self.audio_dir = rospy.get_param("~audio_dir", os.path.expanduser("~/ucar_ws/src/speech_command/audio/all"))
        self.state = {}
        self.lock = Lock()
        self.announced = False
        self.done = rospy.Publisher("/speech_done", Bool, queue_size=1)
        for field in ("category", "object1", "object2"):
            rospy.Subscriber("/task_status/" + field, String, self.update, callback_args=field)

    def update(self, msg, field):
        with self.lock:
            if self.announced:
                return
            self.state[field] = msg.data.strip().lower()
            if len(self.state) != 3:
                return
            path = final_audio(self.audio_dir, self.state["category"],
                               self.state["object1"], self.state["object2"])
            if not path:
                rospy.logwarn("物品组合无效或缺少结算音频 %s", self.state)
                return
            self.announced = True

        try:
            subprocess.run(["aplay", path], check=True, timeout=30)
        except (OSError, subprocess.SubprocessError) as exc:
            rospy.logerr("结算播报失败: %s", exc)
            with self.lock:
                self.announced = False
            return
        self.done.publish(True)


if __name__ == "__main__":
    rospy.init_node("final_object")
    FinalAnnouncer()
    rospy.spin()
