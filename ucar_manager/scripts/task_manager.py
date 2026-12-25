#!/usr/bin/env python3
"""将任务状态同步到参数服务器，播报由房间和结算节点负责。"""
import rospy
from std_msgs.msg import String


def update_status(msg, field):
    value = msg.data.strip()
    if not value:
        return
    value = value.upper() if field == "room" else value.lower()
    rospy.set_param("/task_status/" + field, value)
    rospy.loginfo("任务状态 %s = %s", field, value)


if __name__ == "__main__":
    rospy.init_node("task_manager")
    for field in ("category", "object1", "object2", "room"):
        rospy.Subscriber("/task_status/" + field, String, update_status, callback_args=field)
    rospy.spin()
