#!/usr/bin/env python
import rospy
from sensor_msgs.msg import Image
from jetbot import Camera
import numpy as np

def to_msg_bgr(frame_bgr):
    msg = Image()
    msg.header.stamp = rospy.Time.now()
    msg.height, msg.width = frame_bgr.shape[0], frame_bgr.shape[1]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = msg.width * 3
    msg.data = frame_bgr.tobytes()
    return msg

if __name__ == '__main__':
    rospy.init_node('jetbot_camera')
    pub = rospy.Publisher('/camera/image_raw', Image, queue_size=1)
    width  = rospy.get_param('~width', 640)
    height = rospy.get_param('~height', 480)
    fps    = rospy.get_param('~fps', 30)
    cam = Camera.instance(width=width, height=height)
    rate = rospy.Rate(fps)
    while not rospy.is_shutdown():
        # cam.value là RGB → đổi sang BGR cho encoding 'bgr8'
        rgb = cam.value
        if rgb is not None:
            bgr = rgb[:, :, ::-1].copy()
            pub.publish(to_msg_bgr(bgr))
        rate.sleep()
