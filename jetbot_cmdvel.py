#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
from geometry_msgs.msg import Twist
from jetbot import Robot

class Bridge:
    def __init__(self):
        self.r = Robot()
        self.k_lin = rospy.get_param('~k_lin', 3.0)
        self.k_ang = rospy.get_param('~k_ang', 1.2)
        self.last = rospy.Time.now()
        rospy.Subscriber('/cmd_vel', Twist, self.cb, queue_size=1)
        rospy.Timer(rospy.Duration(0.6), self.wd)

    def cb(self, m):
        vx, wz = m.linear.x, m.angular.z
        l = max(-1.0, min(1.0, self.k_lin*vx - self.k_ang*wz))
        r = max(-1.0, min(1.0, self.k_lin*vx + self.k_ang*wz))
        self.r.set_motors(l, r)
        self.last = rospy.Time.now()

    def wd(self, _):
        if (rospy.Time.now() - self.last).to_sec() > 0.7:
            self.r.stop()

if __name__ == '__main__':
    rospy.init_node('jetbot_cmdvel'); Bridge(); rospy.spin()
