#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import time, math, sys
import roslibpy
from jetbot import Robot

LIN_SCALE = float(sys.argv[1]) if len(sys.argv)>1 else 1.0  # cho phép scale nhanh: ./py3_cmdvel_bridge.py 1.2
ANG_SCALE = 1.0

def clip(x, lo, hi): return max(lo, min(hi, x))

def main():
    ros = roslibpy.Ros('localhost', 9090); ros.run()
    robot = Robot()
    armed = False
    last_cmd_t = 0.0
    last_log_t = 0.0
    last_pwm = (0.0, 0.0)

    def on_start(msg):
        nonlocal armed
        armed = bool(msg['data'])
        if not armed:
            robot.stop()

    def on_twist(msg):
        nonlocal last_cmd_t, last_pwm
        if not armed:
            return
        lin = float(msg['linear']['x']) * LIN_SCALE
        ang = float(msg['angular']['z']) * ANG_SCALE
        # mapping đơn giản: vL = v - k*w; vR = v + k*w
        k = 0.6
        vL = clip(lin - k*ang, -1.0, 1.0)
        vR = clip(lin + k*ang, -1.0, 1.0)
        robot.set_motors(vL, vR)
        last_pwm = (vL, vR)
        last_cmd_t = time.time()

    sub_twist = roslibpy.Topic(ros, '/cmd_vel', 'geometry_msgs/Twist'); sub_twist.subscribe(on_twist)
    sub_start = roslibpy.Topic(ros, '/start_flag', 'std_msgs/Bool');    sub_start.subscribe(on_start)

    print('[BRIDGE] ready (deadman=0.5s)')
    try:
        while ros.is_connected:
            now = time.time()
            if armed and (now - last_cmd_t) > 0.5:
                robot.stop()
            if now - last_log_t > 0.2:
                print('[BRIDGE] armed=%s age=%.2f pwm=(%.2f,%.2f)' % (
                    armed, now-last_cmd_t, last_pwm[0], last_pwm[1]))
                last_log_t = now
            time.sleep(0.02)
    finally:
        robot.stop()
        sub_twist.unsubscribe(); sub_start.unsubscribe(); ros.terminate()

if __name__ == '__main__':
    main()