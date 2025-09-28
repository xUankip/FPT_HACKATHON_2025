#!/usr/bin/env python
# -*- coding: utf-8 -*-
import time
import rospy
from std_msgs.msg import Float32, String, Bool
from geometry_msgs.msg import Twist

ALLOWED_STATES = set(['LOCALIZE','NAVIGATE','APPROACH_END'])

class PDController(object):
    def __init__(self):
        # Tham số điều khiển (mặc định lấy từ launch, nhưng sẽ refresh định kỳ)
        self.Kp    = rospy.get_param('~Kp',   1.1)
        self.Kd    = rospy.get_param('~Kd',   0.035)
        self.vmax  = rospy.get_param('~vmax', 0.16)
        self.vmin  = rospy.get_param('~vmin', 0.04)
        self.alpha = rospy.get_param('~alpha',0.8)
        self.ang_limit = rospy.get_param('~ang_limit', 1.2)
        self.err_sign  = rospy.get_param('~err_sign',  1.0)

        # Gating theo valid line
        self.require_valid     = rospy.get_param('~require_valid', True)
        self.valid_timeout_s   = rospy.get_param('~valid_timeout', 0.4)
        self.valid_need_streak = rospy.get_param('~valid_need_streak', 3)

        # “Nudge” tùy chọn (nhúc nhẹ khi đã NAVIGATE nhưng valid yếu)
        self.nudge_enable = rospy.get_param('~nudge_enable', bool(int(rospy.get_param('~nudge_enable', rospy.get_param('/pd/nudge_enable', 0)))))
        self.nudge_v      = rospy.get_param('~nudge_v', 0.035)
        self.nudge_w      = rospy.get_param('~nudge_w', 0.0)

        self.valid        = False
        self.valid_stamp  = 0.0
        self.valid_streak = 0

        self.started  = False
        self.state    = 'IDLE'
        self.e_lp     = 0.0
        self.beta     = 0.6
        self.last_e   = 0.0
        self.last_t   = None
        self.last_err_stamp = 0.0

        self.last_param_refresh = 0.0

        rospy.Subscriber('/line/error',  Float32, self.on_err)
        rospy.Subscriber('/line/valid',  Bool,    self.on_valid)
        rospy.Subscriber('/mission/state', String, self.on_state)
        rospy.Subscriber('/start_flag',   Bool,    self.on_start)

        self.pub_cmd  = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.pub_dbg  = rospy.Publisher('/pd/debug', String, queue_size=10)

        rospy.on_shutdown(self.on_shutdown)
        rospy.loginfo('[PD] ready (Kp=%.3f Kd=%.3f vmax=%.3f vmin=%.3f require_valid=%s)',
                      self.Kp, self.Kd, self.vmax, self.vmin, str(self.require_valid))

    def refresh_params(self):
        now = time.time()
        if now - self.last_param_refresh < 0.5:
            return
        self.last_param_refresh = now
        # đọc “cached” nhanh, thay đổi được trong khi chạy
        self.require_valid     = rospy.get_param('/pd/require_valid', self.require_valid)
        self.valid_timeout_s   = float(rospy.get_param('/pd/valid_timeout', self.valid_timeout_s))
        self.valid_need_streak = int(rospy.get_param('/pd/valid_need_streak', self.valid_need_streak))
        self.err_sign          = float(rospy.get_param('~err_sign', self.err_sign))
        self.nudge_enable      = bool(int(rospy.get_param('/pd/nudge_enable', int(self.nudge_enable))))
        # không spam log

    def on_start(self, msg):
        self.started = bool(msg.data)
        if not self.started:
            self.pub_cmd.publish(Twist())

    def on_state(self, msg):
        self.state = str(msg.data)

    def on_valid(self, msg):
        now = time.time()
        if msg.data:
            self.valid_streak += 1
            self.valid = True
            self.valid_stamp = now
        else:
            self.valid_streak = 0
            self.valid = False
            self.valid_stamp = now

    def on_err(self, msg):
        self.refresh_params()

        self.last_err_stamp = time.time()
        e_raw = float(msg.data) * self.err_sign
        self.e_lp = self.beta * self.e_lp + (1.0 - self.beta) * e_raw
        e = self.e_lp
        t = time.time()
        de = 0.0 if self.last_t is None else (e - self.last_e) / max(1e-3, t - self.last_t)
        ang = self.Kp * e + self.Kd * de
        if ang >  self.ang_limit: ang =  self.ang_limit
        if ang < -self.ang_limit: ang = -self.ang_limit
        v = max(self.vmin, self.vmax * (1.0 - min(1.0, abs(e)) * self.alpha))

        ok_state  = (self.state in ALLOWED_STATES)
        ok_start  = self.started
        ok_vision = (time.time() - self.last_err_stamp) < 0.3

        ok_valid = True
        if self.require_valid:
            ok_valid = (self.valid and
                        (time.time() - self.valid_stamp) < self.valid_timeout_s and
                        self.valid_streak >= self.valid_need_streak)

        # Debug string
        dbg = {
            'state': self.state,
            'ok_state': ok_state,
            'ok_start': ok_start,
            'ok_vision': ok_vision,
            'require_valid': bool(self.require_valid),
            'ok_valid': ok_valid,
            'valid_streak': self.valid_streak,
            'e': round(e,4), 'de': round(de,4),
            'v': round(v,4), 'ang': round(ang,4),
            'nudge': bool(self.nudge_enable),
        }

        cmd = Twist()
        drive = False
        if ok_state and ok_start and ok_vision and ok_valid:
            cmd.linear.x  = v
            cmd.angular.z = -ang  # đổi dấu nếu quay ngược
            drive = True
        else:
            # Tùy chọn nudge rất nhẹ khi đã NAVIGATE nhưng valid không đạt
            if self.nudge_enable and ok_state and ok_start and ok_vision and not ok_valid:
                cmd.linear.x  = self.nudge_v
                cmd.angular.z = self.nudge_w
                dbg['nudge_used'] = True
                drive = True
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

        self.pub_cmd.publish(cmd)
        self.pub_dbg.publish(String(str(dbg)))
        self.last_e, self.last_t = e, t

    def on_shutdown(self):
        try:
            self.pub_cmd.publish(Twist())
        except:
            pass

if __name__ == '__main__':
    rospy.init_node('pd_controller')
    PDController()
    rospy.spin()