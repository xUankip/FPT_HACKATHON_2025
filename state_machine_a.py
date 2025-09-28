#!/usr/bin/env python
# -*- coding: utf-8 -*-
import json, time
import rospy
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist

"""
States:
- WAIT_START   : chờ /start_flag=True
- WAIT_MAP     : đã START nhưng chưa có map/plan
- LOCALIZE     : chạy chậm, bám line tới giao lộ đầu tiên để xác định hướng/node
- NAVIGATE     : đi theo kế hoạch (turns[])
- APPROACH_END : hết turns, tiến tới đích
- FINISHING    : dừng trong 5s
- FINISHED     : kết thúc
"""

class AState(object):
    def __init__(self):
        self.started = False
        self.plan    = None             # {'path':[node...], 'turns':[...], 'start':id, 'goal':id}
        self.turn_idx = 0
        self.localized = False          # đã qua giao lộ đầu tiên
        self.at_end  = False
        self.end_time = None

        self.cur_node = None            # cập nhật khi đi qua giao lộ
        self.cur_dir  = None            # hướng hiện tại (nếu planner có trả về)

        # subs / pubs
        rospy.Subscriber('/start_flag', Bool, self.on_flag)
        rospy.Subscriber('/plan/path',  String, self.on_plan)
        rospy.Subscriber('/event/intersection', Bool, self.on_ix)
        rospy.Subscriber('/line/valid', Bool, self.on_line_valid)

        self.pub_state = rospy.Publisher('/mission/state', String, queue_size=1, latch=True)
        self.pub_next  = rospy.Publisher('/plan/next_turn', String, queue_size=1)
        self.pub_mlog  = rospy.Publisher('/mission/log', String, queue_size=10)
        self.cmd       = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

        self.line_valid = False
        self.last_ix_t  = 0.0

        self.set_state('WAIT_START')

    def set_state(self, st):
        self.pub_state.publish(st)
        rospy.loginfo('[STATE] %s', st)

    # --- Callbacks ---
    def on_flag(self, msg):
        self.started = bool(msg.data)
        if self.started:
            # reset mission
            self.turn_idx = 0
            self.localized = False
            self.at_end = False
            self.end_time = None
            self.cur_node = None
            if self.plan:
                self.set_state('LOCALIZE')   # luôn localize nhẹ trước để “khóa” line + node đầu
                self.mlog('START: plan ready, entering LOCALIZE')
            else:
                self.set_state('WAIT_MAP')
                self.mlog('START: waiting map/plan')
        else:
            self.set_state('WAIT_START')
            self.cmd.publish(Twist())  # stop ngay khi hạ cờ

    def on_plan(self, msg):
        try:
            self.plan = json.loads(msg.data)
        except Exception as e:
            rospy.logwarn('plan parse error: %s', e)
            self.plan = None
            return

        self.turn_idx = 0
        if self.started:
            # nếu đã START -> chuyển LOCALIZE ngay (để xe còn di chuyển tới giao lộ đầu)
            self.set_state('LOCALIZE')
            self.mlog('PLAN ready: entering LOCALIZE')
        else:
            self.set_state('WAIT_START')
            self.mlog('PLAN ready: waiting START')

    def on_line_valid(self, msg):
        self.line_valid = bool(msg.data)

    def on_ix(self, _msg):
        # giao lộ
        now = time.time()
        if now - self.last_ix_t < 0.4:
            return     # debounce trong SM
        self.last_ix_t = now

        if not self.started:
            return

        if not self.localized:
            # Lần đầu qua giao lộ -> coi là “đặt chân vào node đầu”
            self.localized = True
            self.cur_node = (self.plan['path'][0] if self.plan and self.plan.get('path') else None)
            self.set_state('NAVIGATE')
            self.mlog('LOCALIZED at first intersection; switching to NAVIGATE')
            # Không publish turn tại node 0, đợi bước kế tiếp
            return

        # NAVIGATE: mỗi lần đến giao lộ -> publish turn tiếp theo
        if not self.plan or 'turns' not in self.plan:
            return

        turns = self.plan['turns']
        if self.turn_idx < len(turns):
            t = turns[self.turn_idx]
            self.pub_next.publish(t)
            self.mlog('AT NODE %s -> TURN %s (idx=%d/%d)' % (
                str(self.cur_node), t, self.turn_idx+1, len(turns)))
            self.turn_idx += 1

            if self.turn_idx == len(turns):
                self.set_state('APPROACH_END')
                self.mlog('All turns consumed -> APPROACH_END')
        else:
            # đã hết turn nhưng vẫn gặp giao lộ -> sắp tới đích
            self.set_state('APPROACH_END')

    # --- Logging helper ---
    def mlog(self, text):
        self.pub_mlog.publish(text)
        rospy.loginfo('[MISSION] %s', text)

    # --- runtime ---
    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            st = rospy.wait_for_message('/mission/state', String, timeout=0.001).data if False else None

            if self.pub_state is None:
                pass

            # FINISHING → FINISHED
            if self.at_end and self.end_time is None:
                self.set_state('FINISHING')
                self.cmd.publish(Twist())  # stop hẳn
                self.end_time = time.time()
            if self.end_time and (time.time() - self.end_time) >= 5.0:
                self.set_state('FINISHED')

            rate.sleep()

if __name__ == '__main__':
    rospy.init_node('state_machine_a')
    AState().spin()