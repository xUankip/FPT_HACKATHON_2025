#!/usr/bin/env python
import rospy, cv2, numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Bool

class LineVision:
    def __init__(self):
        self.pub_e  = rospy.Publisher('/line/error',   Float32, queue_size=1)
        self.pub_q  = rospy.Publisher('/line/quality', Float32, queue_size=1)
        self.pub_ix = rospy.Publisher('/event/intersection', Bool, queue_size=1)
        rospy.Subscriber('/camera/image_raw', Image, self.cb, queue_size=1)
        self.hold_ix = rospy.Time.now()

    def cb(self, msg):
        # reconstruct BGR image from raw bytes
        b = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = b.reshape((msg.height, msg.width, 3))
        H, W = bgr.shape[:2]
        roi = bgr[int(H*0.60):H, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        bw = cv2.adaptiveThreshold(gray,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                   cv2.THRESH_BINARY_INV,15,5)
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, np.ones((5,5),np.uint8))
        M = cv2.moments(bw)
        quality = min(1.0, float(cv2.countNonZero(bw)) / (bw.size*0.35))
        if M['m00'] > 1e3:
            cx = int(M['m10']/M['m00']); e = (cx/float(W) - 0.5) * 2.0
        else:
            e, quality = 0.0, 0.0
        self.pub_e.publish(e); self.pub_q.publish(quality)

        cols = np.sum(bw>0, axis=0)
        wide = (cols > (0.20*bw.shape[0])).sum()
        is_ix = (quality>0.2 and wide > W*0.20)
        if is_ix and (rospy.Time.now()-self.hold_ix).to_sec()>0.6:
            self.pub_ix.publish(True); self.hold_ix = rospy.Time.now()

if __name__=='__main__':
    rospy.init_node('vision_line_node'); LineVision(); rospy.spin()
