import os, time, rospy
from std_msgs.msg import Bool

USE_GPIO = os.environ.get('USE_GPIO','1') == '1'
PIN = int(os.environ.get('START_PIN','18'))  # BCM pin; nút kéo xuống GND

if USE_GPIO:
    try:
        import Jetson.GPIO as GPIO
        GPIO.setmode(GPIO.BCM); GPIO.setup(PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    except Exception as e:
        rospy.logwarn("GPIO init failed, fallback to keyboard. Err: %s", e)
        USE_GPIO = False

def main():
    pub = rospy.Publisher('/start_flag', Bool, queue_size=1)
    rospy.init_node('start_flag_gpio')
    rospy.loginfo("Waiting for START flag... (GPIO=%s, PIN=%d)", str(USE_GPIO), PIN)
    while not rospy.is_shutdown():
        trig = False
        if USE_GPIO:
            trig = (not GPIO.input(PIN))
        else:
            # fallback: ENTER trong console để start
            import sys, select
            if select.select([sys.stdin], [], [], 0.05)[0]:
                sys.stdin.readline()
                trig = True
        if trig:
            pub.publish(True)
            rospy.loginfo("START!")
            time.sleep(1.0)
            pub.publish(False)
            time.sleep(1.0)
        time.sleep(0.01)

if __name__=='__main__':
    main()
