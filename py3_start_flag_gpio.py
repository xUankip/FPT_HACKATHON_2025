#!/usr/bin/env python3
import roslibpy, time
try:
    import Jetson.GPIO as GPIO
    HAS_GPIO = True
except Exception:
    HAS_GPIO = False

PIN = 18  # chỉnh lại nếu cần

def main():
    ros = roslibpy.Ros('localhost', 9090); ros.run()
    pub = roslibpy.Topic(ros, '/start_flag', 'std_msgs/Bool'); pub.advertise()
    if HAS_GPIO:
        import sys
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        print("Ready for START flag (GPIO or press ENTER)...")
        try:
            while ros.is_connected:
                if GPIO.input(PIN) == GPIO.LOW:
                    pub.publish({'data': True}); print("START (GPIO)!")
                    time.sleep(0.5)
                time.sleep(0.02)
        finally:
            GPIO.cleanup()
    else:
        print("Ready for START flag (press ENTER)...")
        try:
            input()  # nhấn ENTER
            pub.publish({'data': True}); print("START (ENTER)!")
            while ros.is_connected: time.sleep(0.1)
        except KeyboardInterrupt:
            pass
    pub.unadvertise(); ros.terminate()

if __name__=='__main__': main()
