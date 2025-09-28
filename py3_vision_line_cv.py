import roslibpy, cv2, numpy as np, time

PIPE = ("nvarguscamerasrc sensor-mode=3 ! "
        "video/x-raw(memory:NVMM), width=640, height=480, framerate=30/1 ! "
        "nvvidconv ! video/x-raw, format=BGRx ! videoconvert ! "
        "video/x-raw, format=BGR ! appsink max-buffers=1 drop=true sync=false")

def open_csi():
    cap = cv2.VideoCapture(PIPE, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        return None
    # warm-up vài khung để nvargus ổn định
    for _ in range(20):
        ok,_ = cap.read()
        if ok: return cap
        time.sleep(0.02)
    cap.release()
    return None

def main():
    ros = roslibpy.Ros('localhost',9090); ros.run()
    pub_e  = roslibpy.Topic(ros,'/line/error','std_msgs/Float32');  pub_e.advertise()
    pub_ix = roslibpy.Topic(ros,'/event/intersection','std_msgs/Bool'); pub_ix.advertise()

    cap = open_csi()
    if cap is None:
        raise RuntimeError("Không mở được CSI qua GStreamer (OpenCV).")

    print("Camera source: CSI (OpenCV+GStreamer, mode=3, 640x480@30)")
    hold_ix = 0.0
    try:
        while ros.is_connected:
            ok, bgr = cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            H,W = bgr.shape[:2]
            roi = bgr[int(H*0.60):H, :]
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            bw = cv2.adaptiveThreshold(gray,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                       cv2.THRESH_BINARY_INV,15,5)
            bw = cv2.morphologyEx(bw,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
            M = cv2.moments(bw); e = 0.0
            if M['m00'] > 1e3:
                cx = int(M['m10']/M['m00']); e = (cx/float(W) - 0.5) * 2.0
            pub_e.publish({'data': float(e)})

            cols = np.sum(bw>0, axis=0)
            wide = (cols > (0.20*bw.shape[0])).sum()
            if wide > W*0.20 and (time.time()-hold_ix) > 0.6:
                pub_ix.publish({'data': True}); hold_ix = time.time()
            time.sleep(0.005)
    finally:
        cap.release(); pub_e.unadvertise(); pub_ix.unadvertise(); ros.terminate()

if __name__=='__main__': main()
