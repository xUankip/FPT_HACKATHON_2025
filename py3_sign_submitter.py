#!/usr/bin/env python3
import os, json, time, requests, roslibpy

BASE = os.environ.get('API_BASE', 'https://hackathon2025-dev.fpt.edu.vn')
TOKEN = os.environ.get('TEAM_TOKEN', '')
MAPT  = os.environ.get('MAP_TYPE', 'map_z')

def main():
    ros = roslibpy.Ros('localhost', 9090); ros.run()
    pub_stat = roslibpy.Topic(ros, '/sign/submit_status', 'std_msgs/String'); pub_stat.advertise()

    def do_submit(msg):
        out = {'status': 599}
        try:
            data = json.loads(msg['data'])  # {"node_id":"B3","text":"LEFT"}
            payload = {'text': data['text'], 'node_id': data['node_id'],
                       'token': TOKEN, 'map_type': MAPT}
            ok = False
            for i in range(3):
                try:
                    r = requests.post(BASE + '/api/sign-submissions/submit/', json=payload, timeout=2.0)
                    out = {'node_id': data['node_id'], 'status': r.status_code, 'retry': i}
                    ok = True; break
                except Exception as ex:
                    time.sleep(0.6*(i+1))
            if not ok: out.update({'error':'request failed'})
        except Exception as e:
            out.update({'error': str(e)[:120]})
        pub_stat.publish({'data': json.dumps(out)})

    sub = roslibpy.Topic(ros, '/sign/submit', 'std_msgs/String'); sub.subscribe(do_submit)
    print('Sign submitter ready:', BASE, MAPT)
    try:
        while ros.is_connected: time.sleep(0.1)
    finally:
        sub.unsubscribe(); pub_stat.unadvertise(); ros.terminate()

if __name__ == '__main__':
    main()
