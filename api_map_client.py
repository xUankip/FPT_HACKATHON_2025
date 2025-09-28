#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Fetch map from API with retry. Publishes latched /api/map_raw (std_msgs/String).
Params:
 - ~api_base (default from env API_BASE)
 - ~map_type (default from env MAP_TYPE)
 - env TEAM_TOKEN (required when API is open)
"""
import os, time, json
import rospy
from std_msgs.msg import String

try:
    # Py2
    import urllib2 as _url
except Exception:
    # Py3 fallback if needed
    import urllib.request as _url


def fetch_json(url, timeout=3):
    req = _url.Request(url)
    resp = _url.urlopen(req, timeout=timeout)
    data = resp.read()
    if not isinstance(data, str):
        data = data.decode('utf-8')
    return data


def main():
    rospy.init_node('api_client')
    api_base = rospy.get_param('~api_base', os.environ.get('API_BASE',
                                'https://hackathon2025-dev.fpt.edu.vn'))
    map_type = rospy.get_param('~map_type', os.environ.get('MAP_TYPE', 'map_z'))
    token    = os.environ.get('TEAM_TOKEN', '')
    pub = rospy.Publisher('/api/map_raw', String, queue_size=1, latch=True)

    url = '{}/api/maps/get_active_map/?token={}&map_type={}'.format(api_base, token, map_type)
    rospy.loginfo('api_client: base=%s map_type=%s', api_base, map_type)

    # Try once per 2s until success; also republish the last good map
    last = None
    rate = rospy.Rate(0.5)
    while not rospy.is_shutdown():
        try:
            data = fetch_json(url, timeout=3)
            # Sanity check
            j = json.loads(data)
            if 'nodes' in j and 'edges' in j:
                pub.publish(String(data=data))
                last = data
                rospy.loginfo('map loaded (%s)', map_type)
                break
            else:
                rospy.logwarn('map missing nodes/edges, waiting...')
        except Exception as e:
            rospy.logwarn('API map fail: %s; waiting for local /api/map_raw...', e)
        rate.sleep()

    # Keep alive (no-op) so node stays up; if you want periodic refresh, uncomment below
    # while not rospy.is_shutdown():
    #     try:
    #         data = fetch_json(url, timeout=3)
    #         if data != last:
    #             pub.publish(String(data=data))
    #             last = data
    #             rospy.loginfo('map reloaded')
    #     except Exception:
    #         pass
    #     rospy.sleep(3.0)

    rospy.spin()

if __name__ == '__main__':
    main()