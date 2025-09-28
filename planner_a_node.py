#!/usr/bin/env python
# -*- coding: utf-8 -*-
import json, collections
import rospy
from std_msgs.msg import String

# Bản đồ hướng lưới (nếu không có label cạnh)
DIRS = {
    ( 1,  0): 'E',
    (-1,  0): 'W',
    ( 0,  1): 'S',
    ( 0, -1): 'N',
}

TURN_TABLE = {
    ('N','N'):'STRAIGHT', ('N','E'):'RIGHT', ('N','W'):'LEFT',  ('N','S'):'U',
    ('S','S'):'STRAIGHT', ('S','W'):'RIGHT', ('S','E'):'LEFT',  ('S','N'):'U',
    ('E','E'):'STRAIGHT', ('E','S'):'RIGHT', ('E','N'):'LEFT',  ('E','W'):'U',
    ('W','W'):'STRAIGHT', ('W','N'):'RIGHT', ('W','S'):'LEFT',  ('W','E'):'U',
}

def _idx(d, *keys):
    for k in keys:
        if k in d: return d[k]
    return None

def _norm_type(t):
    return (t or '').strip().lower()

def build_graph(mapj):
    """Trả về:
       nodes_by_id, pos(id->(x,y)), adj(id->list), edge_dir((u,v)->'N/E/S/W'),
       starts(list[id]), goals(list[id])"""
    nodes = _idx(mapj, 'nodes') or []
    edges = _idx(mapj, 'edges') or []
    if not nodes or not edges:
        raise ValueError('map missing nodes/edges')

    nodes_by_id = { n['id']: n for n in nodes }
    pos = { n['id']: (int(n['x']), int(n['y'])) for n in nodes }

    # adjacency + hướng cạnh (nếu có label)
    adj = collections.defaultdict(list)
    edge_dir = {}
    for e in edges:
        s = e.get('source'); t = e.get('target')
        if s in nodes_by_id and t in nodes_by_id:
            adj[s].append(t)
            adj[t].append(s)  # vô hướng
            lab = (e.get('label') or '').strip().upper()
            if lab in ('N','S','E','W'):
                edge_dir[(s,t)] = lab
                # Suy ra chiều ngược:
                opp = {'N':'S','S':'N','E':'W','W':'E'}[lab]
                edge_dir[(t,s)] = opp

    # --- STARTs
    starts = list(_idx(mapj, 'startingPositions','starting_positions') or [])
    if not starts:
        starts = [ nid for nid,n in nodes_by_id.items()
                   if _norm_type(n.get('type')) == 'start' ]

    # --- GOALs (đã sửa để nhận 'End' / 'Destination' / 'Goal')
    goals = list(_idx(mapj, 'destinationPositions','destination_positions') or [])
    if not goals:
        goals = [ nid for nid,n in nodes_by_id.items()
                  if _norm_type(n.get('type')) in ('end','destination','goal') ]

    # Fallback nếu vẫn trống: endpoint hoặc xa nhất
    if not goals:
        deg = {u: len(adj.get(u,[])) for u in nodes_by_id.keys()}
        endpoints = [u for u,d in deg.items() if d==1]
        # bỏ trùng với starts (nếu có)
        goals = [u for u in endpoints if u not in starts]

    # Fallback cuối: xa nhất từ start[0]
    if not goals and starts:
        s0 = starts[0]
        from collections import deque
        q = deque([s0]); dist={s0:0}
        while q:
            u=q.popleft()
            for v in adj.get(u,[]):
                if v not in dist:
                    dist[v]=dist[u]+1; q.append(v)
        if len(dist)>1:
            far = max(dist, key=lambda k: dist[k])
            goals=[far]

    return nodes_by_id, pos, adj, edge_dir, starts, goals

def bfs_path(adj, s, targets):
    """đường ngắn nhất s -> bất kỳ g ∈ targets"""
    q = collections.deque([s])
    parent = {s: None}
    tg = set(targets)
    goal = None
    while q:
        u = q.popleft()
        if u in tg: goal = u; break
        for v in adj.get(u, []):
            if v not in parent:
                parent[v] = u
                q.append(v)
    if goal is None: return None
    path = []
    cur = goal
    while cur is not None:
        path.append(cur)
        cur = parent[cur]
    path.reverse()
    return path

def path_dirs(path, pos, edge_dir):
    """Suy ra dãy hướng ('N/E/S/W') theo từng cạnh path.
       Ưu tiên nhãn cạnh; nếu không có, dùng (dx,dy) từ pos."""
    dirs = []
    for i in range(len(path)-1):
        u, v = path[i], path[i+1]
        d = edge_dir.get((u,v))
        if d is None:
            x1,y1 = pos[u]; x2,y2 = pos[v]
            d = DIRS.get((x2-x1, y2-y1))
        if d is None:
            return []  # không xác định được
        dirs.append(d)
    return dirs

def dirs_to_turns(dirs):
    if not dirs: return []
    turns = ['STRAIGHT']
    for i in range(1, len(dirs)):
        cur, nxt = dirs[i-1], dirs[i]
        turns.append(TURN_TABLE.get((cur, nxt), 'STRAIGHT'))
    return turns

def on_map(msg):
    try:
        m = json.loads(msg.data)
    except Exception as e:
        rospy.logerr('planner: bad map json: %s', e); return

    try:
        nodes_by_id, pos, adj, e_dir, starts, goals = build_graph(m)
    except Exception as e:
        rospy.logerr('planner: %s', e); return

    if not starts:
        rospy.logerr('planner: missing starts (startingPositions/Start)'); return
    if not goals:
        rospy.logerr('planner: missing goals (destinationPositions/End/Destination/Goal)'); return

    s = starts[0]
    path = bfs_path(adj, s, goals)
    if not path or len(path) < 2:
        rospy.logerr('planner: cannot find path from %s to any of %s', s, goals); return

    dirs  = path_dirs(path, pos, e_dir)
    if not dirs:
        rospy.logwarn('planner: cannot derive directions from edges/pos; defaulting STRAIGHTs')
        dirs = ['E'] * (len(path)-1)  # tạm (không ảnh hưởng nhiều đến PD, chỉ dùng để báo rẽ)
    turns = dirs_to_turns(dirs)
    if not turns:
        rospy.logerr('planner: failed to derive turns'); return

    out = {
        'start': s,
        'goal': path[-1],
        'path': path,
        'dirs': dirs,
        'turns': turns
    }
    pub_plan.publish(String(data=json.dumps(out)))
    rospy.loginfo('plan OK: %s; turns=%s', '->'.join(map(str,path)), turns)

if __name__ == '__main__':
    rospy.init_node('planner_a_node')
    pub_plan = rospy.Publisher('/plan/path', String, queue_size=1, latch=True)
    rospy.Subscriber('/api/map_raw', String, on_map)
    rospy.loginfo('planner_a_node ready')
    rospy.spin()