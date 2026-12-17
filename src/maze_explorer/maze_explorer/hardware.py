"""Real-robot-only checks. No ROS node is created by importing this module."""
from math import isfinite, pi
import numpy as np

FILTERED_TOPIC = '/maze/cmd_vel_filtered'
RESERVED_NODES = frozenset(('maze_explorer', 'maze_mission', 'maze_evaluator',
    'cartographer_node', 'cartographer_occupancy_grid_node', 'slam_toolbox',
    'async_slam_toolbox_node', 'sync_slam_toolbox_node', 'amcl', 'map_server',
    'controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
    'velocity_smoother', 'collision_monitor', 'lifecycle_manager_navigation',
    'global_costmap', 'local_costmap', 'gzserver', 'gazebo'))
RESERVED_TOPICS = ('/cmd_vel', '/map', '/clock', '/cmd_vel_nav', '/cmd_vel_smoothed',
                   FILTERED_TOPIC, '/maze/diagnostic_cmd_vel', '/global_costmap/costmap')


# Experimental physical-only limits: missing returns remain unknown.
MIN_VALID = .78
MIN_SECTOR = .60
MAX_GAP_DEG = 10.
SCAN_RECOVERY_S = 3.
GOOD_SCANS = 3
GRAPH_PERIOD_S = 1.
GRAPH_MAX_AGE_S = 2.
GRAPH_RECOVERY_S = 3.
# Supervised short motion test; not an unrestricted hardware bypass.
TEST_TIMEOUT_S = 900
TEST_TRAVEL_M = 8
TEST_MAX_GAP_DEG = 18.
TEST_MIN_VALID = .75
TEST_MIN_SECTOR = .55


def scan_details(ranges, low, high, increment):
    """Quality and reason, without changing the original LaserScan."""
    a = np.asarray(ranges, dtype=float)
    info = dict(reason='geometry', valid_fraction=0., sector_min=0.,
                longest_gap_deg=None, returns=0, zeros=0, too_close=0)
    if (a.ndim != 1 or a.size < 180 or not all(isfinite(x) for x in (low, high, increment))
            or not 0 < low < high or not 6.0 <= abs(increment)*a.size <= 2*pi+.15):
        return info
    finite = np.isfinite(a) & (a >= low) & (a <= high)
    valid = finite | np.isposinf(a)
    indices = np.flatnonzero(valid)
    gap = int(np.diff(np.r_[indices, indices[0]+a.size]).max()-1) if indices.size else a.size
    info.update(valid_fraction=float(valid.mean()), sector_min=min(float(s.mean()) for s in np.array_split(valid, 8)),
                longest_gap_deg=round(gap*abs(increment)*180/pi, 3), returns=int(finite.sum()),
                zeros=int((a == 0).sum()), too_close=int((np.isfinite(a) & (a > 0) & (a < low)).sum()))
    if info['too_close']: reason='too_close'
    elif info['returns'] < 12: reason='too_few_returns'
    elif info['longest_gap_deg'] > MAX_GAP_DEG: reason='blind_gap'
    elif info['valid_fraction'] < MIN_VALID: reason='coverage'
    elif info['sector_min'] < MIN_SECTOR: reason='sector_coverage'
    else: reason='ok'
    info['reason']=reason
    return info


def scan_profile_reason(info, motion_test=False):
    if not motion_test or info['reason'] not in ('ok','coverage','sector_coverage','blind_gap'):
        return info['reason']
    if info['longest_gap_deg']>TEST_MAX_GAP_DEG: return 'blind_gap'
    if info['valid_fraction']<TEST_MIN_VALID: return 'coverage'
    if info['sector_min']<TEST_MIN_SECTOR: return 'sector_coverage'
    return 'ok'


def angular_gaps(ranges,low,high,angle_min,increment,sensor_yaw):
    a=np.asarray(ranges,dtype=float)
    if a.ndim!=1 or not a.size or not all(isfinite(v) for v in (angle_min,increment,sensor_yaw)) or increment==0:
        raise ValueError('Geometría angular inválida')
    valid=(np.isfinite(a)&(a>=low)&(a<=high))|np.isposinf(a)
    angles=(angle_min+np.arange(a.size)*increment+sensor_yaw+pi)%(2*pi)-pi
    out={}
    for name,mask in (('front',np.abs(angles)<=pi/2),('rear',np.abs(angles)>=pi/2)):
        ids=np.flatnonzero(valid|~mask)
        gap=int(np.diff(np.r_[ids,ids[0]+a.size]).max()-1) if ids.size else a.size
        out[name+'_gap_deg']=round(gap*abs(increment)*180/pi,3)
    # Circular direction of longest invalid run (laser frame corrected by yaw).
    ids=np.flatnonzero(valid)
    if ids.size:
        spans=np.diff(np.r_[ids,ids[0]+a.size])-1; i=int(np.argmax(spans))
        out['gap_center_deg']=round(float(((angle_min+(ids[i]+(spans[i]+1)/2)*increment+sensor_yaw+pi)%(2*pi)-pi)*180/pi),2) if spans[i] else None
    else: out['gap_center_deg']=None
    return out


def test_twist_scale(linear,angular):
    return min(1.,.05/max(abs(linear),1e-12),.35/max(abs(angular),1e-12))


def scan_quality(ranges, low, high, increment):
    """Backward-compatible result for standalone diagnostics."""
    info = scan_details(ranges, low, high, increment)
    return info['reason']=='ok', info['valid_fraction']


def endpoint_names(endpoints):
    return [(e.node_namespace.rstrip('/') + '/' + e.node_name) for e in endpoints]


def preflight(node):
    """Read-only graph inspection; called before launching navigation."""
    problems = []
    for name, ns in node.get_node_names_and_namespaces():
        if name in RESERVED_NODES or name.startswith('maze_') and name != 'maze_preflight':
            problems.append('nodo existente '+ns.rstrip('/')+'/'+name)
    for topic in RESERVED_TOPICS:
        pubs = endpoint_names(node.get_publishers_info_by_topic(topic))
        if pubs: problems.append(topic+' ya publicado por '+', '.join(pubs))
    for topic in ('/scan', '/odom'):
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) != 1: problems.append(f'{topic}: se requiere exactamente un publicador, hay {len(pubs)}')
    subs = [s for s in node.get_subscriptions_info_by_topic('/cmd_vel') if s.node_name == 'turtlebot3_node']
    if len(subs) != 1 or subs[0].topic_type != 'geometry_msgs/msg/Twist':
        problems.append('/cmd_vel: se requiere un único suscriptor turtlebot3_node (Twist)')
    for topic, typ in (('/scan','sensor_msgs/msg/LaserScan'),('/odom','nav_msgs/msg/Odometry')):
        pubs = node.get_publishers_info_by_topic(topic)
        if any(p.topic_type != typ for p in pubs): problems.append(topic+': tipo incorrecto')
    return problems


def runtime_graph(node):
    """Read-only snapshot; missing endpoints can be transient, extras cannot."""
    missing, conflicts, endpoints = [], [], {}
    specs = {
        '/cmd_vel': ('geometry_msgs/msg/Twist', {'/maze_mission': 1}),
        FILTERED_TOPIC: ('geometry_msgs/msg/Twist', {'/collision_monitor': 1}),
        '/cmd_vel_smoothed': ('geometry_msgs/msg/Twist', {'/velocity_smoother': 1}),
        '/cmd_vel_nav': ('geometry_msgs/msg/Twist', {'/controller_server': 1, '/behavior_server': None}),
        '/map': ('nav_msgs/msg/OccupancyGrid', {'/cartographer_occupancy_grid_node': 1}),
        '/clock': (None, {}),
        '/scan': ('sensor_msgs/msg/LaserScan', None),
        '/odom': ('nav_msgs/msg/Odometry', None),
    }
    for topic, (typ, expected) in specs.items():
        pubs = node.get_publishers_info_by_topic(topic)
        names = endpoint_names(pubs); endpoints[topic] = names
        if typ is not None and any(e.topic_type != typ for e in pubs):
            conflicts.append(topic + ': tipo incorrecto')
        if expected is None:
            if not names: missing.append(topic + ': sin publicador')
            elif len(names) != 1: conflicts.append(topic + ': varios publicadores')
            elif '_NODE_NAME_UNKNOWN_' in names[0]: missing.append(topic + ': identidad desconocida')
        else:
            extras = set(names) - set(expected)
            if extras: conflicts.append(topic + ': publicador inesperado ' + ', '.join(sorted(extras)))
            for name, count in expected.items():
                n = names.count(name)
                if not n: missing.append(topic + ': falta ' + name)
                elif count is not None and n != count: conflicts.append(topic + ': duplicado ' + name)
    subs = node.get_subscriptions_info_by_topic('/cmd_vel')
    endpoints['/cmd_vel subscribers'] = endpoint_names(subs)
    base = [e for e in subs if e.node_name == 'turtlebot3_node' and e.node_namespace == '/']
    if not base: missing.append('/cmd_vel: falta turtlebot3_node identificado')
    elif len(base) != 1 or base[0].topic_type != 'geometry_msgs/msg/Twist':
        conflicts.append('/cmd_vel: suscriptor base duplicado o tipo incorrecto')
    return dict(missing=missing, conflicts=conflicts, endpoints=endpoints)


class HardwareGate:
    """Pure state for the final command interlock, clocked by monotonic time."""
    def __init__(self):
        self.scan_at = self.odom_at = self.scan_stamp_at = self.odom_stamp_at = self.command_at = -float('inf')
        self.scan_ok = False
        self.good_scans = 0
        self.graph_ok = False
        self.fault = None
        self.forwarded = False
        self.hold_at = None
        self.graph_at = -float('inf')
        self.graph_missing_at = None
        self.graph_conflict = False

    def graph(self, now, sampled_at, missing, conflicts):
        self.graph_at = sampled_at
        self.graph_conflict = bool(conflicts)
        self.graph_ok = not (missing or conflicts)
        if self.graph_ok: self.graph_missing_at = None
        elif self.graph_missing_at is None: self.graph_missing_at = now

    def graph_recovering(self, now):
        return (not self.graph_conflict and self.graph_missing_at is not None
                and now-self.graph_missing_at <= GRAPH_RECOVERY_S)

    def scan(self, now, ok, recoverable=False, age=0.):
        if now-self.scan_at > .7: self.good_scans = 0
        self.scan_at = now; self.scan_stamp_at = now-max(0., age); self.scan_ok = ok
        self.good_scans = min(GOOD_SCANS, self.good_scans+1) if ok else 0
        if not ok:
            if recoverable:
                if self.hold_at is None: self.hold_at = now
            else: self.hold_at = None
        elif self.good_scans >= GOOD_SCANS and self.hold_at is not None:
            self.hold_at = None

    def recovering(self, now):
        return self.hold_at is not None and now-self.hold_at <= SCAN_RECOVERY_S

    def health(self, now):
        if self.graph_conflict: return 'ros_graph_conflict'
        if now-self.graph_at > GRAPH_MAX_AGE_S: return 'ros_graph_stale'
        if not self.graph_ok: return 'ros_graph_pending'
        if now-min(self.scan_at,self.scan_stamp_at) > .7: return 'scan_stale'
        if now-min(self.odom_at,self.odom_stamp_at) > .5: return 'odom_stale'
        if self.hold_at is not None and not self.recovering(now): return 'scan_recovery_timeout'
        if not self.scan_ok or self.good_scans < GOOD_SCANS: return 'scan_invalid'
        return None

    def can_pause(self, now, issue):
        return ((issue == 'scan_invalid' and self.recovering(now)) or
                (issue == 'ros_graph_pending' and self.graph_recovering(now)
                 and now-min(self.scan_at,self.scan_stamp_at) <= .7
                 and now-min(self.odom_at,self.odom_stamp_at) <= .5))

    def allowed(self, now, navigating):
        return navigating and self.fault is None and self.health(now) is None
