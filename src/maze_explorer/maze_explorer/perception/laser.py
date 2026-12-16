"""Laser validation and conservative circular footprint guard, independent of ROS."""
from math import cos,sin,hypot,isfinite,pi


def scan_points(ranges,angle_min,angle_increment,range_min,range_max,offset=(0.,0.,0.)):
    if not all(isfinite(x) for x in (angle_min,angle_increment,range_min,range_max,*offset)) or range_min<0 or range_max<=range_min or not ranges or not angle_increment:
        raise ValueError('LaserScan inválido')
    points=[]; valid=0; front=0; front_valid=0; ox,oy,yaw=offset
    for i,r in enumerate(ranges):
        a=angle_min+i*angle_increment+yaw
        forward=cos(a)>.5
        front+=forward
        # +inf is a valid no-return; NaN, -inf and out-of-range finite samples are not.
        # REP 117: -inf is too close to measure; fail closed for this ray.
        if r==float('-inf'):
            valid+=1; front_valid+=forward; points.append((ox,oy)); continue
        ok=r==float('inf') or (isfinite(r) and range_min<=r<=range_max)
        if not ok: continue
        valid+=1; front_valid+=forward
        if isfinite(r): points.append((ox+r*cos(a),oy+r*sin(a)))
    # Full scan needed to certify in-place rotation for a circular footprint.
    if abs(angle_increment)*len(ranges)<1.9*pi or valid<.8*len(ranges) or not front or front_valid<.9*front:
        raise ValueError('Cobertura LiDAR insuficiente')
    return points


def motion_safe(points,linear,angular,radius=.11,margin=.025,decel=.30):
    # Circle around base plus reaction and braking corridor. Conservative for turns.
    clearance=radius+margin
    horizon=max(0.,linear)*.35+max(0.,linear)**2/(2*decel)
    if linear<0: return False
    for x,y in points:
        if hypot(x,y)<=clearance: return False
        if linear>0 and hypot(x-min(max(x,0.),horizon),y)<=clearance+.02: return False
    return True
