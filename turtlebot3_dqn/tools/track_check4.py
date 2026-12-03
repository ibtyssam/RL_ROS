#!/usr/bin/env python3
import math, time, rospy, tf
from gazebo_msgs.srv import GetModelState
from tf.transformations import euler_from_quaternion
rospy.init_node("track_check3")
lis = tf.TransformListener()
truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
rospy.wait_for_service("/gazebo/get_model_state")
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
def sample():
    t = truth("turtlebot3_burger", "world").pose
    q = t.orientation
    out = {"truth": (t.position.x, t.position.y, euler_from_quaternion([q.x, q.y, q.z, q.w])[2])}
    for name in ("odom", "map"):
        try:
            p, qq = lis.lookupTransform(name, "base_footprint", rospy.Time(0))
            out[name] = (p[0], p[1], euler_from_quaternion(qq)[2])
        except Exception as e:
            print("lookup", name, "failed:", str(e)[:150])
            out[name] = None
    return out
time.sleep(6.0)
s0 = sample()
if s0["odom"] is None or s0["map"] is None:
    print("transforms not ready"); raise SystemExit
print("start: true=(%.2f, %.2f, %.0f deg)" % (s0["truth"][0], s0["truth"][1], math.degrees(s0["truth"][2])))
mx_pos = mx_yaw = 0.0
for k in range(1, 46):
    time.sleep(1.0)
    s = sample()
    if s["odom"] is None or s["map"] is None:
        continue
    tr, od, mp = s["truth"], s["odom"], s["map"]
    dy = lambda key: math.degrees(wrap(s[key][2] - s0[key][2]))
    ep = math.hypot(mp[0] - tr[0], mp[1] - tr[1])
    ey = math.degrees(wrap(mp[2] - tr[2]))
    mx_pos = max(mx_pos, ep); mx_yaw = max(mx_yaw, abs(ey))
    if k % 3 == 0:
        print("t=%2ds moved=%.2f m | yaw change: true %.0f, odom %.0f, map %.0f deg | map error %.3f m, %.1f deg" % (
            k, math.hypot(tr[0] - s0["truth"][0], tr[1] - s0["truth"][1]), dy("truth"), dy("odom"), dy("map"), ep, ey))
print("max map error: %.3f m, %.1f deg" % (mx_pos, mx_yaw))
