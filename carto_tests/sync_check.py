#!/usr/bin/env python3
import math, sys, rospy, tf
from gazebo_msgs.msg import ModelStates
from tf.transformations import euler_from_quaternion as eq
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0
rospy.init_node("sync_check")
lis = tf.TransformListener()
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
rows = []; fails = [0]; last = [rospy.Time(0)]
def cb(m):
    now = rospy.Time.now()
    if (now - last[0]).to_sec() < 0.2:
        return
    last[0] = now
    try:
        i = m.name.index("turtlebot3_burger")
        lis.waitForTransform("map", "base_footprint", now, rospy.Duration(0.1))
        p, q = lis.lookupTransform("map", "base_footprint", now)
    except Exception:
        fails[0] += 1
        return
    t = m.pose[i]; tq = t.orientation
    ty = eq([tq.x, tq.y, tq.z, tq.w])[2]
    my = eq(q)[2]
    rows.append((math.hypot(p[0]-t.position.x, p[1]-t.position.y), wrap(my-ty)))
rospy.sleep(6.0)
rospy.Subscriber("/gazebo/model_states", ModelStates, cb, queue_size=1)
rospy.sleep(DUR)
n = len(rows)
if n == 0:
    print("no samples, failed lookups:", fails[0]); sys.exit()
pe = [r[0] for r in rows]; ye = [math.degrees(r[1]) for r in rows]
print("samples %d, failed lookups %d" % (n, fails[0]))
print("position error: mean %.3f m, max %.3f m" % (sum(pe)/n, max(pe)))
print("yaw error: mean abs %.1f deg, max abs %.1f deg, mean signed %.1f deg" % (
    sum(abs(y) for y in ye)/n, max(abs(y) for y in ye), sum(ye)/n))
