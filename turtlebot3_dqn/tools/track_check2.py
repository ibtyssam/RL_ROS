#!/usr/bin/env python3
import math, time, rospy, tf
from gazebo_msgs.srv import GetModelState
from tf.transformations import euler_from_quaternion
rospy.init_node("track_check2")
lis = tf.TransformListener()
truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
rospy.wait_for_service("/gazebo/get_model_state")
errs = []
for k in range(60):
    time.sleep(1.0)
    try:
        p, q = lis.lookupTransform("map", "base_footprint", rospy.Time(0))
    except Exception:
        print("no map->base_footprint yet"); continue
    t = truth("turtlebot3_burger", "world").pose
    qt = t.orientation
    dy = euler_from_quaternion(q)[2] - euler_from_quaternion([qt.x, qt.y, qt.z, qt.w])[2]
    d = math.hypot(p[0] - t.position.x, p[1] - t.position.y)
    errs.append(d)
    print("t=%2ds true=(%.2f, %.2f) error=%.3f m, %.1f deg" % (k + 1, t.position.x, t.position.y, d, math.degrees(math.atan2(math.sin(dy), math.cos(dy)))))
if errs:
    print("max error %.3f m, mean %.3f m" % (max(errs), sum(errs) / len(errs)))
