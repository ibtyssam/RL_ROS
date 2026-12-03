#!/usr/bin/env python3
import math, time, rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from gazebo_msgs.srv import GetModelState
from tf.transformations import euler_from_quaternion
rospy.init_node("track_check")
latest = {"m": None}
rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, lambda m: latest.update(m=m))
truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
rospy.wait_for_service("/gazebo/get_model_state")
yaw = lambda q: euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
errs = []
for k in range(40):
    time.sleep(1.0)
    m = latest["m"]
    if m is None:
        print("no estimate yet"); continue
    e = m.pose.pose; t = truth("turtlebot3_burger", "world").pose
    d = math.hypot(e.position.x - t.position.x, e.position.y - t.position.y)
    a = math.degrees(math.atan2(math.sin(yaw(e.orientation) - yaw(t.orientation)),
                                math.cos(yaw(e.orientation) - yaw(t.orientation))))
    errs.append(d)
    print("t=%2ds true=(%.2f, %.2f) error=%.3f m, %.1f deg" % (k + 1, t.position.x, t.position.y, d, a))
if errs:
    print("max error %.3f m, mean %.3f m" % (max(errs), sum(errs) / len(errs)))
