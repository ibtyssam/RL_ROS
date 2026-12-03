#!/usr/bin/env python3
import sys, math, time, random, rospy, tf
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from gazebo_msgs.srv import GetModelState
from tf.transformations import euler_from_quaternion

rospy.init_node("loc_drive_test")
N = int(sys.argv[1]) if len(sys.argv) > 1 else 5
lis = tf.TransformListener()
cmd = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
init = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
reset = rospy.ServiceProxy("/gazebo/reset_world", Empty)
nomotion = rospy.ServiceProxy("/request_nomotion_update", Empty)
truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
rospy.wait_for_service("/request_nomotion_update")
rospy.wait_for_service("/gazebo/get_model_state")
while init.get_num_connections() == 0 and not rospy.is_shutdown():
    time.sleep(0.1)

scan = {"min": 3.5}
def on_scan(m):
    r = [x for x in m.ranges if x > 0.0 and not math.isinf(x) and not math.isnan(x)]
    scan["min"] = min(r) if r else 3.5
rospy.Subscriber("/scan", LaserScan, on_scan)

def stop():
    cmd.publish(Twist())

def pose_error():
    try:
        p, q = lis.lookupTransform("map", "base_footprint", rospy.Time(0))
    except Exception:
        return None
    t = truth("turtlebot3_burger", "world").pose
    qt = t.orientation
    dy = euler_from_quaternion(q)[2] - euler_from_quaternion([qt.x, qt.y, qt.z, qt.w])[2]
    return (math.hypot(p[0] - t.position.x, p[1] - t.position.y),
            abs(math.degrees(math.atan2(math.sin(dy), math.cos(dy)))))

def reinit():
    stop(); reset(); time.sleep(1.5)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.orientation.w = 1.0
    for k in (0, 7, 35):
        msg.pose.covariance[k] = 0.01
    init.publish(msg)
    for _ in range(3):
        time.sleep(0.8); nomotion()
    time.sleep(0.8)
    scan["min"] = 3.5

rows = []
try:
    for ep in range(1, N + 1):
        reinit()
        errs = []
        for step in range(150):
            a = random.randrange(5)
            tw = Twist(); tw.linear.x = 0.15; tw.angular.z = (2 - a) * 0.75
            cmd.publish(tw)
            rospy.sleep(0.2)
            e = pose_error()
            if e: errs.append(e)
            if scan["min"] < 0.16:
                break
        stop()
        if errs:
            mp = max(x[0] for x in errs); my = max(x[1] for x in errs)
            ap = sum(x[0] for x in errs) / len(errs); ay = sum(x[1] for x in errs) / len(errs)
            rows.append((mp, my, ap, ay))
            print("episode %d: %d steps, position max %.3f / mean %.3f m, heading max %.1f / mean %.1f deg" % (ep, step + 1, mp, ap, my, ay))
        else:
            print("episode %d: no estimate" % ep)
finally:
    stop()
if rows:
    print("overall: worst %.3f m / %.1f deg, mean of episode worsts %.3f m / %.1f deg" % (
        max(r[0] for r in rows), max(r[1] for r in rows),
        sum(r[0] for r in rows) / len(rows), sum(r[1] for r in rows) / len(rows)))
if rows:
    print("mean over episodes: %.3f m, %.1f deg" % (sum(r[2] for r in rows) / len(rows), sum(r[3] for r in rows) / len(rows)))
