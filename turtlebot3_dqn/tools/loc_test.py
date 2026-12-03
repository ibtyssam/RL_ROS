#!/usr/bin/env python3
import sys, math, time, rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty
from gazebo_msgs.srv import GetModelState
from tf.transformations import euler_from_quaternion

def yaw(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

rospy.init_node("loc_test")
N = int(sys.argv[1]) if len(sys.argv) > 1 else 3
latest = {"m": None}
rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, lambda m: latest.update(m=m))
pub = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
reset = rospy.ServiceProxy("/gazebo/reset_world", Empty)
nomotion = rospy.ServiceProxy("/request_nomotion_update", Empty)
truth = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
rospy.wait_for_service("/request_nomotion_update")
while pub.get_num_connections() == 0 and not rospy.is_shutdown():
    time.sleep(0.1)

for i in range(1, N + 1):
    reset()
    time.sleep(1.5)
    latest["m"] = None
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.orientation.w = 1.0
    for k in (0, 7, 35):
        msg.pose.covariance[k] = 0.01
    pub.publish(msg)
    for _ in range(3):
        time.sleep(0.8)
        nomotion()
    time.sleep(0.8)
    m = latest["m"]
    t = truth("turtlebot3_burger", "world").pose
    if m is None:
        print("cycle %d: NO FRESH ESTIMATE" % i)
        continue
    e = m.pose.pose
    dx, dy = e.position.x - t.position.x, e.position.y - t.position.y
    dyaw = math.degrees(math.atan2(math.sin(yaw(e.orientation) - yaw(t.orientation)),
                                   math.cos(yaw(e.orientation) - yaw(t.orientation))))
    print("cycle %d: est=(%.3f, %.3f, %.1f deg) true=(%.3f, %.3f, %.1f deg) error=%.3f m, %.1f deg" % (
        i, e.position.x, e.position.y, math.degrees(yaw(e.orientation)),
        t.position.x, t.position.y, math.degrees(yaw(t.orientation)),
        math.hypot(dx, dy), dyaw))
