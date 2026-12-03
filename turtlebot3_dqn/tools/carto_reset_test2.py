#!/usr/bin/env python3
import os, math, time, rospy, tf
from geometry_msgs.msg import Pose, Twist
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelState
from tf.transformations import euler_from_quaternion
from cartographer_ros_msgs.srv import StartTrajectory, FinishTrajectory, GetTrajectoryStates

rospy.init_node('carto_reset_test2')
lis = tf.TransformListener()
truth = rospy.ServiceProxy('gazebo/get_model_state', GetModelState)
setm = rospy.ServiceProxy('gazebo/set_model_state', SetModelState)
states = rospy.ServiceProxy('get_trajectory_states', GetTrajectoryStates)
finish = rospy.ServiceProxy('finish_trajectory', FinishTrajectory)
start = rospy.ServiceProxy('start_trajectory', StartTrajectory)
pub = rospy.Publisher('cmd_vel', Twist, queue_size=1)
time.sleep(1.0)
CFG = os.path.expanduser('~/catkin_ws/src/turtlebot3_machine_learning/turtlebot3_dqn/config')

def truth_pose():
    t = truth('turtlebot3_burger', 'world').pose
    y = euler_from_quaternion([t.orientation.x, t.orientation.y, t.orientation.z, t.orientation.w])[2]
    return t.position.x, t.position.y, y

def compare(label):
    time.sleep(1.0)
    p, q = lis.lookupTransform('map', 'base_footprint', rospy.Time(0))
    tx, ty, ty_yaw = truth_pose()
    ye = euler_from_quaternion(q)[2]
    d = math.hypot(p[0] - tx, p[1] - ty)
    a = math.degrees(math.atan2(math.sin(ye - ty_yaw), math.cos(ye - ty_yaw)))
    print('%-34s carto=(%.3f, %.3f) truth=(%.3f, %.3f) error %.3f m, %.1f deg' % (label, p[0], p[1], tx, ty, d, a))

def place_at_origin():
    pub.publish(Twist())
    ms = ModelState()
    ms.model_name = 'turtlebot3_burger'
    ms.pose.orientation.w = 1.0
    ms.reference_frame = 'world'
    setm(ms)
    time.sleep(2.0)
    pub.publish(Twist())
    x1, y1, _ = truth_pose()
    time.sleep(2.0)
    x2, y2, _ = truth_pose()
    print('robot at (%.3f, %.3f), moved %.4f m in 2 s' % (x2, y2, math.hypot(x2 - x1, y2 - y1)))
    return math.hypot(x2, y2) < 0.05

input('Drive a little with the keyboard, press s, then press Enter here... ')
compare('1) before reset')
if not place_at_origin():
    print('Robot is not at the origin, stopping here.')
    raise SystemExit
compare('2) teleported, no restart')
r = states()
ids = [i for i, s in zip(r.trajectory_states.trajectory_id, r.trajectory_states.trajectory_state) if s == 0]
print('finish', ids[-1], finish(ids[-1]).status.message)
pose = Pose(); pose.orientation.w = 1.0
r = start(CFG, 'turtlebot3_lds_2d_sim.lua', True, pose, 0)
print('start ->', r.status.message, 'new trajectory', r.trajectory_id)
time.sleep(3)
compare('3) after restart at (0,0,0)')
