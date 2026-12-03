#!/usr/bin/env python3
import os, math, time, rospy, tf
from std_srvs.srv import Empty
from gazebo_msgs.srv import GetModelState
from geometry_msgs.msg import Pose
from tf.transformations import euler_from_quaternion
from cartographer_ros_msgs.srv import StartTrajectory, FinishTrajectory, GetTrajectoryStates

rospy.init_node('carto_reset_test')
lis = tf.TransformListener()
truth = rospy.ServiceProxy('gazebo/get_model_state', GetModelState)
reset = rospy.ServiceProxy('gazebo/reset_world', Empty)
states = rospy.ServiceProxy('get_trajectory_states', GetTrajectoryStates)
finish = rospy.ServiceProxy('finish_trajectory', FinishTrajectory)
start = rospy.ServiceProxy('start_trajectory', StartTrajectory)
CFG = os.path.expanduser('~/catkin_ws/src/turtlebot3_machine_learning/turtlebot3_dqn/config')

def compare(label):
    time.sleep(1.0)
    p, q = lis.lookupTransform('map', 'base_footprint', rospy.Time(0))
    t = truth('turtlebot3_burger', 'world').pose
    yt = euler_from_quaternion([t.orientation.x, t.orientation.y, t.orientation.z, t.orientation.w])[2]
    ye = euler_from_quaternion(q)[2]
    d = math.hypot(p[0] - t.position.x, p[1] - t.position.y)
    a = math.degrees(math.atan2(math.sin(ye - yt), math.cos(ye - yt)))
    print('%-28s carto=(%.3f, %.3f) truth=(%.3f, %.3f) error %.3f m, %.1f deg' % (
        label, p[0], p[1], t.position.x, t.position.y, d, a))

def active_id():
    r = states()
    print('trajectory states:', r.trajectory_states)
    ids = [i for i, s in zip(r.trajectory_states.trajectory_id, r.trajectory_states.trajectory_state) if s == 0]
    return ids[-1]

input('Drive a little with the keyboard, press s, then press Enter here... ')
compare('1) before reset')
reset()
compare('2) after reset_world')
tid = active_id()
print('finish', tid, finish(tid).status)
pose = Pose(); pose.orientation.w = 1.0
r = start(CFG, 'turtlebot3_lds_2d_sim.lua', True, pose, 0)
print('start ->', r.status.message,

'new trajectory', r.trajectory_id)
time.sleep(3)
compare('3) after restart at (0,0,0)')
