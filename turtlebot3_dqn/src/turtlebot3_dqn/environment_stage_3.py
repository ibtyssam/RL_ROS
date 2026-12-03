#!/usr/bin/env python
#################################################################################
# Copyright 2018 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#################################################################################

# Authors: Gilbert #

import rospy
import numpy as np
import math
from math import pi
from geometry_msgs.msg import Twist, Point, Pose
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from src.turtlebot3_dqn.respawnGoal import Respawn
import os
import time
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped
from gazebo_msgs.srv import GetModelState

class Env():
    def __init__(self, action_size):
        self.use_map = os.environ.get('LOC') == 'map'
        self.use_reset_world = self.use_map or os.environ.get('RESET') == 'world'
        self.localizer = os.environ.get('LOCALIZER', 'amcl')
        self.safe_dist = float(os.environ.get('SAFE_DIST', '0'))
        self.goal_x = 0
        self.goal_y = 0
        self.heading = 0
        self.action_size = action_size
        self.initGoal = True
        self.get_goalbox = False
        self.position = Pose()
        self.pub_cmd_vel = rospy.Publisher('cmd_vel', Twist, queue_size=5)
        self.sub_odom = rospy.Subscriber('odom', Odometry, self.getOdometry)
        self.reset_proxy = rospy.ServiceProxy('gazebo/reset_simulation', Empty)
        self.unpause_proxy = rospy.ServiceProxy('gazebo/unpause_physics', Empty)
        self.pause_proxy = rospy.ServiceProxy('gazebo/pause_physics', Empty)
        self.respawn_goal = Respawn()
        self.reset_world_proxy = rospy.ServiceProxy('gazebo/reset_world', Empty)
        if self.use_map:
            self.tf_listener = tf.TransformListener()
            self.pub_init = rospy.Publisher('initialpose', PoseWithCovarianceStamped, queue_size=1)
            self.nomotion_proxy = rospy.ServiceProxy('request_nomotion_update', Empty)
            self.truth_proxy = rospy.ServiceProxy('gazebo/get_model_state', GetModelState)
            self.loc_errs = []
            self.est_yaw = 0.0
            rospy.loginfo('LOCALIZATION MODE: estimated pose map -> base_footprint')

    def getGoal(self):
        return [self.goal_x, self.goal_y]

    def getPosition(self):
        return [self.position.x, self.position.y]

    def getGoalDistace(self):
        goal_distance = round(math.hypot(self.goal_x - self.position.x, self.goal_y - self.position.y), 2)

        return goal_distance

    def getOdometry(self, odom):
        if self.use_map:
            return
        self.position = odom.pose.pose.position
        orientation = odom.pose.pose.orientation
        orientation_list = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, yaw = euler_from_quaternion(orientation_list)

        goal_angle = math.atan2(self.goal_y - self.position.y, self.goal_x - self.position.x)

        heading = goal_angle - yaw
        if heading > pi:
            heading -= 2 * pi

        elif heading < -pi:
            heading += 2 * pi

        self.heading = round(heading, 2)

    def updatePose(self):
        try:
            p, q = self.tf_listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
        except Exception:
            return
        self.position = Point(p[0], p[1], 0.0)
        yaw = euler_from_quaternion(q)[2]
        self.est_yaw = yaw
        goal_angle = math.atan2(self.goal_y - p[1], self.goal_x - p[0])
        heading = goal_angle - yaw
        if heading > pi:
            heading -= 2 * pi
        elif heading < -pi:
            heading += 2 * pi
        self.heading = round(heading, 2)

    def recordLocError(self):
        try:
            t = self.truth_proxy('turtlebot3_burger', 'world').pose
        except rospy.ServiceException:
            return
        q = t.orientation
        yaw_t = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        d = math.hypot(self.position.x - t.position.x, self.position.y - t.position.y)
        a = abs(math.degrees(math.atan2(math.sin(self.est_yaw - yaw_t), math.cos(self.est_yaw - yaw_t))))
        self.loc_errs.append((d, a))

    def logLocErrors(self):
        if not self.loc_errs:
            return
        n = len(self.loc_errs)
        rospy.loginfo('LOCERR steps=%d position mean %.3f max %.3f m, heading mean %.1f max %.1f deg' % (
            n, sum(e[0] for e in self.loc_errs) / n, max(e[0] for e in self.loc_errs),
            sum(e[1] for e in self.loc_errs) / n, max(e[1] for e in self.loc_errs)))
        pre = self.loc_errs[:-3]
        if pre:
            m = len(pre)
            rospy.loginfo('LOCERR_PRE (without the last 3 steps) steps=%d position mean %.3f max %.3f m, heading mean %.1f max %.1f deg' % (
                m, sum(e[0] for e in pre) / m, max(e[0] for e in pre),
                sum(e[1] for e in pre) / m, max(e[1] for e in pre)))
        self.loc_errs = []

    def resetWorldAndLocalize(self):
        self.pub_cmd_vel.publish(Twist())
        rospy.wait_for_service('gazebo/reset_world')
        try:
            self.reset_world_proxy()
        except rospy.ServiceException:
            print('gazebo/reset_world service call failed')
        if not self.use_map:
            return
        time.sleep(1.5)
        if self.localizer == 'carto':
            self.restartCartographer()
            return
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rospy.Time.now()
        msg.pose.pose.orientation.w = 1.0
        for k in (0, 7, 35):
            msg.pose.covariance[k] = 0.01
        self.pub_init.publish(msg)
        for _ in range(3):
            time.sleep(0.8)
            try:
                self.nomotion_proxy()
            except rospy.ServiceException:
                pass
        time.sleep(0.8)
        self.updatePose()

    def restartCartographer(self):
        from cartographer_ros_msgs.srv import StartTrajectory, FinishTrajectory, GetTrajectoryStates
        from gazebo_msgs.srv import SetModelState
        from gazebo_msgs.msg import ModelState
        import rospkg
        try:
            cfg = os.path.join(rospkg.RosPack().get_path('turtlebot3_dqn'), 'config')
            ms = ModelState()
            ms.model_name = 'turtlebot3_burger'
            ms.pose.orientation.w = 1.0
            ms.reference_frame = 'world'
            rospy.ServiceProxy('gazebo/set_model_state', SetModelState)(ms)
            self.pub_cmd_vel.publish(Twist())
            time.sleep(2.0)
            st = rospy.ServiceProxy('get_trajectory_states', GetTrajectoryStates)().trajectory_states
            for tid, state in zip(st.trajectory_id, st.trajectory_state):
                if state == 0:
                    rospy.ServiceProxy('finish_trajectory', FinishTrajectory)(tid)
            pose = Pose()
            pose.orientation.w = 1.0
            rospy.ServiceProxy('start_trajectory', StartTrajectory)(cfg, 'turtlebot3_lds_2d_sim.lua', True, pose, 0)
            time.sleep(2.0)
        except Exception as e:
            rospy.logwarn('Cartographer restart failed: %s' % e)
        self.updatePose()

    def getState(self, scan):
        scan_range = []
        heading = self.heading
        min_range = 0.13
        done = False

        for i in range(len(scan.ranges)):
            if scan.ranges[i] == float('Inf'):
                scan_range.append(3.5)
            elif np.isnan(scan.ranges[i]):
                scan_range.append(0)
            else:
                scan_range.append(scan.ranges[i])

        if len(scan_range) != 24:
            n = len(scan_range)
            scan_range = [scan_range[int(round(j * (n - 1) / 23.0))] for j in range(24)]
        obstacle_min_range = round(min(scan_range), 2)
        obstacle_angle = np.argmin(scan_range)
        if min_range > min(scan_range) > 0:
            done = True
        if self.safe_dist > 0:
            valid = [r for r in scan.ranges if not np.isnan(r) and not np.isinf(r) and r >= scan.range_min]
            if valid and min(valid) < self.safe_dist:
                done = True

        current_distance = round(math.hypot(self.goal_x - self.position.x, self.goal_y - self.position.y),2)
        if current_distance < 0.2:
            self.get_goalbox = True

        return scan_range + [heading, current_distance, obstacle_min_range, obstacle_angle], done

    def setReward(self, state, done, action):
        yaw_reward = []
        current_distance = state[-3]
        heading = state[-4]

        for i in range(5):
            angle = -pi / 4 + heading + (pi / 8 * i) + pi / 2
            tr = 1 - 4 * math.fabs(0.5 - math.modf(0.25 + 0.5 * angle % (2 * math.pi) / math.pi)[0])
            yaw_reward.append(tr)

        distance_rate = 2 ** (current_distance / self.goal_distance)
        reward = ((round(yaw_reward[action] * 5, 2)) * distance_rate)

        if done:
            rospy.loginfo("Collision!!")
            reward = -150
            self.pub_cmd_vel.publish(Twist())

        if self.get_goalbox:
            rospy.loginfo("Goal!!")
            reward = 200
            self.pub_cmd_vel.publish(Twist())
            self.goal_x, self.goal_y = self.respawn_goal.getPosition(True, delete=True)
            self.goal_distance = self.getGoalDistace()
            self.get_goalbox = False

        return reward

    def step(self, action):
        max_angular_vel = 1.5
        ang_vel = ((self.action_size - 1)/2 - action) * max_angular_vel * 0.5

        vel_cmd = Twist()
        vel_cmd.linear.x = 0.15
        vel_cmd.angular.z = ang_vel
        self.pub_cmd_vel.publish(vel_cmd)

        data = None
        while data is None:
            try:
                data = rospy.wait_for_message('scan', LaserScan, timeout=5)
            except:
                pass

        if self.use_map:
            self.updatePose()
            self.recordLocError()
        state, done = self.getState(data)
        reward = self.setReward(state, done, action)
        if self.use_map and done:
            self.logLocErrors()

        return np.asarray(state), reward, done

    def reset(self):
        if self.use_map:
            self.logLocErrors()
        if self.use_reset_world:
            self.resetWorldAndLocalize()
        else:
            rospy.wait_for_service('gazebo/reset_simulation')
            try:
                self.reset_proxy()
            except (rospy.ServiceException) as e:
                print("gazebo/reset_simulation service call failed")

        data = None
        while data is None:
            try:
                data = rospy.wait_for_message('scan', LaserScan, timeout=5)
            except:
                pass

        if self.initGoal:
            self.goal_x, self.goal_y = self.respawn_goal.getPosition()
            self.initGoal = False

        if self.use_map:
            self.updatePose()
        self.goal_distance = self.getGoalDistace()
        state, done = self.getState(data)

        return np.asarray(state)