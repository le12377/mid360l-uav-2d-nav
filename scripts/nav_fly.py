#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
纯导航桥接节点（不依赖视觉与舵机）：
将 move_base 输出的机体系二维速度 /cmd_vel 转换为 PX4 OFFBOARD 指令
(/mavros/setpoint_raw/local)，叠加独立 Z 轴 P 控与绝对偏航角锁定 (type_mask=2503)。
"""
import argparse
import math
import os

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from tf import transformations

def _default_waypoint_file():
    rel = os.path.normpath(
        os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'waypoints', 'point.txt')
    )
    if os.path.isfile(rel):
        return rel
    try:
        import rospkg
        return os.path.join(rospkg.RosPack().get_path('lidar_to_mavros'), 'config', 'waypoints', 'point.txt')
    except Exception:
        return rel


DEFAULT_WAYPOINT_FILE = _default_waypoint_file()


class NavBridgeController:
    def __init__(self):
        self.current_position = PoseStamped()
        self.current_state = State()
        self.now_yaw = 0.0
        self.locked_yaw = 0.0
        self.cmd_vel_data = Twist()
        self.rate = rospy.Rate(20)

        self.home_x = 0.0
        self.home_y = 0.0
        self.target_z = 0.0
        self.kp_z = rospy.get_param('~kp_z', 1.5)
        self.waypoint_xy_tol = rospy.get_param('~waypoint_xy_tol', 0.32)
        self.waypoint_z_tol = rospy.get_param('~waypoint_z_tol', 0.15)
        self.segment_timeout = rospy.get_param('~segment_timeout', 60.0)

        self.setpoint_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=10)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.current_position_callback)
        rospy.Subscriber('/mavros/state', State, self.state_callback)

        rospy.wait_for_service('/mavros/set_mode')
        self.set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        rospy.wait_for_service('/mavros/cmd/arming')
        self.arm_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)

        self.move_base_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo('Waiting for move_base action server...')
        self.move_base_client.wait_for_server(rospy.Duration(10.0))
        rospy.loginfo('move_base connected.')

    def cmd_vel_callback(self, msg):
        if abs(msg.linear.x) <= 2.0 and abs(msg.linear.y) <= 2.0:
            self.cmd_vel_data = msg
        else:
            rospy.logwarn('Ignored abnormal high speed cmd_vel: (%.2f, %.2f)', msg.linear.x, msg.linear.y)

    def state_callback(self, msg):
        self.current_state = msg

    def current_position_callback(self, msg):
        self.current_position = msg
        q = [
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        ]
        self.now_yaw = transformations.euler_from_quaternion(q)[2]

    def get_distance_to_target(self, tx, ty):
        dx = self.current_position.pose.position.x - tx
        dy = self.current_position.pose.position.y - ty
        return math.hypot(dx, dy)

    def send_velocity_setpoint(self, v_x_body, v_y_body, v_z):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # 2503: 控制速度 (vx, vy, vz) + 绝对偏航角 (yaw)，消除长时间巡航偏航漂移
        sp.type_mask = 2503

        cos_yaw = math.cos(self.now_yaw)
        sin_yaw = math.sin(self.now_yaw)
        sp.velocity.x = v_x_body * cos_yaw - v_y_body * sin_yaw
        sp.velocity.y = v_x_body * sin_yaw + v_y_body * cos_yaw
        sp.velocity.z = v_z
        sp.yaw = self.locked_yaw
        self.setpoint_pub.publish(sp)

    def send_position_setpoint(self, x, y, z):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        # 2552: 控制位置 (x, y, z) + 绝对偏航角 (yaw)
        sp.type_mask = 2552
        sp.position.x = x
        sp.position.y = y
        sp.position.z = z
        sp.yaw = self.locked_yaw
        self.setpoint_pub.publish(sp)

    def set_offboard_and_arm(self):
        rospy.loginfo('Pre-publishing setpoints before OFFBOARD...')
        for _ in range(60):
            cur = self.current_position.pose.position
            self.send_position_setpoint(cur.x, cur.y, self.target_z)
            self.rate.sleep()

        last_req = rospy.Time(0)
        start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < 20.0:
            cur = self.current_position.pose.position
            self.send_position_setpoint(cur.x, cur.y, self.target_z)
            now = rospy.Time.now()
            if (now - last_req).to_sec() > 1.5:
                try:
                    if self.current_state.mode != 'OFFBOARD':
                        self.set_mode_client(custom_mode='OFFBOARD')
                    elif not self.current_state.armed:
                        self.arm_client(True)
                except rospy.ServiceException as exc:
                    rospy.logerr('MAVROS service error: %s', exc)
                last_req = now
            if self.current_state.mode == 'OFFBOARD' and self.current_state.armed:
                rospy.loginfo('OFFBOARD enabled and vehicle armed.')
                return True
            self.rate.sleep()

        rospy.logerr('Timeout switching to OFFBOARD / arming (mode=%s, armed=%s).',
                     self.current_state.mode, self.current_state.armed)
        return False

    def takeoff(self, height):
        self.target_z = height
        self.locked_yaw = self.now_yaw
        if not self.set_offboard_and_arm():
            return False

        # 保持 20 Hz setpoint 流等待 1.5s，避免触发 PX4 OFFBOARD 超时保护
        wait_start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - wait_start).to_sec() < 1.5:
            cur = self.current_position.pose.position
            self.send_position_setpoint(cur.x, cur.y, self.target_z)
            self.rate.sleep()

        self.home_x = self.current_position.pose.position.x
        self.home_y = self.current_position.pose.position.y
        self.locked_yaw = self.now_yaw
        rospy.loginfo('Home locked: (%.2f, %.2f), yaw=%.3f rad', self.home_x, self.home_y, self.locked_yaw)

        while not rospy.is_shutdown():
            self.send_position_setpoint(self.home_x, self.home_y, self.target_z)
            if abs(self.current_position.pose.position.z - self.target_z) < self.waypoint_z_tol:
                rospy.loginfo('Reached takeoff altitude %.2f m.', self.target_z)
                return True
            self.rate.sleep()
        return False

    def fly_to_waypoint(self, x, y, z, hover_sec=1.0):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.w = 1.0
        self.move_base_client.send_goal(goal)
        rospy.loginfo('Navigating to (%.2f, %.2f, %.2f)', x, y, z)

        self.target_z = z
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            if (rospy.Time.now() - start).to_sec() > self.segment_timeout:
                rospy.logwarn('Waypoint timeout (%.1fs), canceling goal.', self.segment_timeout)
                self.move_base_client.cancel_goal()
                return False

            err_z = self.target_z - self.current_position.pose.position.z
            v_z = max(-0.8, min(0.8, self.kp_z * err_z))
            self.send_velocity_setpoint(
                self.cmd_vel_data.linear.x,
                self.cmd_vel_data.linear.y,
                v_z,
            )

            if self.get_distance_to_target(x, y) < self.waypoint_xy_tol:
                self.move_base_client.cancel_goal()
                break
            self.rate.sleep()

        hover_start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - hover_start).to_sec() < hover_sec:
            self.send_position_setpoint(x, y, z)
            self.rate.sleep()
        return True

    def land(self):
        rospy.loginfo('Switching to AUTO.LAND...')
        try:
            self.set_mode_client(custom_mode='AUTO.LAND')
        except rospy.ServiceException as exc:
            rospy.logerr('Failed to set AUTO.LAND: %s', exc)


def load_waypoints(path):
    waypoints = []
    with open(path, 'r', encoding='utf-8') as f:
        for raw in f:
            line = raw.split('#', 1)[0].strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) >= 3:
                x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                hover = float(parts[3]) if len(parts) >= 4 else 1.0
                waypoints.append((x, y, z, hover))
    return waypoints


def main():
    parser = argparse.ArgumentParser(description='Mid-360L 2D move_base -> PX4 OFFBOARD bridge')
    parser.add_argument('--waypoints', default=None, help='Waypoint file path (x y z hover_sec)')
    parser.add_argument('--takeoff-z', type=float, default=1.2, help='Takeoff altitude in meters')
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node('navigation_controller', anonymous=False)
    wp_path = args.waypoints or rospy.get_param('~waypoint_file', DEFAULT_WAYPOINT_FILE)
    waypoints = load_waypoints(wp_path)
    rospy.loginfo('Loaded %d waypoints from %s', len(waypoints), wp_path)

    ctrl = NavBridgeController()
    rospy.sleep(2.0)

    if ctrl.takeoff(args.takeoff_z):
        for x, y, z, hover in waypoints:
            if rospy.is_shutdown():
                break
            ctrl.fly_to_waypoint(x, y, z, hover)
        ctrl.land()


if __name__ == '__main__':
    main()
