#!/usr/bin/env python3
import rospy
import math
from geometry_msgs.msg import PoseStamped, Twist
from mavros_msgs.msg import PositionTarget
from tf import transformations


class NavigationController:
    def __init__(self):
        # 发布者
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=10)
        self.setpoint_pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=10)

        # 订阅者
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.current_position_callback)

        # 成员变量
        self.current_position = PoseStamped()
        self.now_yaw = 0.0
        self.cmd_vel_data = Twist()
        self.rate = rospy.Rate(20)  # 20 Hz

        # 高度 PID 参数
        self.target_z = 0.0  # 目标高度
        self.kp_z = 1.5  # Z轴比例系数

        # 到达目标点容差 (米)
        self.waypoint_xy_tol = 0.5

    def get_goal(self, x, y):
        """发送 2D 目标点给 move_base"""
        MB_goal = PoseStamped()
        MB_goal.header.stamp = rospy.Time.now()
        MB_goal.header.frame_id = "map"
        MB_goal.pose.position.x = x
        MB_goal.pose.position.y = y
        MB_goal.pose.orientation.w = 1.0  # 忽略朝向
        self.goal_pub.publish(MB_goal)
        rospy.loginfo("Sent goal to move_base: x=%.2f, y=%.2f", x, y)

    def cmd_vel_callback(self, msg):
        # 限幅保护
        if abs(msg.linear.x) <= 2.0 and abs(msg.linear.y) <= 2.0:
            self.cmd_vel_data = msg
        else:
            rospy.logwarn("Received high speed cmd_vel, clamping!")

    def current_position_callback(self, msg):
        self.current_position = msg
        # 提取当前偏航角
        q = [msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w]
        self.now_yaw = transformations.euler_from_quaternion(q)[2]

    def get_distance_to_target(self, target_x, target_y):
        """计算当前位置与目标点的 XY 平面距离"""
        dx = self.current_position.pose.position.x - target_x
        dy = self.current_position.pose.position.y - target_y
        return math.hypot(dx, dy)

    def send_velocity_setpoint(self, v_x_body, v_y_body, v_z, yaw_rate):
        """将机体坐标系速度转换为本地坐标系速度，并发送给飞控"""
        setpoint = PositionTarget()
        setpoint.header.stamp = rospy.Time.now()
        setpoint.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        # 规范的 Type Mask 设置：忽略位置和加速度，使用速度和偏航角速率
        # 1+2+4(忽略XYZ位置) + 64+128+256(忽略XYZ加速度) + 1024(忽略偏航角) = 1479
        setpoint.type_mask = 1479

        # 核心：坐标旋转 (机体坐标系 -> 本地坐标系)
        cos_yaw = math.cos(self.now_yaw)
        sin_yaw = math.sin(self.now_yaw)
        v_x_local = v_x_body * cos_yaw - v_y_body * sin_yaw  # 东向速度
        v_y_local = v_x_body * sin_yaw + v_y_body * cos_yaw  # 北向速度

        setpoint.velocity.x = v_x_local
        setpoint.velocity.y = v_y_local
        setpoint.velocity.z = v_z  # Z轴速度由 PID 计算得出
        setpoint.yaw_rate = yaw_rate  # 偏航角速率

        self.setpoint_pub.publish(setpoint)

    def send_position_setpoint(self, x, y, z):
        """到达目标点后，发送位置设定点精确悬停"""
        setpoint = PositionTarget()
        setpoint.header.stamp = rospy.Time.now()
        setpoint.coordinate_frame = PositionTarget.FRAME_LOCAL_NED

        # 忽略速度和加速度，使用位置和偏航角
        # 8+16+32(忽略XYZ速度) + 64+128+256(忽略XYZ加速度) + 2048(忽略偏航角速率) = 2552
        setpoint.type_mask = 2552

        setpoint.position.x = x
        setpoint.position.y = y
        setpoint.position.z = z
        setpoint.yaw = self.now_yaw  # 保持当前朝向悬停

        self.setpoint_pub.publish(setpoint)

    def navigation_target(self, x, y, z):
        self.target_z = z  # 记录目标高度

        # 【关键修复】等待发布者与 move_base 建立连接，否则第一条消息会被丢弃！
        rospy.loginfo("Waiting for publisher to connect...")
        rospy.sleep(0.6)

        self.get_goal(x, y)

        rospy.loginfo("Start navigating to x=%.2f, y=%.2f, z=%.2f", x, y, z)

        while not rospy.is_shutdown():
            # 核心：高度 PID 保持，不能直接用 cmd_vel.linear.z (它是0)
            err_z = self.target_z - self.current_position.pose.position.z
            v_z_pid = self.kp_z * err_z

            # 执行导航飞行
            self.send_velocity_setpoint(
                v_x_body=self.cmd_vel_data.linear.x,
                v_y_body=self.cmd_vel_data.linear.y,
                v_z=v_z_pid,
                yaw_rate=self.cmd_vel_data.angular.z
            )

            # 核心：使用真实 XY 距离判断是否到达目标点，不再用速度判断
            dist = self.get_distance_to_target(x, y)
            if dist < self.waypoint_xy_tol:
                rospy.loginfo("Reached target waypoint! Distance: %.2f", dist)
                break

            self.rate.sleep()

        # 到达目标点后，悬停 2 秒稳定姿态（原 waypoint_release 逻辑）
        rospy.loginfo("Hovering at target position for 2 seconds...")
        hover_start = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - hover_start).to_sec() < 2.0:
            self.send_position_setpoint(x, y, z)
            self.rate.sleep()

        rospy.loginfo("Waypoint task completed.")


if __name__ == "__main__":
    rospy.init_node('navigation_controller', anonymous=True)
    my_navigation = NavigationController()

    # 等待飞控连接 (实飞时需要确保已解锁并切换OFFBOARD)
    rospy.sleep(2.0)

    # 执行导航任务 (X, Y, Z)
    my_navigation.navigation_target(3.0, 0.0, 1.0)
