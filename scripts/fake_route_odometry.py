#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""假里程计：沿航点文件匀速"飞行"，用于原地测试避障链路。

目的：手持/原地测试时，飞机物理上不动，但 tracker 需要一个"到达航点"的
里程计才能切段。本节点按航点文件生成一条匀速轨迹发布到 /Odometry_global，
同时广播 map->body 的 TF，让整个链路认为飞机正在沿航线飞行。

真实雷达点云照常输入，避障据此检测前方障碍。

用法:
    rosrun indooruav_waypoint fake_route_odometry.py \
        _route:=<waypoints.yaml> _speed:=0.5 _loop:=false

参数:
    ~route    航点文件路径（默认 hover_test_lab.yaml）
    ~speed    巡航速度 m/s（默认 0.5）
    ~loop     到达终点后是否循环（默认 false，停在终点）
    ~topic    发布话题（默认 /Odometry_global）
    ~frame    父坐标系（默认 map）
    ~child    子坐标系（默认 body）
    ~rate     发布频率 Hz（默认 30）
"""

import math
import os
import sys

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


def load_waypoints(path):
    """读取航点文件，返回 [(x, y, z, yaw_rad), ...]。"""
    try:
        import yaml
    except ImportError:
        rospy.logfatal("需要 python3-yaml")
        sys.exit(1)

    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or 'waypoints' not in data:
        raise ValueError(f"{path}: 缺少 waypoints 字段")

    points = []
    for i, node in enumerate(data['waypoints']):
        try:
            points.append((
                float(node['x']), float(node['y']), float(node['z']),
                math.radians(float(node.get('yaw_deg', 0.0))),
            ))
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f"{path}: 第 {i} 个航点无效: {e}")
    if not points:
        raise ValueError(f"{path}: 航点列表为空")
    return points


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class FakeRouteOdometry:
    def __init__(self):
        default_route = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'waypoints', 'hover_test_lab.yaml')

        self.route = rospy.get_param('~route', default_route)
        self.speed = float(rospy.get_param('~speed', 0.5))
        self.loop = bool(rospy.get_param('~loop', False))
        self.topic = rospy.get_param('~topic', '/Odometry_global')
        self.parent_frame = rospy.get_param('~frame', 'map')
        self.child_frame = rospy.get_param('~child', 'body')
        self.rate = float(rospy.get_param('~rate', 30.0))

        if self.speed <= 0:
            raise ValueError("速度必须大于 0")

        self.points = load_waypoints(self.route)
        # 累计弧长，用于按距离插值
        self.segments = []
        total = 0.0
        for i in range(1, len(self.points)):
            a, b = self.points[i - 1], self.points[i]
            length = math.sqrt(sum((b[k] - a[k]) ** 2 for k in range(3)))
            self.segments.append((total, total + length, a, b, length))
            total += length
        self.total_length = total
        if self.total_length <= 0:
            raise ValueError("航线总长度为 0，无法生成轨迹")

        self.pub = rospy.Publisher(self.topic, Odometry, queue_size=1)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.seq = 0

        rospy.loginfo("[FAKE_ODOM] 航线=%s 航点=%d 总长=%.2fm 速度=%.2fm/s 预计耗时=%.1fs",
                      os.path.basename(self.route), len(self.points),
                      self.total_length, self.speed, self.total_length / self.speed)

    def sample(self, distance):
        """按累计距离取位姿 (x, y, z, yaw)。"""
        if distance >= self.total_length:
            x, y, z, yaw = self.points[-1]
            return x, y, z, yaw
        for start, end, a, b, length in self.segments:
            if start <= distance <= end and length > 1e-9:
                t = (distance - start) / length
                return (a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        a[2] + (b[2] - a[2]) * t,
                        a[3] + (b[3] - a[3]) * t)
        x, y, z, yaw = self.points[-1]
        return x, y, z, yaw

    def run(self):
        start = rospy.Time.now()
        rate = rospy.Rate(self.rate)
        announced = set()

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start).to_sec()
            distance = self.speed * elapsed

            reached_end = distance >= self.total_length
            if reached_end and self.loop:
                # 循环时重置起点，让 tracker 持续认为在飞
                start = rospy.Time.now()
                distance = 0.0
                reached_end = False
                announced.clear()

            x, y, z, yaw = self.sample(min(distance, self.total_length))
            now = rospy.Time.now()

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = self.parent_frame
            odom.child_frame_id = self.child_frame
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.position.z = z
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            # 速度前馈：tracker 会读 twist 做参考，这里给个非零值
            odom.twist.twist.linear.x = self.speed if not reached_end else 0.0
            self.pub.publish(odom)

            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = self.parent_frame
            tf.child_frame_id = self.child_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = z
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

            # 每经过一个航点打印一次，方便观察进度和切段
            for i, (sx, sy, sz, _) in enumerate(self.points):
                if i not in announced and distance >= sum(
                        math.sqrt(sum((self.points[k][j] - self.points[k - 1][j]) ** 2
                                      for j in range(3)))
                        for k in range(1, i + 1)) - 1e-6:
                    announced.add(i)
                    rospy.loginfo("[FAKE_ODOM] 到达航点 #%d (%.2f, %.2f, %.2f) 进度 %.1f%%",
                                  i, sx, sy, sz, 100.0 * distance / self.total_length)

            if reached_end:
                rospy.loginfo("[FAKE_ODOM] 已到达航线终点，停止推进（可 Ctrl+C 退出）")

            rate.sleep()


def main():
    rospy.init_node('fake_route_odometry')
    try:
        node = FakeRouteOdometry()
    except Exception as e:
        rospy.logfatal("[FAKE_ODOM] 启动失败: %s", e)
        sys.exit(1)
    try:
        node.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
