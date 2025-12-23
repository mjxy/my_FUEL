#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import numpy as np
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseStamped
import sensor_msgs.point_cloud2 as pc2

class TopicChecker:
    def __init__(self):
        rospy.init_node('topic_checker', anonymous=True)
        
        self.cloud_count = 0
        self.pose_count = 0
        
        rospy.Subscriber('/camera/depth/points', PointCloud2, self.cloud_callback)
        rospy.Subscriber('/mavros/local_position/pose', PoseStamped, self.pose_callback)
        
        rospy.loginfo("开始检查话题数据...")
        
    def cloud_callback(self, msg):
        self.cloud_count += 1
        if self.cloud_count % 10 == 0:
            points = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
            if len(points) > 0:
                points_array = np.array(points)
                rospy.loginfo(f"点云 #{self.cloud_count}:")
                rospy.loginfo(f"  点数: {len(points)}")
                rospy.loginfo(f"  X范围: [{np.min(points_array[:,0]):.2f}, {np.max(points_array[:,0]):.2f}]")
                rospy.loginfo(f"  Y范围: [{np.min(points_array[:,1]):.2f}, {np.max(points_array[:,1]):.2f}]")
                rospy.loginfo(f"  Z范围: [{np.min(points_array[:,2]):.2f}, {np.max(points_array[:,2]):.2f}]")
                rospy.loginfo(f"  坐标系: {msg.header.frame_id}")
                
                # 检查异常值
                has_nan = np.any(np.isnan(points_array))
                has_inf = np.any(np.isinf(points_array))
                if has_nan or has_inf:
                    rospy.logwarn(f"  警告: 包含 NaN={has_nan}, Inf={has_inf}")
            else:
                rospy.logwarn(f"点云 #{self.cloud_count}: 空点云!")
                
    def pose_callback(self, msg):
        self.pose_count += 1
        if self.pose_count % 10 == 0:
            rospy.loginfo(f"位姿 #{self.pose_count}:")
            rospy.loginfo(f"  位置: [{msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}, {msg.pose.position.z:.2f}]")
            rospy.loginfo(f"  坐标系: {msg.header.frame_id}")

if __name__ == '__main__':
    try:
        checker = TopicChecker()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
