#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from folding_drone_msgs.msg import FDOrientationNED
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Float32
import math
import os
from folding_drone.source_paths import REPO_ROOT   # cloned repository, see folding_drone/source_paths.py
import sys
sys.path.append(os.path.join(REPO_ROOT, 'morphocopter_planning/config'))
from mpc_selection import MPC_SETTINGS_DIR   # 'split' (acados_mpc3) or 'mono' (acados_mpc), set in config/mpc_selection.py
sys.path.append(MPC_SETTINGS_DIR)
from common import lidar_latency_compensation, lidar_latency   # settings live in the selected MPC's common.py
from morphocopter_planning.pose_history import PoseHistory


class LidarDataForwarder(Node):
    """
    A ROS2 node that forwards LaserScan messages from
    /model/folding_drone/lidar → /scan
    """

    def __init__(self):
        super().__init__('lidar_data_forwarder')

        # Initialize the transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_broadcaster1 = TransformBroadcaster(self)

        # Create subscriber
        self.subscription = self.create_subscription(
            LaserScan,
            '/model/folding_drone/lidar',
            self.lidar_callback_simulation,
            10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback_hardware,
            10
        )

        # Create publisher
        self.publisher_simulation = self.create_publisher(
            LaserScan,
            '/scan_final_simulation',
            10
        )

        self.publisher_hardware = self.create_publisher(
            LaserScan,
            '/scan_final_hardware',
            10
        )
        
        qos_policy = rclpy.qos.QoSProfile(reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                                          history=rclpy.qos.HistoryPolicy.KEEP_LAST,
                                          depth=10)
        self.vehicle_orientation_subscription = self.create_subscription(FDOrientationNED, '/folding_drone/out/vehicle_orientation', self.vehicle_orientation_callback, qos_profile=qos_policy)
        self.vehicle_local_position_subscription = self.create_subscription(VehicleLocalPosition,'/folding_drone/out/vehicle_local_position',self.vehicle_local_position_callback, qos_profile=qos_policy)  

        # subscribe to the joint angle command to offset the front axis due to joint angle change
        self.actual_joint_angle_subscriptions = self.create_subscription(Float32, '/folding_drone/out/actual_joint_angle', self.actual_joint_angle_callback, qos_profile=qos_policy)

        
        self.vehicle_orientation = FDOrientationNED()
        self.vehicle_orientation.q = [1.0, 0.0, 0.0, 0.0]

        self.vehicle_local_position = VehicleLocalPosition()
        self.vehicle_local_position.x = 0.0
        self.vehicle_local_position.y = 0.0
        self.vehicle_local_position.z = 0.0

        self.actual_joint_angle = 0.0

        # ---- LiDAR latency compensation (add-on, settings in the selected MPC's common.py), same as lidar_data_processor ----
        # True: the map_ENU -> lidar TF is built from the pose at (now - lidar_latency), so the raw scan
        #       in RViz is drawn with the attitude it was actually captured at
        self.pose_history = PoseHistory(maxlen=1000)

        self.get_logger().info('Forwarding /model/folding_drone/lidar → /scan')

    def lidar_callback_simulation(self, msg: LaserScan):
        """Republish the LaserScan message adding frame id"""
        
        t = TransformStamped()

        # Read message content and assign it to corresponding tf variables
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map_ENU'
        t.child_frame_id = 'base_lidar'

        # The drone's attitude from the message (assuming q is [w, x, y, z])
        q, p = self.scan_pose(t.header.stamp)
        t.transform.rotation.w = float(q[0])
        t.transform.rotation.x = float(q[2])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = -float(q[3])

        t.transform.translation.x = float(p[1])
        t.transform.translation.y = float(p[0])
        t.transform.translation.z = -float(p[2])
        # Send the transformation
        self.tf_broadcaster.sendTransform(t)


        # t1 = TransformStamped()
        # t1.header.stamp = self.get_clock().now().to_msg()
        # t1.header.frame_id = 'base_lidar_joint_angle'
        # t1.child_frame_id = 'base_lidar' # This depends joint angle
        # t1.transform.translation.x = 0.0
        # t1.transform.translation.y = 0.0
        # t1.transform.translation.z = 0.0
        # t1.transform.rotation.w = math.cos(self.actual_joint_angle / 2.0)
        # t1.transform.rotation.x = 0.0
        # t1.transform.rotation.y = 0.0
        # t1.transform.rotation.z = math.sin(self.actual_joint_angle / 2.0)
        # self.tf_broadcaster1.sendTransform(t1)

        t2 = TransformStamped()
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.header.frame_id = 'base_lidar'
        t2.child_frame_id = 'base_laser'

        t2.transform.translation.x = 0.0
        t2.transform.translation.y = 0.0
        t2.transform.translation.z = 0.0
        t2.transform.rotation.w = 0.70710678
        t2.transform.rotation.x = 0.0
        t2.transform.rotation.y = 0.0
        t2.transform.rotation.z = 0.70710678

        self.tf_broadcaster1.sendTransform(t2)

        msg.header.frame_id = 'base_laser'  # Ensure correct frame
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_simulation.publish(msg)

    def lidar_callback_hardware(self, msg: LaserScan):
        """Republish the LaserScan message adding frame id"""
        
        t = TransformStamped()

        # Read message content and assign it to corresponding tf variables
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map_ENU'
        t.child_frame_id = 'base_laser_aligned'
        # The drone's attitude from the message (assuming q is [w, x, y, z])
        q, p = self.scan_pose(t.header.stamp)
        t.transform.rotation.w = float(q[0])
        t.transform.rotation.x = float(q[2])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = -float(q[3])
        t.transform.translation.x = float(p[1])
        t.transform.translation.y = float(p[0])
        t.transform.translation.z = -float(p[2])
        self.tf_broadcaster.sendTransform(t)



        # t1 = TransformStamped()
        # t1.header.stamp = self.get_clock().now().to_msg()
        # t1.header.frame_id = 'base_laser_aligned_joint_angle'
        # t1.child_frame_id = 'base_laser_aligned' # This depends joint angle
        # t1.transform.translation.x = 0.0
        # t1.transform.translation.y = 0.0
        # t1.transform.translation.z = 0.0
        # t1.transform.rotation.w = math.cos(self.actual_joint_angle / 2.0)
        # t1.transform.rotation.x = 0.0
        # t1.transform.rotation.y = 0.0
        # t1.transform.rotation.z = math.sin(self.actual_joint_angle / 2.0)
        # self.tf_broadcaster1.sendTransform(t1)




        t2 = TransformStamped()
        t2.header.stamp = self.get_clock().now().to_msg()
        t2.header.frame_id = 'base_laser_aligned'
        t2.child_frame_id = 'base_laser' # This depends on lidar sensor mounting
        t2.transform.translation.x = 0.0
        t2.transform.translation.y = 0.0
        t2.transform.translation.z = 0.0
        t2.transform.rotation.w = 0.3007058
        t2.transform.rotation.x = 0.0
        t2.transform.rotation.y = 0.0
        t2.transform.rotation.z = 0.953717
        self.tf_broadcaster1.sendTransform(t2)



        msg.header.frame_id = 'base_laser'  # Ensure correct frame
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_hardware.publish(msg)

    def scan_pose(self, stamp):
        """Vehicle pose (NED quaternion, NED position) to use for a scan stamped `stamp`."""
        q = None
        p = None
        if lidar_latency_compensation:
            t_pose = stamp.sec + stamp.nanosec * 1e-9 - lidar_latency
            q = self.pose_history.orientation_at(t_pose)
            p = self.pose_history.position_at(t_pose)
        if q is None:
            q = self.vehicle_orientation.q
        if p is None:
            p = [self.vehicle_local_position.x, self.vehicle_local_position.y, self.vehicle_local_position.z]
        return q, p

    def vehicle_orientation_callback(self, msg: FDOrientationNED):
        self.vehicle_orientation.q = msg.q
        self.pose_history.add_orientation(self.get_clock().now().nanoseconds * 1e-9, msg.q)

    def vehicle_local_position_callback(self, msg):
        self.vehicle_local_position = msg
        self.pose_history.add_position(self.get_clock().now().nanoseconds * 1e-9, [msg.x, msg.y, msg.z])

    def actual_joint_angle_callback(self,msg):
            # self.get_logger().info(f"Received actual joint angle: {msg.data}")
            self.actual_joint_angle = msg.data


def main(args=None):
    rclpy.init(args=args)
    node = LidarDataForwarder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
