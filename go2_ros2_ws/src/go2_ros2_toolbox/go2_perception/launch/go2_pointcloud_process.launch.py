from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='go2_perception', executable='cloud_accumulation',
            remappings=[
                ('cloud', '/trans_cloud')
                ],
            name='cloud_accumulation'
        ),
        Node(
            package='go2_perception', executable='pointcloud_to_laserscan_node',
            remappings=[
                ('cloud_in', '/trans_cloud'), 
                ('scan', '/scan')
                ],
            parameters=[{
                # Keep LaserScan at the physical sensor origin. AMCL and the
                # obstacle layer then use base_link -> utlidar_lidar (+0.22 m)
                # instead of incorrectly ray-tracing from the body center.
                'target_frame': 'utlidar_lidar',
                'transform_tolerance': 0.20,
                # cloud_accumulation has already removed the estimated floor.
                # Keep returns down to the base of posts/low obstacles; -0.30
                # discarded everything below about 43 cm above the floor.
                'min_height': -0.70,
                'max_height': 0.80,
                'angle_min': -3.14,  # -M_PI/2
                'angle_max': 3.14,  # M_PI/2
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.25,
                'range_min': 0.10,
                'range_max': 20.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan_node'
        )
    ])
