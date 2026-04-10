from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    controller_node = Node(
        name='dual_epos_node',
        package='epos_control',
        executable='joint_control',
        output='screen',
        parameters=[
            {
                'can_channel': 'can0',

                # Joint 2 (EPOS ID 4)
                'eds_file_j2': '/home/jesusgj/ros2_ws/src/epos_control/eds_files/flat90.eds',  # <-- update path
                'j2_node_id': 5,
                'j2_angle_min': -5.0,   #-180 = -1036800
                'j2_angle_max': 170.0,     #180 =  1036800
                'j2_counts_min': -28800.0, 
                'j2_counts_max': 979200.0,  
                'j2_profile_velocity': 350,
                'j2_profile_acceleration': 1000,
                'j2_profile_deceleration': 1000,
                'j2_initial_angle': 0.0,
                'j2_topic': '/arm_teleop/joint2',

                # Joint 3 (EPOS ID 5)
                'eds_file_j3': '/home/jesusgj/ros2_ws/src/epos_control/eds_files/joint3.eds',  # <-- update path
                'j3_node_id': 4,
                'j3_angle_min': -160.0,   # -180 = -819200
                'j3_angle_max': 170.0, 
                'j3_counts_min': -728178.0,
                'j3_counts_max': 773689.0,
                'j3_profile_velocity': 500,
                'j3_profile_acceleration': 1000,
                'j3_profile_deceleration': 1000,
                'j3_initial_angle': -146.0,
                'j3_topic': '/arm_teleop/joint3',
            }],
    )


    return LaunchDescription([controller_node])