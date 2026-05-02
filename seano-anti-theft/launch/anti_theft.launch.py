from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='seano_anti_theft',
            executable='theft_node',
            name='theft_node',
            output='screen',
            parameters=[
                {
                    'connection_string': 'udpin:0.0.0.0:14550',
                    'baud_rate': 115200,
                    'source_system': 191,
                    'stream_rate_hz': 5,
                    'mqtt_enabled': True,
                    'mqtt_broker': 'broker.hivemq.com',
                    'mqtt_port': 1883,
                    'mqtt_topic': 'seano/telemetry/jenaya',
                    'mqtt_keepalive': 60,
                    'geofence_limit': 10.0,
                    'crit_tilt_deg': 10.0,
                    'tilt_confirm_time': 7.0,
                    'rc_failsafe_pwm': 975,
                    'mission_speed_margin': 1.5,
                }
            ]
        )
    ])