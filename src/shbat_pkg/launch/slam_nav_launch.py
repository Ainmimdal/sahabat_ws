"""
SLAM Toolbox Navigation Launch File

This launch file provides full navigation with 2D SLAM mapping/localization.
Optimized for Orin Nano with async SLAM processing.

Usage:
  # Mapping mode (create new map)
  ros2 launch shbat_pkg slam_nav_launch.py

  # Localization mode (use saved map)
  ros2 launch shbat_pkg slam_nav_launch.py mode:=localization map_file:=/path/to/map

  # Save map after mapping
  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '/home/sahabat/maps/my_map'}}"

What this launches:
  1. Robot state publisher (URDF)
  2. Base controller (motor driver + wheel odometry)
  3. LIDAR driver + scan filter
  4. IMU driver
  5. EKF sensor fusion
  6. slam_toolbox (mapping or localization)
  7. Nav2 stack
  8. RViz2
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

# The persistent remote bringup already owns the serial devices. Avoid probing
# those live ports again when a managed navigation-only child is launched.
if os.environ.get('SAHABAT_SKIP_DEVICE_DETECTION') == '1':
    lidar_port, imu_port, motor_port = None, None, '/dev/motor'
else:
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    try:
        from sahabat_launch import smart_detect_devices
        lidar_port, imu_port, motor_port = smart_detect_devices()
    except Exception as e:
        print(f"Warning: Could not import device detection: {e}")
        lidar_port, imu_port, motor_port = None, None, '/dev/motor'

# Try to load saved pose from previous session
SAVED_POSE_FILE = os.path.expanduser('~/.ros/sahabat_saved_pose.yaml')
saved_pose = {'initial_pose_x': 0.0, 'initial_pose_y': 0.0, 'initial_pose_yaw': 0.0}
try:
    if os.path.exists(SAVED_POSE_FILE):
        with open(SAVED_POSE_FILE, 'r') as f:
            saved_pose = yaml.safe_load(f)
            print(f"[slam_nav_launch] Loaded saved pose: x={saved_pose['initial_pose_x']}, y={saved_pose['initial_pose_y']}, yaw={saved_pose['initial_pose_yaw']}")
except Exception as e:
    print(f"[slam_nav_launch] Could not load saved pose: {e}")


def _read_dock_pose(path):
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError):
        return None
    dock = data.get('dock') if isinstance(data, dict) else None
    if not dock:
        return None
    try:
        return [float(dock['x']), float(dock['y']), float(dock['yaw'])]
    except (KeyError, TypeError, ValueError):
        return None


def load_dock_pose(maps_directory, map_id):
    if not map_id:
        return None
    candidates = [
        maps_directory / 'waypoint_sets' / map_id / 'dock.yaml',
        maps_directory / map_id / 'dock.yaml',
    ]
    for path in candidates:
        pose = _read_dock_pose(path)
        if pose is not None:
            return pose
    return None


def _map_yaml_path(map_file):
    path = Path(map_file).expanduser()
    if path.suffix == '.yaml':
        return path
    if path.is_dir():
        return path / 'map.yaml'
    return path.with_suffix('.yaml')


def _keepout_candidates(map_file):
    map_yaml = _map_yaml_path(map_file)
    map_stem = map_yaml.with_suffix('')
    candidates = [
        map_stem.with_name(f'{map_stem.name}_keepout.yaml'),
    ]
    if map_yaml.name == 'map.yaml':
        candidates.insert(0, map_yaml.parent / 'keepout.yaml')
    else:
        candidates.append(map_yaml.parent / map_stem.name / 'keepout.yaml')
    return map_yaml, candidates


def _validate_keepout_metadata(map_yaml, keepout_yaml):
    try:
        map_data = yaml.safe_load(map_yaml.read_text(encoding='utf-8')) or {}
        mask_data = yaml.safe_load(
            keepout_yaml.read_text(encoding='utf-8')
        ) or {}
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f'Could not read keepout mask metadata: {error}')

    for key in ('resolution', 'origin'):
        if map_data.get(key) != mask_data.get(key):
            raise RuntimeError(
                f'Keepout mask {key} must match {map_yaml}'
            )
    origin = mask_data.get('origin', [])
    if len(origin) < 3 or float(origin[2]) != 0.0:
        raise RuntimeError('Keepout mask origin yaw must be 0.0')
    image = Path(str(mask_data.get('image', '')))
    if not image.is_absolute():
        image = keepout_yaml.parent / image
    if not image.is_file():
        raise RuntimeError(f'Keepout mask image does not exist: {image}')


def generate_launch_description():

    pkg_name = 'shbat_pkg'
    pkg_share = get_package_share_directory(pkg_name)

    # ========== Launch Arguments ==========

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='mapping',
        description='SLAM mode: mapping or localization'
    )
    mode = LaunchConfiguration('mode')

    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='',
        description='Path to map file for localization (without extension)'
    )
    map_file = LaunchConfiguration('map_file')

    maps_directory_arg = DeclareLaunchArgument(
        'maps_directory',
        default_value='~/sahabat_ws/maps',
        description='Directory containing saved maps and waypoint sets'
    )
    maps_directory = LaunchConfiguration('maps_directory')

    map_id_arg = DeclareLaunchArgument(
        'map_id',
        default_value='',
        description='Saved map file stem, e.g. rdlfront'
    )
    map_id = LaunchConfiguration('map_id')

    use_keepout_arg = DeclareLaunchArgument(
        'use_keepout',
        default_value='true',
        description='Use a per-map keepout mask when one is available',
    )
    use_keepout = LaunchConfiguration('use_keepout')

    keepout_mask_file_arg = DeclareLaunchArgument(
        'keepout_mask_file',
        default_value='',
        description='Optional explicit keepout mask YAML path',
    )
    keepout_mask_file = LaunchConfiguration('keepout_mask_file')
    keepout_enabled = LaunchConfiguration('keepout_enabled')

    use_lidar_arg = DeclareLaunchArgument(
        'use_lidar',
        default_value='true' if lidar_port else 'false',
        description='Enable LIDAR'
    )
    use_lidar = LaunchConfiguration('use_lidar')

    use_imu_arg = DeclareLaunchArgument(
        'use_imu',
        default_value='true' if imu_port else 'false',
        description='Enable IMU'
    )
    use_imu = LaunchConfiguration('use_imu')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz'
    )
    use_rviz = LaunchConfiguration('use_rviz')

    use_foxglove_arg = DeclareLaunchArgument(
        'use_foxglove',
        default_value='false',
        description='Launch Foxglove bridge for remote visualization'
    )
    use_foxglove = LaunchConfiguration('use_foxglove')

    use_zed_arg = DeclareLaunchArgument(
        'use_zed',
        default_value='false',
        description='Enable the ZED left image for AprilTag detection'
    )
    use_zed = LaunchConfiguration('use_zed')

    use_apriltag_arg = DeclareLaunchArgument(
        'use_apriltag',
        default_value='false',
        description=(
            'Detect fixed AprilTags and use saved tag landmarks to seed AMCL'
        ),
    )
    use_apriltag = LaunchConfiguration('use_apriltag')

    localization_backend_arg = DeclareLaunchArgument(
        'localization_backend',
        default_value='amcl',
        choices=['amcl', 'slam_toolbox'],
        description='Saved-map localization backend in localization mode'
    )
    localization_backend = LaunchConfiguration('localization_backend')

    use_api_arg = DeclareLaunchArgument(
        'use_api',
        default_value='false',
        description='Launch API Bridge for Pi/LLM control'
    )
    use_api = LaunchConfiguration('use_api')

    use_mapping_panel_arg = DeclareLaunchArgument(
        'use_mapping_panel',
        default_value='true',
        description='Open the simple map naming and saving panel'
    )
    use_mapping_panel = LaunchConfiguration('use_mapping_panel')

    continue_mapping_arg = DeclareLaunchArgument(
        'continue_mapping',
        default_value='false',
        description='In mapping mode, load the posegraph named by map_file at startup'
    )
    continue_mapping = LaunchConfiguration('continue_mapping')

    joy_cmd_topic_arg = DeclareLaunchArgument(
        'joy_cmd_topic',
        default_value='cmd_vel',
        description='Joystick output; remote core overrides this safely'
    )
    joy_cmd_topic = LaunchConfiguration('joy_cmd_topic')

    smoothed_cmd_topic_arg = DeclareLaunchArgument(
        'smoothed_cmd_topic',
        default_value='cmd_vel',
        description='Smoothed Nav2 output; remote core overrides this safely'
    )
    smoothed_cmd_topic = LaunchConfiguration('smoothed_cmd_topic')

    operator_safety_arg = DeclareLaunchArgument(
        'operator_safety', default_value='false'
    )
    operator_safety = LaunchConfiguration('operator_safety')

    use_hardware_arg = DeclareLaunchArgument(
        'use_hardware',
        default_value='true',
        description='Start physical hardware, sensors, joystick, and odometry'
    )
    use_hardware = LaunchConfiguration('use_hardware')

    def hardware_and(feature):
        return IfCondition(PythonExpression([
            "'", use_hardware, "' == 'true' and '", feature, "' == 'true'"
        ]))

    def zed_apriltag_hardware_condition():
        return IfCondition(PythonExpression([
            "'", use_hardware, "' == 'true' and '",
            mode, "' == 'localization' and '",
            localization_backend, "' == 'amcl' and '",
            use_zed, "' == 'true' and '", use_apriltag, "' == 'true'",
        ]))

    use_saved_initial_pose_arg = DeclareLaunchArgument(
        'use_saved_initial_pose',
        default_value='false',
        description='Seed AMCL from saved/launch pose instead of unlocalized',
    )
    use_saved_initial_pose = LaunchConfiguration('use_saved_initial_pose')

    # Initial pose for localization mode - defaults to saved pose from last session
    initial_pose_x_arg = DeclareLaunchArgument(
        'initial_pose_x',
        default_value=str(saved_pose.get('initial_pose_x', 0.0)),
        description='Initial X position for localization (auto-loaded from saved pose)'
    )
    initial_pose_x = LaunchConfiguration('initial_pose_x')

    initial_pose_y_arg = DeclareLaunchArgument(
        'initial_pose_y',
        default_value=str(saved_pose.get('initial_pose_y', 0.0)),
        description='Initial Y position for localization (auto-loaded from saved pose)'
    )
    initial_pose_y = LaunchConfiguration('initial_pose_y')

    initial_pose_yaw_arg = DeclareLaunchArgument(
        'initial_pose_yaw',
        default_value=str(saved_pose.get('initial_pose_yaw', 0.0)),
        description='Initial yaw (radians) for localization (auto-loaded from saved pose)'
    )
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    motor_port_arg = DeclareLaunchArgument(
        'motor_port',
        default_value=motor_port if motor_port else '/dev/motor',
        description='Motor controller serial port'
    )
    motor_port_cfg = LaunchConfiguration('motor_port')

    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value=lidar_port if lidar_port else '/dev/ttyUSB1',
        description='LIDAR serial port'
    )
    lidar_port_cfg = LaunchConfiguration('lidar_port')

    imu_port_arg = DeclareLaunchArgument(
        'imu_port',
        default_value=imu_port if imu_port else '/dev/ttyUSB2',
        description='IMU serial port'
    )
    imu_port_cfg = LaunchConfiguration('imu_port')

    # ========== Robot Description (URDF) ==========

    # Keep the base URDF unchanged; the AprilTag-only ZED frames are added by
    # guarded static publishers below.
    xacro_file = os.path.join(pkg_share, 'urdf', 'sahabat_robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        condition=IfCondition(use_hardware)
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        condition=IfCondition(use_hardware)
    )

    # ========== Base Controller ==========

    base_controller = Node(
        package='shbat_pkg',
        executable='base_controller',
        name='base_controller',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            {'port': motor_port_cfg},
            {'baudrate': 115200},
            {'wheel_radius': 0.0875},  # 175mm diameter / 2
            {'wheel_base': 0.33},
            {'publish_odom_tf': False},     # EKF publishes TF
            {'odom_frame': 'odom'},
            {'base_frame': 'base_link'},
            {'odom_topic': 'wheel_odom'},
            # The ZLAC appears to restart its ramp on every new target, so
            # with 200/500 ms ramps it lagged Nav2's continuously changing
            # commands by 0.5-1 s (time constants grew with how often the
            # command changed). Short ramps let it follow; the velocity
            # smoother and joy2cmd rate limiter shape the motion instead.
            {'accel_time_ms': 50},
            {'decel_time_ms': 50},
            {'quick_stop_decel_time_ms': 10},
            {'max_linear_vel': 0.5},     # Conservative indoor navigation cap
            {'max_angular_vel': 1.5},
            {'cmd_vel_timeout': 0.5},
            {'odom_rate': 20.0},
        ],
        condition=IfCondition(use_hardware)
    )

    # ========== LIDAR ==========

    lidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[
            {'channel_type': 'serial'},
            {'serial_port': lidar_port_cfg},
            {'serial_baudrate': 1000000},
            {'frame_id': 'lidar_link'},
            {'angle_min': -3.14},
            {'angle_max': 3.14},
            {'inverted': False},
            {'clockwise': True},
            {'angle_compensate': True},
            {'scan_mode': 'DenseBoost'},
        ],
        remappings=[('scan', 'scan_raw')],  # Route through scan_filter
        condition=hardware_and(use_lidar)
    )

    scan_filter_config = os.path.join(pkg_share, 'config', 'scan_filter.yaml')
    scan_filter_node = Node(
        package='shbat_pkg',
        executable='scan_filter',
        name='scan_filter',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[scan_filter_config],
        condition=hardware_and(use_lidar)
    )

    # ========== IMU ==========

    imu_node = Node(
        package='witmotion_ros2',
        executable='witmotion_ros2',
        name='witmotion_node',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'port': imu_port_cfg,
            'baud_rate': 115200,
            'update_rate': 50.0,
            'frame_id': 'imu_link',
            'topic_name': '/witmotion',
            # The driver otherwise publishes all-zero covariances. The EKF
            # fuses only gyro z; (0.01 rad/s)^2 matches the 2026-10-05 spin
            # calibration and makes it outweigh wheel vyaw (0.01) ~100:1.
            'imu_angular_velocity_covariance': [
                1e-4, 0.0, 0.0,
                0.0, 1e-4, 0.0,
                0.0, 0.0, 1e-4,
            ],
        }],
        remappings=[('/witmotion/imu', '/imu')],
        condition=hardware_and(use_imu)
    )

    # ========== ZED Camera (AprilTag image only) ==========

    # ZED common config
    zed_config_common = os.path.join(
        get_package_share_directory('zed_wrapper'), 'config', 'common_stereo.yaml')
    zed_config_camera = os.path.join(
        get_package_share_directory('zed_wrapper'), 'config', 'zed2i.yaml')

    # Static transform: base_link -> zed_camera_link
    # Adjust these values based on where ZED is mounted on your robot!
    # x=forward, y=left, z=up (in meters)
    # base_link is at wheel axle height (8.75cm above floor for 175mm wheels)
    # ZED is 67cm from floor, so Z = 67 - 8.75 = 58.25cm
    zed_static_tf = Node(
        condition=zed_apriltag_hardware_condition(),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='zed_base_link_tf',
        arguments=[
            '--x', '0.05',      # 5cm forward from base_link
            '--y', '0.0',       # centered
            '--z', '0.5825',    # 58.25cm above base_link (67cm from floor - 8.75cm axle height)
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'zed2i_camera_link',  # Match ZED camera_name
        ],
    )

    # ZED Wrapper component
    # Position tracking disabled - we use our own EKF for odometry
    # Internal camera TFs will be published via additional static transforms below
    zed_wrapper_component = ComposableNode(
        package='zed_components',
        namespace='zed',
        plugin='stereolabs::ZedCamera',
        name='zed_node',
        parameters=[
            zed_config_common,
            zed_config_camera,
            {
                'general.camera_name': 'zed2i',
                'general.camera_model': 'zed2i',
                # VGA keeps the camera light on the saturated Jetson. HD720
                # colour frames (~3.7 MB) were mostly dropped between
                # processes (0-3 fps reached apriltag); VGA grey at 10 fps
                # costs ~33% of one core for ZED + apriltag together
                # (2026-10-05 bench). Tag range is shorter than at HD720.
                'general.grab_resolution': 'VGA',
                'general.grab_frame_rate': 15,
                'general.pub_frame_rate': 10.0,
                # AprilTag needs only the rectified left image and camera info.
                # NONE prevents depth and point-cloud generation.
                'depth.depth_mode': 'NONE',
                # Position tracking - DISABLED (we use EKF)
                'pos_tracking.pos_tracking_enabled': False,
                'pos_tracking.publish_tf': False,
                'pos_tracking.publish_map_tf': False,
                # Disable features we don't need
                'object_detection.od_enabled': False,
                'body_tracking.bt_enabled': False,
                'sensors.publish_imu_tf': False,
                # Plain ROS images for apriltag_ros (no NITROS type negotiation).
                'debug.disable_nitros': True,
            }
        ],
        extra_arguments=[{'use_intra_process_comms': True}]
    )

    # ZED internal camera TFs (since pos_tracking is disabled, ZED won't publish these)
    # These are the transforms from zed_camera_link to the optical frames
    # Values from ZED 2i specs: left camera is 6cm from center
    zed_left_camera_tf = Node(
        condition=zed_apriltag_hardware_condition(),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='zed_left_camera_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.06',      # Left camera is 6cm to the left
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'zed2i_camera_link',
            '--child-frame-id', 'zed2i_left_camera_frame',
        ],
    )

    # Optical frame has different orientation (Z forward, X right, Y down)
    zed_left_optical_tf = Node(
        condition=zed_apriltag_hardware_condition(),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='zed_left_optical_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '-1.5708',   # -90 degrees
            '--pitch', '0.0',
            '--yaw', '-1.5708',    # -90 degrees
            '--frame-id', 'zed2i_left_camera_frame',
            '--child-frame-id', 'zed2i_left_camera_optical_frame',
        ],
    )

    # The wrapper publishes only the camera stream required by AprilTag detection.
    zed_container = ComposableNodeContainer(
        condition=zed_apriltag_hardware_condition(),
        name='zed_container',
        namespace='zed',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            zed_wrapper_component,
        ],
        output='screen',
    )

    # ========== EKF Sensor Fusion ==========

    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config],
        remappings=[
            ('odometry/filtered', 'odom'),
        ],
        condition=IfCondition(use_hardware)
    )

    # ========== SLAM Toolbox (Mapping Mode Only) ==========

    slam_config_mapping = os.path.join(pkg_share, 'config', 'slam_toolbox.yaml')

    # Mapping mode - use slam_toolbox. Continuing a saved session is loaded at
    # node startup because post-start deserialize can block on large graphs.
    slam_toolbox_mapping = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config_mapping],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'mapping' and '",
            continue_mapping, "' != 'true'"
        ]))
    )

    def continue_mapping_setup(context, *_args, **_kwargs):
        if mode.perform(context) != 'mapping':
            return []
        if continue_mapping.perform(context).lower() != 'true':
            return []
        return [Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                slam_config_mapping,
                {
                    'map_file_name': map_file.perform(context),
                    'map_start_pose': [
                        float(initial_pose_x.perform(context)),
                        float(initial_pose_y.perform(context)),
                        float(initial_pose_yaw.perform(context)),
                    ],
                    'map_start_at_dock': False,
                },
            ],
        )]

    slam_toolbox_continue_mapping = OpaqueFunction(
        function=continue_mapping_setup
    )

    # ========== Saved-map Localization ==========

    amcl_config = os.path.join(pkg_share, 'config', 'amcl.yaml')

    # Map server - serves the saved map
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            amcl_config,
            {'yaml_filename': [map_file, '.yaml']}
        ],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '",
            localization_backend, "' == 'amcl'"
        ]))
    )

    # AMCL - Adaptive Monte Carlo Localization (supports 2D Pose Estimate!)
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            amcl_config,
            {
                # If initial pose is provided via launch args, use it
                # Otherwise falls back to global localization from amcl.yaml
                'set_initial_pose': ParameterValue(
                    use_saved_initial_pose, value_type=bool
                ),
                'initial_pose.x': initial_pose_x,
                'initial_pose.y': initial_pose_y,
                'initial_pose.yaw': initial_pose_yaw,
            }
        ],
        remappings=[
            ('scan', '/scan')
        ],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '",
            localization_backend, "' == 'amcl'"
        ]))
    )

    # Lifecycle manager for map_server and amcl
    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'autostart': True,
            'use_sim_time': False,
            'node_names': ['map_server', 'amcl']
        }],
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '",
            localization_backend, "' == 'amcl'"
        ]))
    )

    apriltag_config = os.path.join(
        pkg_share, 'config', 'apriltag_landmarks.yaml'
    )
    apriltag_condition = IfCondition(PythonExpression([
        "'", mode, "' == 'localization' and '",
        localization_backend, "' == 'amcl' and '",
        use_zed, "' == 'true' and '", use_apriltag, "' == 'true'",
    ]))
    apriltag_detector = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag',
        output='screen',
        parameters=[apriltag_config],
        remappings=[
            # Grey image: apriltag detects on mono8 anyway, and it is a
            # quarter of the BGRA colour image to copy between processes.
            ('image_rect', '/zed/zed_node/left_gray/image_rect_gray'),
            ('camera_info', '/zed/zed_node/left/camera_info'),
            ('detections', '/apriltag/detections'),
        ],
        condition=apriltag_condition,
    )
    apriltag_landmark_manager = Node(
        package='shbat_pkg',
        executable='apriltag_landmark_manager',
        name='apriltag_landmark_manager',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            apriltag_config,
            {
                'maps_directory': maps_directory,
                'map_id': map_id,
                'map_file': map_file,
            },
        ],
        condition=apriltag_condition,
    )

    def keepout_setup(context, *_args, **_kwargs):
        context.launch_configurations['keepout_enabled'] = 'false'
        if mode.perform(context) != 'localization':
            return []
        if use_keepout.perform(context).lower() not in ('true', '1', 'yes', 'on'):
            return []

        explicit = keepout_mask_file.perform(context).strip()
        map_value = map_file.perform(context).strip()
        if not map_value:
            if explicit:
                raise RuntimeError(
                    'keepout_mask_file requires a localization map_file'
                )
            return []

        map_yaml, candidates = _keepout_candidates(map_value)
        if explicit:
            mask_yaml = Path(explicit).expanduser()
            if mask_yaml.suffix != '.yaml':
                mask_yaml = mask_yaml.with_suffix('.yaml')
            if not mask_yaml.is_file():
                raise RuntimeError(
                    f'Explicit keepout mask does not exist: {mask_yaml}'
                )
        else:
            mask_yaml = next(
                (candidate for candidate in candidates if candidate.is_file()),
                None,
            )
            if mask_yaml is None:
                return [LogInfo(msg='No keepout mask found; filter disabled')]

        if not map_yaml.is_file():
            raise RuntimeError(
                f'Cannot validate keepout mask; map YAML is missing: {map_yaml}'
            )
        _validate_keepout_metadata(map_yaml, mask_yaml)
        context.launch_configurations['keepout_enabled'] = 'true'

        filter_mask_server = Node(
            package='nav2_map_server',
            executable='map_server',
            name='keepout_filter_mask_server',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'yaml_filename': str(mask_yaml),
                'topic_name': 'keepout_filter_mask',
                'frame_id': 'map',
            }],
        )
        filter_info_server = Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='keepout_costmap_filter_info_server',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'type': 0,
                'filter_info_topic': 'keepout_costmap_filter_info',
                # Costmaps live in namespaces. Use an absolute topic so both
                # filters subscribe to the one mask server instead of looking
                # for local_costmap/global_costmap-relative mask topics.
                'mask_topic': '/keepout_filter_mask',
                'base': 0.0,
                'multiplier': 1.0,
            }],
        )
        lifecycle_manager = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_keepout_filter',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'keepout_filter_mask_server',
                    'keepout_costmap_filter_info_server',
                ],
            }],
        )
        return [
            LogInfo(msg=f'Using keepout mask: {mask_yaml}'),
            filter_mask_server,
            filter_info_server,
            lifecycle_manager,
        ]

    keepout_nodes = OpaqueFunction(function=keepout_setup)

    slam_config_localization = os.path.join(
        pkg_share, 'config', 'slam_toolbox_localization.yaml'
    )

    def resolve_slam_localization_setup(context, *_args, **_kwargs):
        if mode.perform(context) != 'localization':
            return []
        if localization_backend.perform(context) != 'slam_toolbox':
            return []

        raw_map = Path(map_file.perform(context)).expanduser()
        maps_dir = Path(maps_directory.perform(context)).expanduser()
        resolved_map_id = map_id.perform(context).strip()
        if not resolved_map_id and raw_map.name:
            resolved_map_id = raw_map.stem
        candidates = []
        if raw_map.suffix in ('.yaml', '.pgm', '.posegraph', '.data'):
            candidates.append(raw_map.with_suffix(''))
        candidates.append(raw_map)
        if raw_map.is_dir():
            candidates.insert(0, raw_map / 'session')
            candidates.append(raw_map / 'map')

        map_stem = None
        for candidate in candidates:
            if (
                candidate.with_suffix('.posegraph').exists()
                and candidate.with_suffix('.data').exists()
            ):
                map_stem = candidate
                break

        if map_stem is None:
            checked = ', '.join(str(path) for path in candidates)
            raise RuntimeError(
                'SLAM Toolbox localization needs serialized map files '
                '(.posegraph and .data). Checked stems: ' + checked
            )

        use_saved_pose = use_saved_initial_pose.perform(context).lower() in (
            'true', '1', 'yes', 'on'
        )
        overrides = {'map_file_name': str(map_stem)}
        if use_saved_pose:
            overrides.update({
                'map_start_at_dock': False,
                'map_start_pose': [
                    float(initial_pose_x.perform(context)),
                    float(initial_pose_y.perform(context)),
                    float(initial_pose_yaw.perform(context)),
                ],
            })
        else:
            dock_pose = load_dock_pose(maps_dir, resolved_map_id)
            if dock_pose is not None:
                overrides.update({
                    'map_start_at_dock': False,
                    'map_start_pose': dock_pose,
                })
                print(
                    '[slam_nav_launch] Auto-initializing SLAM Toolbox from '
                    f'dock pose for {resolved_map_id}: {dock_pose}'
                )
            else:
                overrides['map_start_at_dock'] = True
                print(
                    '[slam_nav_launch] No dock pose found for '
                    f'{resolved_map_id}; SLAM Toolbox will use the serialized '
                    'session start and may need RViz 2D Pose Estimate.'
                )

        print(
            '[slam_nav_launch] Using SLAM Toolbox localization map stem: '
            f'{map_stem}'
        )
        return [
            Node(
                package='slam_toolbox',
                executable='localization_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[slam_config_localization, overrides],
            ),
            Node(
                package='shbat_pkg',
                executable='slam_toolbox_initial_pose',
                name='slam_toolbox_initial_pose',
                output='screen',
                parameters=[{'map_file_name': str(map_stem)}],
            ),
        ]

    slam_toolbox_localization = OpaqueFunction(
        function=resolve_slam_localization_setup
    )

    # ========== Joystick Control ==========

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        condition=IfCondition(use_hardware)
    )

    joy2cmd = Node(
        package='shbat_pkg',
        executable='joy2cmd',
        name='joy2cmd',
        output='screen',
        remappings=[('cmd_vel', joy_cmd_topic)],
        parameters=[{
            'max_linear_speed': ParameterValue(PythonExpression([
                "0.20 if '", operator_safety, "' == 'true' else 0.5"
            ]), value_type=float),
            'max_angular_speed': ParameterValue(PythonExpression([
                "0.60 if '", operator_safety, "' == 'true' else 1.0"
            ]), value_type=float),
            'allow_estop_clear': ParameterValue(PythonExpression([
                "False if '", operator_safety, "' == 'true' else True"
            ]), value_type=bool),
        }],
        condition=IfCondition(use_hardware)
    )

    # ========== Nav2 Stack ==========

    nav2_config = os.path.join(pkg_share, 'config', 'nav2_odom_only.yaml')
    nav2_localization_overrides = os.path.join(
        pkg_share,
        'config',
        'nav2_localization_overrides.yaml',
    )
    nav2_keepout_overrides = os.path.join(
        pkg_share,
        'config',
        'nav2_keepout_overrides.yaml',
    )
    nav2_mode_overrides = PythonExpression([
        "'", nav2_localization_overrides, "' if '", mode,
        "' == 'localization' else '", nav2_config, "'",
    ])
    nav2_filter_overrides = PythonExpression([
        "'", nav2_keepout_overrides, "' if '", keepout_enabled,
        "' == 'true' else '", nav2_localization_overrides,
        "' if '", mode, "' == 'localization' else '", nav2_config, "'",
    ])
    nav2_parameters = [
        nav2_config,
        nav2_mode_overrides,
        nav2_filter_overrides,
    ]
    nav_to_pose_bt = os.path.join(
        pkg_share,
        'behavior_trees',
        'navigate_to_pose_replan_if_path_invalid.xml',
    )
    nav_through_poses_bt = os.path.join(
        pkg_share,
        'behavior_trees',
        'navigate_through_poses_smooth_replan.xml',
    )

    nav2_lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'smoother_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    nav2_controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters,
        remappings=[('cmd_vel', 'cmd_vel_nav')]
    )

    nav2_planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters
    )

    nav2_smoother = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters
    )

    nav2_behaviors = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters,
        remappings=[('cmd_vel', 'cmd_vel_nav')],
    )

    nav2_bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            *nav2_parameters,
            {
                'default_nav_to_pose_bt_xml': nav_to_pose_bt,
                'default_nav_through_poses_bt_xml': nav_through_poses_bt,
            },
        ]
    )

    nav2_waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters
    )

    nav2_velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=nav2_parameters,
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),
            ('cmd_vel_smoothed', 'cmd_vel_nav_unchecked')
        ]
    )

    # Slows and stops autonomous motion in front of people. If it is not
    # running, no autonomous command reaches the arbiter.
    nav2_collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            os.path.join(
                pkg_share, 'config', 'collision_monitor_operator.yaml'
            ),
            {
                'cmd_vel_in_topic': 'cmd_vel_nav_unchecked',
                'cmd_vel_out_topic': smoothed_cmd_topic,
            },
        ],
    )

    nav2_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'autostart': True},
            {'node_names': nav2_lifecycle_nodes},
            # Notice a crashed node and bring navigation up again once it has
            # respawned. AMCL and the EKF do not respawn: a fresh one would
            # have forgotten where the robot is.
            {'bond_timeout': 10.0},
            {'attempt_respawn_reconnection': True},
        ]
    )

    # ========== RViz ==========

    rviz_config = os.path.join(pkg_share, 'rviz', 'slam_nav.rviz')
    if not os.path.exists(rviz_config):
        rviz_config = ''

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config] if rviz_config else [],
        condition=IfCondition(use_rviz)
    )

    mapping_panel = Node(
        package='shbat_pkg',
        executable='mapping_control_panel',
        name='mapping_control_panel',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'mapping' and '",
            use_mapping_panel, "' == 'true'"
        ]))
    )

    # ========== Foxglove Bridge (for remote visualization) ==========

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'send_buffer_limit': 10000000,
            'use_compression': True,
        }],
        condition=IfCondition(use_foxglove)
    )

    # ========== API Bridge (Pi/LLM Integration) ==========

    api_bridge = Node(
        package='shbat_pkg',
        executable='api_bridge',
        name='api_bridge',
        output='screen',
        condition=IfCondition(use_api)
    )

    # ========== Auto Pose Saver ==========
    # Runs in background, saves pose whenever you use 2D Pose Estimate in RViz
    # Next launch will automatically use the saved pose

    auto_pose_saver = Node(
        package='shbat_pkg',
        executable='pose_saver_auto',
        name='auto_pose_saver',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", mode, "' == 'localization' and '",
            use_saved_initial_pose, "' == 'true'"
        ]))
    )

    # ========== Return Launch Description ==========

    return LaunchDescription([
        # Arguments
        mode_arg,
        map_file_arg,
        maps_directory_arg,
        map_id_arg,
        use_keepout_arg,
        keepout_mask_file_arg,
        use_lidar_arg,
        use_imu_arg,
        use_rviz_arg,
        use_foxglove_arg,
        use_zed_arg,
        use_apriltag_arg,
        localization_backend_arg,
        use_api_arg,
        use_mapping_panel_arg,
        continue_mapping_arg,
        joy_cmd_topic_arg,
        smoothed_cmd_topic_arg,
        operator_safety_arg,
        use_hardware_arg,
        use_saved_initial_pose_arg,
        motor_port_arg,
        lidar_port_arg,
        imu_port_arg,
        initial_pose_x_arg,
        initial_pose_y_arg,
        initial_pose_yaw_arg,

        # Robot description
        robot_state_publisher,
        joint_state_publisher,

        # Sensors
        lidar_node,
        scan_filter_node,
        imu_node,

        # ZED camera (AprilTag image only)
        zed_static_tf,
        zed_left_camera_tf,
        zed_left_optical_tf,
        zed_container,

        # Motor controller
        base_controller,

        # EKF
        ekf_node,

        # SLAM Toolbox (mapping mode only)
        slam_toolbox_mapping,
        slam_toolbox_continue_mapping,

        # Saved-map localization mode
        map_server,
        amcl_node,
        lifecycle_manager_localization,
        apriltag_detector,
        apriltag_landmark_manager,
        slam_toolbox_localization,
        keepout_nodes,

        # Auto pose saver (localization mode only)
        auto_pose_saver,

        # Joystick
        joy_node,
        joy2cmd,

        # Nav2 stack
        nav2_controller,
        nav2_planner,
        nav2_smoother,
        nav2_behaviors,
        nav2_bt_navigator,
        nav2_waypoint_follower,
        nav2_velocity_smoother,
        nav2_collision_monitor,
        nav2_lifecycle_manager,

        # RViz
        rviz_node,
        mapping_panel,

        # Foxglove (remote visualization)
        foxglove_bridge,
        api_bridge,
    ])
