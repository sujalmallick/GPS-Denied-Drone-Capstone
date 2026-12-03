#!/usr/bin/env python3
"""
Master Gazebo Swarm Launch File (simulation/launch/gazebo_swarm.launch.py)
Capstone Technical Report - Section 5 & Section 10

Launches the full real-time pipeline:
1. Gazebo Harmonic (gz sim, DART physics) with the indoor arena (worlds/simple_world.sdf)
2. Three quadrotors rendered from models/quadrotor_px4.sdf (one namespace each):
   - drone_1 @ (-4.0, -6.0)   drone_2 @ (0.0, -6.0)   drone_3 @ (4.0, -6.0), fanned out at 135/90/45 deg
3. Flight stack (flight_stack:=...):
   - gazebo (default): Gazebo's MulticopterVelocityControl on every drone
   - px4: one PX4 SITL instance per drone (MAV_SYS_ID 1..3, MAVLink UDP 14540..14542) attached to
     the spawned model, EKF2 without GNSS fusing external vision (config/px4_params.yaml),
     plus one MAVROS node per drone under /{ns}/mavros
4. Localization (localization:=...):
   - ground_truth (default): /{ns}/odom = Gazebo odometry
   - vslam: the chosen drones (vslam_drones) carry an RGB-D camera and run RTAB-Map visual odometry;
     coordination/vslam_bridge.py publishes the estimate as /{ns}/odom (and to PX4 EKF2 via MAVROS
     vision_pose); Gazebo odometry moves to /{ns}/ground_truth/odom for evaluation only
5. ros_gz_bridge:
   Gazebo -> ROS: /clock (100 Hz relay), /{ns}/odom, /{ns}/ground_truth_pose, /{ns}/imu,
                  /{ns}/depth/image, /{ns}/depth/camera_info, /{ns}/camera/image (rgb_bridge:=true)
   ROS -> Gazebo: /{ns}/cmd_vel, /{ns}/enable  (gazebo flight stack only)
6. Swarm stack (coordination/launch/swarm_coordination.launch.py): depth mappers, flight
   controllers, map_merger, task_allocator, Gazebo overlay, optional RViz2

Usage:
    ros2 launch simulation gazebo_swarm.launch.py                       # ONE Gazebo window with swarm overlay
    ros2 launch simulation gazebo_swarm.launch.py flight_stack:=px4     # PX4 SITL + MAVROS per drone
    ros2 launch simulation gazebo_swarm.launch.py localization:=vslam   # RTAB-Map visual odometry
    ros2 launch simulation gazebo_swarm.launch.py rviz:=true            # + RViz2
    ros2 launch simulation gazebo_swarm.launch.py headless:=true rviz:=true   # physics server + RViz2 only
"""

import os
import re
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD_NAME = 'simple_world'
DRONES = [
    # namespace, x, y, yaw
    # Diverging initial headings (135, 90, 45 deg): the first depth views fan out instead of
    # overlapping, which is the largest single source of redundant coverage at take-off.
    ('drone_1', -4.0, -6.0, 2.3562),
    ('drone_2', 0.0, -6.0, 1.5708),
    ('drone_3', 4.0, -6.0, 0.7854),
]

# Depth camera profiles. 'realtime' keeps a 3-drone swarm near real time on a laptop (software
# sensor rendering under WSL2); the depth mapper samples the same number of rays in both.
SENSOR_PROFILES = {
    'realtime': {'__DEPTH_W__': '160', '__DEPTH_H__': '120', '__DEPTH_HZ__': '10'},
    'full': {'__DEPTH_W__': '320', '__DEPTH_H__': '240', '__DEPTH_HZ__': '30'},
}

# Identity colours, shared with the swarm overlay / RViz markers (coordination DRONE_COLORS)
DRONE_COLORS = {'drone_1': '0.01 0.52 0.78', 'drone_2': '0.96 0.62 0.04', 'drone_3': '0.55 0.36 0.96'}



def render_model(template, ns, profile, stack, vslam=False):
    sdf = template.replace('__NS__', ns).replace('__COLOR__', DRONE_COLORS.get(ns, '0.8 0.8 0.8'))
    for token, value in SENSOR_PROFILES[profile].items():
        if vslam and token in ('__DEPTH_W__', '__DEPTH_H__'):
            value = '320' if token == '__DEPTH_W__' else '240'   # visual odometry needs >= QVGA
        sdf = sdf.replace(token, value)
    if vslam:
        # The depth camera becomes an RGB-D camera (colour + registered depth, same intrinsics) with
        # a ROS optical frame id, as RTAB-Map's rgbd_odometry expects.
        start = sdf.index('<sensor name="depth_camera" type="depth_camera">')
        end = sdf.index('</sensor>', start)
        block = sdf[start:end]
        block = block.replace('type="depth_camera"', 'type="rgbd_camera"')
        block = block.replace(f'<topic>/{ns}/depth/image</topic>', f'<topic>/{ns}/rgbd</topic>')
        block = block.replace('<format>R_FLOAT32</format>', '<format>R8G8B8</format>')
        block = block.replace('<camera>', f'<camera>\n          <optical_frame_id>{ns}/camera_optical</optical_frame_id>', 1)
        sdf = sdf[:start] + block + sdf[end:]
        # Hide Gazebo's ground-truth odometry from PX4 EKF2 (it fuses VSLAM via MAVROS instead)
        start = sdf.index('name="gz::sim::systems::OdometryPublisher">')
        end = sdf.index('</plugin>', start)
        sdf = (sdf[:end] + f'  <odom_covariance_topic>/model/{ns}/odometry_with_covariance_groundtruth'
               f'</odom_covariance_topic>\n    ' + sdf[end:])
    if stack == 'px4':
        # PX4's gz_bridge drives the motors on /<model>/command/motor_speed; no Gazebo controller
        sdf = sdf.replace('__MOTOR_TOPIC__', 'command/motor_speed')
        sdf = re.sub(r'<!-- BEGIN_GAZEBO_VELOCITY_CONTROL -->.*?<!-- END_GAZEBO_VELOCITY_CONTROL -->',
                     '', sdf, flags=re.S)
    else:
        sdf = sdf.replace('__MOTOR_TOPIC__', 'gazebo/command/motor_speed')
    return sdf


def px4_instance(index, ns, px4_dir, params):
    """One PX4 SITL process attached to the already-spawned Gazebo model `ns`."""
    binary = Path(px4_dir) / 'build' / 'px4_sitl_default' / 'bin' / 'px4'
    if not binary.exists():
        raise RuntimeError(f'PX4 SITL binary not found at {binary}. Build it first: '
                           f'cd {px4_dir} && make px4_sitl')
    env = {
        'PX4_SYS_AUTOSTART': '4001',          # gz_x500 airframe defaults, overridden by params below
        'PX4_GZ_MODEL_NAME': ns,              # attach to the existing model instead of spawning one
        'PX4_GZ_STANDALONE': '1',             # Gazebo is already running (started by this launch file)
        'PX4_GZ_WORLD': WORLD_NAME,
    }
    env.update({f'PX4_PARAM_{name}': str(value) for name, value in params.items()})
    return ExecuteProcess(
        cmd=[str(binary), '-i', str(index), '-d'],
        cwd=str(px4_dir), additional_env=env, output='screen', name=f'px4_{ns}')


def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    world_path = LaunchConfiguration('world').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    stack = LaunchConfiguration('flight_stack').perform(context)
    if stack not in ('gazebo', 'px4'):
        raise RuntimeError(f"flight_stack must be 'gazebo' or 'px4', got '{stack}'")
    localization = LaunchConfiguration('localization').perform(context)
    if localization not in ('ground_truth', 'vslam'):
        raise RuntimeError(f"localization must be 'ground_truth' or 'vslam', got '{localization}'")
    vslam_arg = LaunchConfiguration('vslam_drones').perform(context)
    vslam_drones = set()
    if localization == 'vslam':
        vslam_drones = ({ns for ns, *_ in DRONES} if vslam_arg == 'all'
                        else {d.strip() for d in vslam_arg.split(',') if d.strip()})

    sim_dir = Path(get_package_share_directory('simulation'))
    model_template = (sim_dir / 'models' / 'quadrotor_px4.sdf').read_text()

    profile = LaunchConfiguration('sensor_profile').perform(context)
    if profile not in SENSOR_PROFILES:
        raise RuntimeError(f"sensor_profile must be one of {list(SENSOR_PROFILES)}, got '{profile}'")

    # 1. Gazebo Harmonic. The physics/sensor server always renders sensors off-screen (EGL) in its own
    # process; the GUI is a separate client process, so drawing the 3D view never stalls the physics
    # loop. (Under WSL2 the d3d12 GPU path is slower than llvmpipe for sensor read-back, so it is not
    # forced here; on a native NVIDIA Linux host EGL uses the GPU.)
    # model:// URIs (the arena textures) resolve through GZ_SIM_RESOURCE_PATH in server and GUI
    gz_env = {'GZ_SIM_RESOURCE_PATH': os.pathsep.join(
        p for p in (str(sim_dir / 'models'), os.environ.get('GZ_SIM_RESOURCE_PATH', '')) if p)}
    server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world_path],
        output='screen', name='gz_server', additional_env=gz_env)
    actions = [server]
    if not headless:
        # Open the GUI only after the drones are spawned (t = 3 s): a GUI client that is still
        # initialising when a model is created can miss it and never draw that drone.
        actions.append(TimerAction(period=7.0, actions=[ExecuteProcess(
            cmd=['gz', 'sim', '-g', '--gui-config', str(sim_dir / 'gui' / 'swarm_gui.config')],
            output='screen', name='gz_gui', additional_env=gz_env)]))

    # 2. Spawn one namespaced quadrotor per drone
    spawners = []
    for ns, x, y, yaw in DRONES:
        spawners.append(Node(
            package='ros_gz_sim', executable='create', name=f'spawn_{ns}', output='screen',
            arguments=['-world', WORLD_NAME, '-name', ns,
                       '-string', render_model(model_template, ns, profile, stack, ns in vslam_drones),
                       '-x', str(x), '-y', str(y), '-z', '0.1', '-Y', str(yaw)]))

    # 3. Flight stack processes
    if stack == 'px4':
        px4_dir = os.path.expanduser(LaunchConfiguration('px4_dir').perform(context))
        params = yaml.safe_load((sim_dir / 'config' / 'px4_params.yaml').read_text()) or {}
        post_boot = params.pop('post_boot', {}) or {}
        param_client = Path(px4_dir) / 'build' / 'px4_sitl_default' / 'bin' / 'px4-param'
        px4_procs, mavros_nodes, post_boot_procs = [], [], []
        for i, (ns, *_) in enumerate(DRONES):
            px4_procs.append(px4_instance(i, ns, px4_dir, params))
            # Parameters the airframe script would overwrite: set them once PX4 is up (retry ~10 s)
            for name, value in post_boot.items():
                post_boot_procs.append(ExecuteProcess(
                    cmd=['bash', '-c', f'for k in $(seq 10); do "{param_client}" --instance {i} set {name} {value} '
                                       f'&& exit 0; sleep 1; done; echo "failed to set {name} on PX4 {i}"; exit 1'],
                    cwd=str(param_client.parent.parent), output='screen', name=f'px4_param_{ns}_{name}'))
            mavros_nodes.append(Node(
                package='mavros', executable='mavros_node', namespace=ns, name='mavros', output='screen',
                parameters=[str(sim_dir / 'config' / 'mavros_params.yaml'), {
                    # PX4 SITL instance i: offboard MAVLink link local port 14580+i, remote 14540+i
                    'fcu_url': f'udp://:{14540 + i}@127.0.0.1:{14580 + i}',
                    'tgt_system': i + 1,             # PX4 SITL sets MAV_SYS_ID = instance + 1
                    'tgt_component': 1,
                }]))
        # PX4 attaches to the models, so start it after the spawners (t = 3 s), then MAVROS
        actions.append(TimerAction(period=6.0, actions=px4_procs))
        actions.append(TimerAction(period=9.0, actions=mavros_nodes + post_boot_procs))

    # 4. ROS <-> Gazebo bridges
    core_topics = []  # /clock is relayed at 100 Hz by coordination/clock_relay.py, not bridged at 500 Hz
    core_remaps = []
    camera_topics = []
    vslam_nodes = []
    for ns, x, y, yaw in DRONES:
        gz_imu = f'/world/{WORLD_NAME}/model/{ns}/link/base_link/sensor/imu_sensor/imu'
        core_topics += [
            f'/model/{ns}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/model/{ns}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            f'{gz_imu}@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ]
        if ns in vslam_drones:
            core_topics += [
                f'/{ns}/rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
                f'/{ns}/rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                f'/{ns}/rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ]
            core_remaps += [(f'/{ns}/rgbd/depth_image', f'/{ns}/depth/image')]
            vslam_nodes += [
                # base -> camera optical frame (camera 0.13 m ahead; optical: z forward, x right, y down)
                Node(package='tf2_ros', executable='static_transform_publisher', name=f'{ns}_camera_tf',
                     arguments=['--x', '0.13', '--y', '0', '--z', '0',
                                '--roll', '-1.5708', '--pitch', '0', '--yaw', '-1.5708',
                                '--frame-id', f'{ns}/vslam_base', '--child-frame-id', f'{ns}/camera_optical'],
                     parameters=[{'use_sim_time': True}]),
                Node(package='rtabmap_odom', executable='rgbd_odometry', namespace=ns, name='vslam_odometry',
                     output='screen',
                     parameters=[{'use_sim_time': True, 'frame_id': f'{ns}/vslam_base',
                                  'odom_frame_id': f'{ns}/vslam_odom', 'publish_tf': True,
                                  'approx_sync': False, 'wait_for_transform': 0.2,
                                  'Odom/Strategy': '0', 'Vis/MaxFeatures': '600', 'Vis/MinInliers': '12',
                                  'Odom/ResetCountdown': '1'}],
                     remappings=[('rgb/image', f'/{ns}/rgbd/image'), ('depth/image', f'/{ns}/depth/image'),
                                 ('rgb/camera_info', f'/{ns}/rgbd/camera_info'),
                                 ('odom', f'/{ns}/vslam/odom')]),
                Node(package='coordination', executable='vslam_bridge', name=f'vslam_bridge_{ns}',
                     output='screen',
                     parameters=[{'use_sim_time': True, 'namespace': ns, 'flight_stack': stack,
                                  'spawn_pose': [x, y, 0.07, yaw]}]),
            ]
        else:
            core_topics += [
                f'/{ns}/depth/image@sensor_msgs/msg/Image[gz.msgs.Image',
                f'/{ns}/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ]
        if stack == 'gazebo':
            core_topics += [
                f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                f'/{ns}/enable@std_msgs/msg/Bool]gz.msgs.Boolean',
            ]
        core_remaps += [
            # With VSLAM, /{ns}/odom is the visual estimate and Gazebo odometry is evaluation-only
            (f'/model/{ns}/odometry', f'/{ns}/ground_truth/odom' if ns in vslam_drones else f'/{ns}/odom'),
            (f'/model/{ns}/pose', f'/{ns}/ground_truth_pose'),
            (gz_imu, f'/{ns}/imu'),
        ]
        camera_topics.append(f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image')

    clock_relay = Node(package='coordination', executable='clock_relay', name='clock_relay', output='screen')
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge', output='screen',
        arguments=core_topics, remappings=core_remaps)
    # The 640x480 RGB streams are opt-in: once bridged, Gazebo renders all three cameras at 30 Hz,
    # which alone drops a laptop below real time.
    camera_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_camera_bridge', output='screen',
        arguments=camera_topics,
        condition=IfCondition(LaunchConfiguration('rgb_bridge')))

    # 5. Swarm autonomy + visualization, started once the drones exist
    coord_launch = Path(get_package_share_directory('coordination')) / 'launch' / 'swarm_coordination.launch.py'
    coordination = TimerAction(period=5.0 if stack == 'gazebo' else 10.0, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(coord_launch)),
        launch_arguments={
            'use_sim_time': 'true',
            'rviz': rviz,
            'lock_radius': LaunchConfiguration('lock_radius').perform(context),
            'altitude': LaunchConfiguration('altitude').perform(context),
            'drones': ','.join(ns for ns, *_ in DRONES),
            'world_file': world_path,
            'gz_overlay': 'false' if headless else 'true',
            'flight_stack': stack,
            'mapping_range': LaunchConfiguration('mapping_range').perform(context),
            'strict_regions': LaunchConfiguration('strict_regions').perform(context),
        }.items())])

    return actions + [TimerAction(period=3.0, actions=spawners), clock_relay, bridge, camera_bridge,
                      TimerAction(period=4.0, actions=vslam_nodes), coordination]


def generate_launch_description():
    sim_dir = Path(get_package_share_directory('simulation'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(sim_dir / 'worlds' / 'simple_world.sdf'),
                              description='Path to the Gazebo world file'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run the Gazebo physics/sensor server without its GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Also launch RViz2 mission control'),
        DeclareLaunchArgument('flight_stack', default_value='gazebo',
                              description="'gazebo' (built-in velocity controller) or 'px4' (PX4 SITL + MAVROS)"),
        DeclareLaunchArgument('localization', default_value='ground_truth',
                              description="'ground_truth' (Gazebo odometry) or 'vslam' (RTAB-Map visual odometry)"),
        DeclareLaunchArgument('vslam_drones', default_value='all',
                              description="Drones running VSLAM with localization:=vslam: 'all' or e.g. 'drone_1'"),
        DeclareLaunchArgument('px4_dir', default_value='~/PX4-Autopilot',
                              description='PX4-Autopilot checkout with a built px4_sitl_default target'),
        DeclareLaunchArgument('strict_regions', default_value='false',
                              description='Drones never explore a teammate k-means region (less overlap)'),
        DeclareLaunchArgument('mapping_range', default_value='8.0',
                              description='Max depth range (m) used for mapping and coordination'),
        DeclareLaunchArgument('lock_radius', default_value='2.0',
                              description='Algorithm 1 spatial exclusion radius (m)'),
        DeclareLaunchArgument('altitude', default_value='1.5', description='Exploration altitude (m)'),
        DeclareLaunchArgument('rgb_bridge', default_value='false',
                              description='Bridge the 640x480 RGB cameras to /{ns}/camera/image'),
        DeclareLaunchArgument('sensor_profile', default_value='realtime',
                              description="Depth camera profile: 'realtime' (160x120 @ 10 Hz) or "
                                          "'full' (320x240 @ 30 Hz, for GPU hosts)"),
        OpaqueFunction(function=launch_setup),
    ])
