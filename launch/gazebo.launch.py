import math
import os
import re
import subprocess
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rugged_sim')
    bridge_file = os.path.join(pkg_share, 'config', 'bridge.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'forest_ground-50-medium.world')
    default_gui_config = os.path.join(pkg_share, 'config', 'gazebo_gui.config')

    # Read the public primary emitter once so presets and argument help stay
    # synchronized with the authored model instead of duplicating its values.
    fog_model_file = os.path.join(
        pkg_share, 'models', 'Fog Generator', 'model.sdf')
    fog_base_size = [1.2, 1.2, 0.6]
    fog_base_particle_size = 0.65
    fog_default_rate = None
    try:
        fog_root = ET.parse(fog_model_file).getroot()
        primary = fog_root.find(
            "./model/link[@name='fog_link']/"
            "particle_emitter[@name='emitter']")
        if primary is not None:
            size_values = [
                float(v) for v in primary.findtext('size', '').split()]
            particle_values = [
                float(v) for v in primary.findtext('particle_size', '').split()]
            rate_value = float(primary.findtext('rate', ''))
            if len(size_values) == 3 and particle_values:
                fog_base_size = size_values
                fog_base_particle_size = particle_values[0]
                fog_default_rate = rate_value
    except (OSError, ET.ParseError, TypeError, ValueError):
        # Keep the previous fallback behavior; Gazebo will report a malformed
        # or missing model when it loads the world.
        pass

    # Shared only when a position override must finish before emission.
    fog_wait_file = os.path.join(
        tempfile.gettempdir(), f'rugged_sim_fog_{uuid.uuid4().hex}.ready')

    # Robots selectable with the 'robot' launch argument. Each entry
    # holds the xacro to expand and the extra xacro arguments it takes:
    # the vl400 model exposes gpu/organize_cloud, the bunker model
    # (urdf/bunker.xacro) takes none.
    robots = {
        'vl400': {
            'xacro': os.path.join(pkg_share, 'urdf', 'vl400.xacro'),
            'xacro_args': ('gpu', 'organize_cloud'),
        },
        'bunker': {
            'xacro': os.path.join(pkg_share, 'urdf', 'bunker.xacro'),
            'xacro_args': (),
        },
    }

    # Let gz resolve package:// mesh URIs inside the URDF and
    # model:// URIs inside the world file. gz rewrites parcel URIs as
    # model://<package>/<path>, so the share directory that contains this
    # package's folder has to be searchable. Both robots are described in
    # this package, so one entry covers them.
    share_root = os.path.dirname(pkg_share)
    models_dir = os.path.join(pkg_share, 'models')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        [share_root, models_dir, os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
    )

    # Custom gz-sim systems built by this package: the TrackVisual tread
    # plate animation (libvl400-track-visual-system.so) and the Livox
    # lidar simulation plugin (liblivox_laser_simulation.so).
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
        [
            os.path.join(get_package_prefix('rugged_sim'), 'lib'),
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
        ]
    )

    world = LaunchConfiguration('world')
    gui_config = LaunchConfiguration('gui_config')
    robot = LaunchConfiguration('robot')
    gpu = LaunchConfiguration('gpu')
    organize_cloud = LaunchConfiguration('organize_cloud')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    headless = LaunchConfiguration('headless')
    fog_enabled = LaunchConfiguration('fog_enabled')
    fog_x = LaunchConfiguration('fog_x')
    fog_y = LaunchConfiguration('fog_y')
    fog_z = LaunchConfiguration('fog_z')
    fog_intensity = LaunchConfiguration('fog_intensity')
    fog_size = LaunchConfiguration('fog_size')
    wind_x = LaunchConfiguration('wind_x')
    wind_y = LaunchConfiguration('wind_y')
    wind_z = LaunchConfiguration('wind_z')

    # Per-world spawn poses. The terrains have different ground
    # elevations at the spawn area, so a fixed z either buries the
    # robot inside the terrain mesh or drops it from far above.
    spawn_poses = {
        'forest_ground-50-easy.world':   (0.0, 20.0, 4.1),
        'forest_ground-50-medium.world': (0.0, 20.0, 4.9),
        'forest_ground-50-hard.world':   (0.0, 20.0, 5.6),
        'forest_ground-100-easy.world':   (0.0, 20.0, 4.1),
        'forest_ground-100-medium.world': (0.0, 20.0, 4.9),
        'forest_ground-100-hard.world':   (0.0, 20.0, 5.6),
        'forest_ground-200-easy.world':   (0.0, 40.0, 4.6),
        'forest_ground-200-medium.world': (0.0, 40.0, 5.1),
        'forest_ground-200-hard.world':   (0.0, 40.0, 5.7),
    }

    # Per-robot spawn height offset applied on top of the table above.
    # Those heights drop the robot ~1.7 m onto the terrain, which the
    # vl400 takes on its 2.4 m tracks. The bunker is only 0.69 m long and
    # 0.33 m tall, so the same drop onto a slope tumbles it onto its back
    # before it ever drives. It spawns 1.4 m lower instead - still clear
    # of the ground at the spawn point of every world, but landing gently.
    # An explicit z:= launch argument still overrides the result.
    spawn_z_offset = {
        'vl400': 0.0,
        'bunker': -1.4,
    }

    # Gazebo (gz-sim) with the selected world, running on start.
    # headless:=true runs the server only ('-s') with offscreen
    # rendering for the sensors.
    gz_args = [
        world,
        ' -r ',
        IfElseSubstitution(headless, ' -s --headless-rendering', ''),
        ' --gui-config ',
        gui_config,
    ]
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    def after_success(action, next_actions, description):
        """Run dependent actions only after a process exits with code zero."""
        def on_exit(event, context):
            if event.returncode != 0:
                print(
                    f'[rugged_sim] {description} failed with exit code '
                    f'{event.returncode}; skipping dependent actions',
                    file=sys.stderr)
                return None
            if callable(next_actions):
                return next_actions(context)
            return next_actions

        return RegisterEventHandler(
            OnProcessExit(target_action=action, on_exit=on_exit))

    # Expand the selected robot's xacro once, then use the result for
    # both robot_state_publisher (the TF tree) and the Gazebo spawn.
    def launch_robot(context):
        robot_arg = robot.perform(context)
        cfg = robots.get(robot_arg)
        if cfg is None:
            raise RuntimeError(
                f"unknown robot '{robot_arg}', expected one of: "
                + ', '.join(sorted(robots)))

        # Spawn pose: the per-world table provides the defaults, and any
        # explicit x/y/z launch argument overrides just that axis (so
        # z:= alone works). Worlds missing from the table fall back to
        # (0, 0, 0.5) instead of empty create arguments.
        world_path = world.perform(context)
        user = [x.perform(context), y.perform(context), z.perform(context)]
        base = spawn_poses.get(os.path.basename(world_path), (0.0, 0.0, 0.5))
        base = (base[0], base[1],
                base[2] + spawn_z_offset.get(robot_arg, 0.0))
        spawn_pose = tuple(
            float(value) if value else base[i] for i, value in enumerate(user))
        yaw_arg = yaw.perform(context)

        xacro_cmd = ['xacro', cfg['xacro']]
        for arg in cfg['xacro_args']:
            xacro_cmd.append(arg + ':=' + LaunchConfiguration(arg).perform(context))
        urdf_out = os.path.join(
            tempfile.gettempdir(), robot_arg + '_spawn.urdf')
        with open(urdf_out, 'w') as f:
            subprocess.run(xacro_cmd, check=True, stdout=f)
        with open(urdf_out) as f:
            urdf_text = f.read()

        create = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', robot_arg,
                '-file', urdf_out,
                '-x', str(spawn_pose[0]),
                '-y', str(spawn_pose[1]),
                '-z', str(spawn_pose[2]),
                '-Y', str(yaw_arg),
            ],
            output='screen',
        )
        return [
            # launch_fog is defined before the launch starts. Deferring it
            # until create exits avoids both the old fixed delay and a race
            # with robot creation.
            after_success(
                create,
                lambda context: OpaqueFunction(function=launch_fog),
                'Robot creation'),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': urdf_text, 'use_sim_time': True}],
                output='screen',
            ),
            create,
        ]

    spawn = OpaqueFunction(function=launch_robot)

    # ROS <-> Gazebo transport bridge (see config/bridge.yaml).
    # The /joint_states bridge entry is world-scoped: gz publishes it as
    # /world/<world>/model/<robot>/joint_state, where <world> is the
    # INTERNAL name of the world file (<world name="...">, which can
    # differ from the filename, e.g. robot.world is "default"). The
    # config file carries the default world's name and the vl400 model
    # name; patch in the world actually launched and the selected robot,
    # so /joint_states (and with it the joint TF on the ROS side) keeps
    # flowing for every world/robot combination.
    def launch_bridge(context):
        world_path = world.perform(context)
        robot_arg = robot.perform(context)
        world_name = 'forest_ground-100-easy'
        try:
            with open(world_path) as wf:
                match = re.search(r'<world\s+name="([^"]+)"', wf.read())
            if match:
                world_name = match.group(1)
        except OSError:
            pass
        with open(bridge_file) as bf:
            bridge_cfg = bf.read()
        bridge_cfg = bridge_cfg.replace(
            '/world/forest_ground-100-easy/model/vl400/joint_state',
            '/world/' + world_name + '/model/' + robot_arg + '/joint_state')
        bridge_out = os.path.join(
            tempfile.gettempdir(), robot_arg + '_bridge.yaml')
        with open(bridge_out, 'w') as f:
            f.write(bridge_cfg)
        return [Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_out, 'use_sim_time': True}],
            output='screen',
        )]

    bridge = OpaqueFunction(function=launch_bridge)

    # Optional fog presets. The Fog Generator model included by each
    # world sits next to the robot spawn; passing fog_x/fog_y/fog_z (all
    # three) moves it once Gazebo is up, via the gz set_pose service.
    # fog_intensity (primary emission rate, particles/s) and fog_size
    # (the compact source width, in meters) retune the primary emitter;
    # the plugin mirrors proportional presets to the other plume stages.
    # With no arguments the fog keeps the values from the world file.
    def launch_fog(context, helper_only=False):
        world_path = world.perform(context)
        world_name = 'forest_ground-100-easy'
        try:
            with open(world_path) as wf:
                match = re.search(r'<world\s+name="([^"]+)"', wf.read())
            if match:
                world_name = match.group(1)
        except OSError:
            pass
        emitter_topic = (
            '/model/fog_generator/link/fog_link/'
            'particle_emitter/emitter/cmd')
        actions = []
        position_action = None

        fx, fy, fz = (
            fog_x.perform(context), fog_y.perform(context), fog_z.perform(context))
        if fx and fy and fz:
            try:
                position = (float(fx), float(fy), float(fz))
            except ValueError:
                raise RuntimeError(
                    'fog_x/fog_y/fog_z must all be set to numbers, '
                    f'got: ({fx}, {fy}, {fz})')
            if not all(math.isfinite(v) for v in position):
                raise RuntimeError(
                    'fog_x/fog_y/fog_z must be finite, got: '
                    f'({fx}, {fy}, {fz})')
            position_action = ExecuteProcess(
                cmd=[
                    'gz', 'service',
                    '-s', f'/world/{world_name}/set_pose',
                    '--reqtype', 'gz.msgs.Pose',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '120000',
                    '--req', (
                        f'name: "fog_generator", position: {{x: {position[0]:g}, '
                        f'y: {position[1]:g}, z: {position[2]:g}}}, '
                        'orientation: {w: 1.0}'),
                ],
                output='screen',
            )
        elif fx or fy or fz:
            raise RuntimeError(
                'fog_x/fog_y/fog_z must be set together, got: '
                f'({fx}, {fy}, {fz})')

        enabled_arg = fog_enabled.perform(context).strip().lower()
        if enabled_arg not in ('true', 'false'):
            raise RuntimeError(
                f"fog_enabled must be 'true' or 'false', got: {enabled_arg}")
        preset = {}
        if enabled_arg == 'true':
            preset['emitting'] = True

        # fog_size scales the (small) source emission box and the
        # initial puff size proportionally, so a bigger value gives a
        # wider, softer plume base. The base values are read from the
        # model's authored emitter when the launch description is created.
        intensity_arg = fog_intensity.perform(context)
        size_arg = fog_size.perform(context)
        try:
            intensity = float(intensity_arg) if intensity_arg else None
            size = float(size_arg) if size_arg else None
        except ValueError:
            raise RuntimeError(
                'fog_intensity and fog_size must be numbers, got: '
                f'({intensity_arg}, {size_arg})')
        if intensity is not None and (
                not math.isfinite(intensity) or intensity < 0):
            raise RuntimeError(
                f'fog_intensity must be finite and non-negative, got: {intensity_arg}')
        if size is not None and (not math.isfinite(size) or size <= 0):
            raise RuntimeError(
                f'fog_size must be finite and positive, got: {size_arg}')
        if enabled_arg == 'false' and (intensity is not None or size is not None):
            # An explicit preset while disabled must not accidentally leave a
            # previously enabled emitter running. No-argument default-off
            # behavior is unchanged because preset is empty in that case.
            preset['emitting'] = False
        if intensity is not None:
            preset['rate'] = intensity
        if size is not None:
            # Scale uniformly, preserving the model's axis orientation.
            base = list(fog_base_size)
            psize = fog_base_particle_size
            k = size / base[0]
            preset['size'] = tuple(v * k for v in base)
            preset['particle_size'] = (psize * k,) * 3
        if preset:
            # Primary needs both the plugin callback and native consumer;
            # secondary and fire topics need their native consumer. The
            # helper keeps one discovery node alive instead of repeatedly
            # starting short-lived `gz topic` processes.
            is_headless = headless.perform(context).strip().lower() == 'true'
            topic_checks = [
                (emitter_topic, 2),
                ('/model/fog_generator/link/fire_link/particle_emitter/fire_emitter/cmd', 1),
            ] + [
                (f'/model/fog_generator/link/fog_stage_{i}/particle_emitter/emitter_{i}/cmd', 1)
                for i in range(2, 7)
            ]
            if not is_headless:
                # Wait for the Gazebo GUI (GuiRunner/GzSceneManager) to
                # subscribe to world state before sending the one-shot startup
                # command, otherwise it misses initial ParticleEmitterCmds.
                topic_checks.append((f'/world/{world_name}/state', 1))
            helper = os.path.join(
                get_package_prefix('rugged_sim'), 'lib', 'rugged_sim',
                'fog_emitter_command.py')
            cmd = [
                sys.executable, helper,
                '--topic', emitter_topic,
                '--timeout', '120',
                '--robot-topic',
                f'/world/{world_name}/model/{robot.perform(context)}/joint_state',
            ]
            if not is_headless:
                cmd.extend([
                    '--gui-topic', '/gui/camera/pose',
                    '--settle-seconds', '2.0',
                ])
            if position_action is not None:
                cmd.extend(['--wait-file', fog_wait_file])
            for topic, expected in topic_checks:
                cmd.extend(['--require', f'{topic}={expected}'])
            if 'emitting' in preset:
                cmd.extend(['--emitting', 'true' if preset['emitting'] else 'false'])
            if 'rate' in preset:
                cmd.extend(['--rate', str(preset['rate'])])
            if 'size' in preset:
                cmd.extend(['--size'] + [str(v) for v in preset['size']])
            if 'particle_size' in preset:
                cmd.extend(['--particle-size'] +
                           [str(v) for v in preset['particle_size']])
            if helper_only:
                helper_action = ExecuteProcess(cmd=cmd, output='screen')
                if position_action is not None:
                    return [
                        after_success(
                            position_action,
                            [ExecuteProcess(cmd=['touch', fog_wait_file])],
                            'Fog position command'),
                        position_action,
                        helper_action,
                    ]
                return [helper_action]
        if helper_only:
            return [position_action] if position_action is not None else []

        # Wind: steers the smoke plume (emission direction + speed) and
        # stretches/dilutes the lidar density volume downwind to match.
        # All three components must be given together; omitted = no wind
        # (legacy behavior). Can also be changed at runtime:
        #   gz topic -t /model/fog_generator/wind -m gz.msgs.Vector3d \
        #     -p 'x: 3.0, y: 1.0, z: 0.0'
        wx, wy, wz = (wind_x.perform(context), wind_y.perform(context),
                      wind_z.perform(context))
        if wx and wy and wz:
            try:
                wvals = (float(wx), float(wy), float(wz))
            except ValueError:
                raise RuntimeError(
                    'wind_x/wind_y/wind_z must be numbers, got: '
                    f'({wx}, {wy}, {wz})')
            if not all(math.isfinite(v) for v in wvals):
                raise RuntimeError(
                    'wind_x/wind_y/wind_z must be finite, got: '
                    f'({wx}, {wy}, {wz})')
            actions.append(ExecuteProcess(
                cmd=['gz', 'topic', '-t', '/model/fog_generator/wind',
                     '-m', 'gz.msgs.Vector3d',
                     '-p', (f'x: {wvals[0]}, y: {wvals[1]}, '
                            f'z: {wvals[2]}')],
                output='screen'))
        elif wx or wy or wz:
            raise RuntimeError(
                'wind_x/wind_y/wind_z must be set together, got: '
                f'({wx}, {wy}, {wz})')

        # Position and the emitter helper were started with Gazebo. Only wind
        # remains tied to the robot-creation event.
        return actions

    def launch_fog_helper(context):
        return launch_fog(context, helper_only=True)

    fog_helper = OpaqueFunction(function=launch_fog_helper)

    magnetometer = Node(
        package='rugged_sim',
        executable='magnetometer_for_simulation.py',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument(
            'gui_config', default_value=default_gui_config,
            description='Gazebo GUI layout; the default keeps 8x GUI MSAA '
                        'enabled to avoid partial-frame flicker; sensor-camera '
                        'anti-aliasing is independent'),
        DeclareLaunchArgument(
            'robot', default_value='vl400', choices=list(robots),
            description='Robot to simulate: vl400 or bunker'),
        DeclareLaunchArgument('gpu', default_value='true'),
        DeclareLaunchArgument('organize_cloud', default_value='false'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value=''),
        DeclareLaunchArgument(
            'yaw', default_value='-1.57',
            description='Spawn yaw in radians (counterclockwise from +x)'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'fog_enabled', default_value='false',
            description="Enable smoke as soon as the robot is spawned: 'true' or 'false'"),
        DeclareLaunchArgument(
            'fog_x', default_value='', description='Fog x (requires fog_y/fog_z)'),
        DeclareLaunchArgument(
            'fog_y', default_value='', description='Fog y (requires fog_x/fog_z)'),
        DeclareLaunchArgument(
            'fog_z', default_value='', description='Fog z (requires fog_x/fog_y)'),
        DeclareLaunchArgument(
            'fog_intensity', default_value='',
            description=(
                f'Fog emission rate in particles/s (model default: {fog_default_rate:g})'
                if fog_default_rate is not None else
                'Fog emission rate in particles/s (authored model default)')),
        DeclareLaunchArgument(
            'fog_size', default_value='',
            description='Fog source region width in meters '
                        f'(model default: {fog_base_size[0]:g})'),
        DeclareLaunchArgument(
            'wind_x', default_value='',
            description='Wind x component in m/s, world frame '
                        '(requires wind_y/wind_z)'),
        DeclareLaunchArgument(
            'wind_y', default_value='',
            description='Wind y component in m/s, world frame '
                        '(requires wind_x/wind_z)'),
        DeclareLaunchArgument(
            'wind_z', default_value='',
            description='Wind z component in m/s, world frame '
                        '(requires wind_x/wind_y)'),
        fog_helper,
        gz_sim,
        spawn,
        bridge,
        magnetometer,
    ])
