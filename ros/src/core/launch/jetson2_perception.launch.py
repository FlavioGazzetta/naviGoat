import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

LOCAL_YOLO = 'http://127.0.0.1:8767'  # perception's yolo_server.py on this machine


def following_commands(src, backend, drive, input_timeout, distance):
    """Exactly one independent following runner; the Nav2 bridge is Nav2-only."""
    folder = os.path.join(src, 'autonomy', 'person_following')
    common = ['--input-timeout', input_timeout, '--following-distance', distance]
    if backend == 'nav2':
        commands = [['python3', '-B', '-u', os.path.join(folder, 'ros_nav2_follow.py'), *common,
                     '--global-frame', 'camera_link', '--base-frame', 'camera_link']]
        if drive:
            commands.append(['python3', '-u', os.path.join(src, 'core', 'follow_to_navigation.py')])
        return commands
    if backend == 'velocity':
        return [['python3', '-B', '-u', os.path.join(folder, 'ros_velocity_follow.py'), *common,
                 *(['--execute-velocity'] if drive else [])]]
    raise ValueError('follow_backend must be nav2 or velocity')


def launch_following(context, src):
    value = lambda name: LaunchConfiguration(name).perform(context)
    if value('follow').lower() not in ('true', '1'):
        return []
    commands = following_commands(src, value('follow_backend'), value('follow_drive').lower() in ('true', '1'),
                                  value('follow_input_timeout'), value('follow_distance'))
    return [ExecuteProcess(cmd=command, output='screen') for command in commands]


def generate_launch_description():
    src = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
    launch_file = lambda *path: PythonLaunchDescriptionSource(os.path.join(src, *path))
    arg = LaunchConfiguration
    # the people tracker and its dashboard: their own Python (/opt/people_env, the image's SOCIAL=true layer), run from
    # their folder so the YOLO weights saved there are reused
    people_dir = os.path.join(src, 'autonomy', 'perception', 'social_perception', 'femto_id_velocity_tracker')
    is_true = lambda name: ["'", arg(name), "' == 'true'"]
    people = lambda *command: ExecuteProcess(cmd=['/opt/people_env/bin/python3', '-u', *command], cwd=people_dir, output='screen',
                                             condition=IfCondition(PythonExpression(['('] + is_true('people') + [' or '] + is_true('follow') + [') and '] + is_true('tracker'))))
    # The selected backend owns its runner and outputs. Both reuse the shared
    # tracks and middleman. Only Nav2 uses the goal bridge; velocity uses the
    # managed base's drive selector. Preview remains the default for both.

    # The GPS layer (autonomy/gps, "GPS take me to ..."): its own launch file, guide.launch.py, run from the built
    # workspace. It needs the image built with GPS=true and, once, in /workspace:
    #     colcon build --symlink-install --base-paths ros/src/autonomy/gps --packages-skip guide_sim
    # If either is missing it says so and stays off; the rest of Pete starts as usual. On the robot it also needs RTAB-Map,
    # Nav2 and a GPS driver on /gps/fix, and refuses trips until they are there (see /gps/health).
    workspace = os.path.normpath(os.path.join(src, '..', '..'))
    gps_start = (
        'cd "$0" || exit 0; '
        'if ! python3 -c "import osmnx, geopandas" 2>/dev/null; then '
        'echo "[gps] GPS is off: this image has no GPS packages. Rebuild it with --build-arg GPS=true."; exit 0; fi; '
        'if [ ! -f install/guide_bringup/share/guide_bringup/package.xml ]; then '
        'echo "[gps] GPS is off: the GPS packages are not built. Run once in /workspace: '
        'colcon build --symlink-install --base-paths ros/src/autonomy/gps --packages-skip guide_sim"; exit 0; fi; '
        'source install/setup.bash 2>/dev/null; exec ros2 launch guide_bringup guide.launch.py "sim:=$1"')
    gps = ExecuteProcess(cmd=['bash', '-c', gps_start, workspace, arg('gps_sim')], output='screen', condition=IfCondition(arg('gps')))
    # The real receiver's driver (hardware/gps): the module on the Jetson's serial pins, published on /gps/fix. Not with
    # the simulator, which has its own GPS. It waits if there is no receiver on the port
    gps_driver = ExecuteProcess(cmd=['python3', '-u', os.path.join(src, 'hardware', 'gps', 'gps_serial.py'), '--port', arg('gps_port')],
                                output='screen', condition=IfCondition(PythonExpression(is_true('gps') + [' and not '] + is_true('gps_sim'))))

    return LaunchDescription([
        # true: the camera is plugged into this Jetson and Pete starts its driver. false: it is plugged into Jetson 1
        # (jetson1_navigation.launch.py camera:=true) and Pete reads its topics; then also give that Jetson's YOLO
        # server, yolo_url:=http://<Jetson 1>:8767, so pictures only cross the cable while Pete needs one
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('search_time', default_value='5.0'),
        DeclareLaunchArgument('use_qwen', default_value='true'),  # the middleman shares scene description's loaded Qwen
        # false: the local model is never loaded or asked (about 0.9 GB less). Claude answers alone; offline, descriptions
        # fail and the middleman uses its rules only. start_pete.sh then leaves Ollama off too
        DeclareLaunchArgument('local_llm', default_value='true'),
        SetEnvironmentVariable('PETE_LOCAL_LLM', arg('local_llm')),  # read by core/llm.py in every node started below
        DeclareLaunchArgument('voice', default_value='false'),  # true needs the VOICE=true image and the host's sound socket
        DeclareLaunchArgument('whisper_url', default_value='http://127.0.0.1:8765'),
        DeclareLaunchArgument('listen', default_value='true'),
        DeclareLaunchArgument('device', default_value='pulse'),
        DeclareLaunchArgument('silence', default_value='1.0'),  # seconds of quiet that end a spoken phrase
        DeclareLaunchArgument('people', default_value='false'),  # true also tracks people, on /social_perception/tracks
        # The YOLO server everything asks. The default is this machine's, which perception starts. Another machine's
        # (http://192.168.55.1:8767, the Jetson's, started there by navigation with social:=true): no YOLO is loaded here
        DeclareLaunchArgument('yolo_url', default_value=LOCAL_YOLO),
        # false: the people tracker is not started here, following reads another machine's /social_perception/tracks.
        # By default that is the case when the YOLO server is another machine's (its social navigation runs the tracker)
        DeclareLaunchArgument('tracker', default_value=PythonExpression(["'true' if '", arg('yolo_url'), f"' == '{LOCAL_YOLO}' else 'false'"])),
        DeclareLaunchArgument('people_port', default_value='8766'),  # the dashboard's; 8765 is Whisper's
        DeclareLaunchArgument('people_max_age', default_value='1.0'),  # seconds to retain an unobserved track; following uses 2.0
        DeclareLaunchArgument('follow', default_value=arg('people')),  # person following starts with the tracker; follow:=false leaves it out
        DeclareLaunchArgument('follow_backend', default_value='nav2', choices=['nav2', 'velocity']),
        DeclareLaunchArgument('follow_distance', default_value='0.4'),  # same camera-relative distance in both backends
        DeclareLaunchArgument('follow_drive', default_value='false'),  # true: enable the selected backend's movement output
        DeclareLaunchArgument('gps', default_value='false'),  # true also starts the GPS layer ("GPS take me to ...")
        DeclareLaunchArgument('gps_port', default_value='/dev/ttyTHS1'),  # the receiver's serial port (pins 8 and 10)
        DeclareLaunchArgument('gps_sim', default_value='false'),  # true: with its simulated robot, GPS and Nav2 (needs guide_sim built)
        # How old (seconds since the camera took the picture) a tracking result may be before following gives up. The
        # node's own 0.5 is too tight on the Jetson: results are normally 0.2-0.3 s old and now and then over 0.5 s
        # (measured 0.51 and 0.64 s), which ended following about a second after it started.
        DeclareLaunchArgument('follow_input_timeout', default_value='1.0'),

        # camera, scene description, then object detection once Qwen has loaded
        IncludeLaunchDescription(launch_file('autonomy', 'perception', 'launch', 'perception.launch.py'),
                                 launch_arguments={'camera': arg('camera'), 'search_time': arg('search_time'), 'yolo_url': arg('yolo_url')}.items()),
        # the voice launch starts the middleman itself, so only one of these two runs
        IncludeLaunchDescription(launch_file('interaction', 'voice', 'launch', 'voice.launch.py'), condition=IfCondition(arg('voice')),
                                 launch_arguments={'use_qwen': arg('use_qwen'), 'whisper_url': arg('whisper_url'),
                                                   'listen': arg('listen'), 'device': arg('device'), 'silence': arg('silence')}.items()),
        IncludeLaunchDescription(launch_file('core', 'launch', 'middleman.launch.py'), condition=UnlessCondition(arg('voice')),
                                 launch_arguments={'use_qwen': arg('use_qwen')}.items()),
        # they read the camera topics that perception's camera already publishes, so no second driver is started
        # --yolo-url: the tracker asks perception's yolo_server.py, as object detection does, so YOLO is in memory once
        people('femto_track_people.py', '--yolo-url', arg('yolo_url'), '--imgsz', '320', '--conf', '0.40',
               '--max-age', PythonExpression(["'2.0' if "] + is_true('follow') + [" else '", arg('people_max_age'), "'"]), '--no-plot'),
        people('social_tracking_dashboard.py', '--host', '0.0.0.0', '--port', arg('people_port')),
        OpaqueFunction(function=launch_following, args=[src]),
        gps,
        gps_driver,
    ])
