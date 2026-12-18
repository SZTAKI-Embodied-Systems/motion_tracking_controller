import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetLaunchConfiguration,
    IncludeLaunchDescription
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from legged_bringup.launch_utils import (
    get_controller_names, generate_temp_config, resolve_policy_paths, download_wandb_onnx, control_spawner
)


def setup_controllers(context):
    robot_type_value = LaunchConfiguration('robot_type').perform(context)
    policy_path_value = LaunchConfiguration('policy_path').perform(context)
    wandb_path_value = LaunchConfiguration('wandb_path').perform(context)
    start_step_value = LaunchConfiguration('start_step').perform(context)
    ext_pos_corr = LaunchConfiguration('ext_pos_corr').perform(context)

    if not policy_path_value and wandb_path_value:
        policy_path_value = download_wandb_onnx(wandb_path_value)

    controllers_config_path = f'config/{robot_type_value}/controllers.yaml'

    kv_pairs = resolve_policy_paths(controllers_config_path, 'motion_tracking_controller')
    if policy_path_value:
        abs_path = os.path.abspath(os.path.expanduser(os.path.expandvars(policy_path_value)))
        kv_pairs.append(('walking_controller.policy.path', abs_path))
    if start_step_value:
        kv_pairs.append(('walking_controller.motion.start_step', start_step_value))
    balance_policy_path_value = LaunchConfiguration('balance_policy_path').perform(context)
    if not balance_policy_path_value:
        balance_policy_path_value = os.path.join(
            get_package_share_directory('unitree_bringup'), 'config', robot_type_value, 'policy.onnx')
    kv_pairs.append(('walking_controller1.policy.path',
                     os.path.abspath(os.path.expanduser(os.path.expandvars(balance_policy_path_value)))))
    safety = LaunchConfiguration('safety').perform(context).lower()
    if safety == 'auto':
        # A sim start with walking_controller drops the robot at spawn; the start check would refuse that.
        safety = 'false' if LaunchConfiguration('start_controller').perform(context) == 'walking_controller' else 'true'
    kv_pairs.append(('walking_controller.safety.enabled', safety in ["true", "1", "yes"]))
    if ext_pos_corr.lower() in ["true", "1", "yes"]:
        kv_pairs.append(('state_estimator.estimation.contact.height_sensor_noise', 1e10))
        kv_pairs.append(('state_estimator.estimation.position.topic', "/mid360"))

    temp_controllers_config_path = generate_temp_config(
        controllers_config_path,
        'motion_tracking_controller',
        kv_pairs
    )

    set_controllers_yaml = SetLaunchConfiguration(
        name='controllers_yaml',
        value=temp_controllers_config_path
    )

    all_controllers = get_controller_names(controllers_config_path, 'motion_tracking_controller')
    active_list = ["state_estimator", LaunchConfiguration("start_controller").perform(context)]
    inactive_list = [c for c in all_controllers if c not in active_list]

    param_file = LaunchConfiguration('controllers_yaml')
    active_spawner = control_spawner(active_list, param_file=param_file)
    inactive_spawner = control_spawner(inactive_list, param_file=param_file, inactive=True)

    return [set_controllers_yaml, active_spawner, inactive_spawner]


# Rope from a fixed point 2.5 m above the floor to the torso. Lengths for the G1 standing pose:
# tight = the robot hangs with (almost) no weight on its feet, slack = it stands and the rope only catches a fall.
GANTRY_ROPE_LENGTH = {'tight': 1.313, 'slack': 1.45}


def make_gantry_model(model_path, rope_length):
    """Copy of the MJCF model with a gantry rope (a spatial tendon that only pulls when taut)."""
    s = open(model_path).read()
    mesh_dir = os.path.normpath(os.path.join(os.path.dirname(model_path), re.search(r'meshdir="([^"]*)"', s).group(1)))
    s = re.sub(r'meshdir="[^"]*"', f'meshdir="{mesh_dir}"', s, count=1)
    i = s.index('<worldbody>') + len('<worldbody>')
    s = s[:i] + '\n    <site name="gantry_top" pos="0 0 2.5" size="0.02"/>' + s[i:]
    s, n = re.subn(r'(<body name="torso_link"[^>]*>)', r'\1\n      <site name="gantry_hook" pos="0 0 0.35" size="0.02"/>', s)
    assert n == 1, 'torso_link not found in ' + model_path
    i = s.index('<sensor>')
    s = (s[:i] + f'<tendon>\n    <spatial name="gantry_rope" limited="true" range="0 {rope_length}" width="0.008" rgba="1 0.5 0 1">'
         '<site site="gantry_top"/><site site="gantry_hook"/></spatial>\n  </tendon>\n  ' + s[i:])
    out = os.path.join(tempfile.mkdtemp(prefix='gantry_'), os.path.basename(model_path))
    open(out, 'w').write(s)
    return out


def setup_simulator(context, robot_description):
    robot_type_value = LaunchConfiguration('robot_type').perform(context)
    gantry = LaunchConfiguration('gantry').perform(context).lower()
    package_dir = get_package_share_directory('unitree_description')
    model_file = f'/mjcf/{robot_type_value}.xml'
    if gantry != 'none':
        if gantry not in GANTRY_ROPE_LENGTH:
            raise RuntimeError(f"gantry must be none, tight or slack, not '{gantry}'")
        model = make_gantry_model(package_dir + model_file, GANTRY_ROPE_LENGTH[gantry])
        model_file = '/' + os.path.relpath(model, package_dir)  # mujoco_sim only takes a file inside model_package
    return [Node(
        package='mujoco_sim_ros2',
        executable='mujoco_sim',
        parameters=[
            {"model_package": "unitree_description",
             "model_file": model_file,
             "physics_plugins": ["mujoco_ros2_control::MujocoRos2ControlPlugin"],
             "use_sim_time": True
             },
            robot_description,
            LaunchConfiguration('controllers_yaml'),
        ],
        output='screen')]


def generate_launch_description():
    robot_type = LaunchConfiguration('robot_type')
    urdf_name = PythonExpression(["'g1' if '", robot_type, "' == 'g1' else 'sdk1'"])

    robot_description_command = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        " ",
        PathJoinSubstitution([
            FindPackageShare("unitree_description"),
            "urdf",
            urdf_name,
            "robot.xacro"
        ]),
        " ", "robot_type:=", robot_type,
        " ", "simulation:=", "mujoco"])
    robot_description = {"robot_description": robot_description_command}

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {
            'publish_frequency': 500.0,
            'use_sim_time': True
        }],
    )

    mujoco_simulator = OpaqueFunction(function=setup_simulator, args=[robot_description])

    controllers_opaque_func = OpaqueFunction(function=setup_controllers)

    teleop = PathJoinSubstitution([
        FindPackageShare('unitree_bringup'),
        'launch',
        'teleop.launch.py'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value='g1'),
        DeclareLaunchArgument('start_controller', default_value='walking_controller',
                              description='Controller active at startup. Use standby_controller to match real.launch.py'),
        DeclareLaunchArgument('gantry', default_value='none',
                              description='none, tight (robot hangs, feet unloaded) or slack (robot stands, rope catches falls)'),
        DeclareLaunchArgument('safety', default_value='auto',
                              description='walking_controller start/jump checks: true, false, or auto '
                                          '(off when start_controller is walking_controller, since the robot is dropped at spawn)'),
        DeclareLaunchArgument(
            'policy_path',
            default_value='',
            description='Absolute or ~-expanded path for walking_controller.policy.path'
        ),
        DeclareLaunchArgument(
            'start_step',
            default_value='0',
            description='Integer start step for walking_controller.motion.start_step'
        ),
        DeclareLaunchArgument(
            'ext_pos_corr',
            default_value='false',
            description='Enable external position correction'
        ),
        DeclareLaunchArgument(
            'balance_policy_path',
            default_value='',
            description='ONNX locomotion policy for walking_controller1, which takes over when the motion ends '
                        '(default: unitree_bringup/config/<robot_type>/policy.onnx)'
        ),
        DeclareLaunchArgument(
            'wandb_path',
            default_value='',
            description='W&B run path to download ONNX from (used when policy_path is empty)'
        ),
        controllers_opaque_func,
        mujoco_simulator,
        node_robot_state_publisher,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(teleop),
            launch_arguments={'robot_type': robot_type}.items()
        )
    ])
