import os
import re
import yaml
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, DeclareLaunchArgument
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 1. Process Xacro
    pkg_name = 'assembly_station_description'
    # xacro_file = os.path.join(get_package_share_directory('assembly_station_moveit_config'), 'config', 'assembly_station_description.urdf.xacro') 
    xacro_file = os.path.join(get_package_share_directory('assembly_station_description'), 'urdf', 'assembly_station_description.urdf.xacro') 
    doc = xacro.process_file(xacro_file)

    # Strip comments and whitespaces to prevent ROS 2 parser crash
    raw_urdf = doc.toxml()
    clean_urdf = re.sub(r'<!--.*?-->', '', raw_urdf, flags=re.DOTALL)
    clean_urdf = re.sub(r'\s+', ' ', clean_urdf)

    robot_description = {'robot_description': clean_urdf}

    # 2. Robot State Publisher (Ensures use_sim_time is true)
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    world = LaunchConfiguration('world')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(get_package_share_directory(pkg_name),'config','sim_world.sdf'),
        description='World to load'
        )

    # 3. Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
            # launch_arguments={'gz_args': ['-r -v4 ', world], 'extra_gazebo_args': '-s libgazebo_ros_factory.so -s libgazebo_ros_init.so', 'on_exit_shutdown': 'true'}.items()
            launch_arguments={
                # 'world': world,
                'gz_args': ['-r -v4 ', world],
                'extra_gazebo_args': '-s libgazebo_ros_factory.so -s libgazebo_ros_init.so',
                'on_exit_shutdown': 'true'
            }.items()

            # THE FIX: Explicitly force Gazebo to load the ROS 2 Factory plugins
            # launch_arguments={'gz_args': '-s libgazebo_ros_init.so -s libgazebo_ros_factory.so -r -v4'}.items()
    )

    # 4. Spawn Robot in Gazebo
    spawn_entity = Node(
        package='gazebo_ros', 
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'dum_u'],#, '-z', '0.1'],
        output='screen'
    )

    # 5. Spawn Controllers (Start these AFTER the robot spawns)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    manipulator_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["dum_u_manipulator_controller", "--controller-manager", "/controller_manager"],
    )

    hand_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["dum_u_hand_controller", "--controller-manager", "/controller_manager"],
    )

    # Delay controllers until spawn_entity finishes
    load_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster_spawner, manipulator_controller_spawner, hand_controller_spawner],
        )
    )

    # =================================================================
    # READ MTC PARAMS AND DYNAMICALLY SPAWN OBJECT
    # =================================================================
    
    # 1. Read YAML parameters
    yaml_path = os.path.join(get_package_share_directory('assembly_station_description'), 'config', 'mtc_params.yaml')
    with open(yaml_path, 'r') as f:
        yaml_data = yaml.safe_load(f)
        params = yaml_data['mtc_node']['ros__parameters']
        
    obj_x = str(params['object_x'])
    obj_y = str(params['object_y'])
    obj_z = str(params['object_z'])
    obj_r = str(params['object_radius'])
    obj_h = str(params['object_height'])

    # 2. Inject dimensions into the Xacro file
    object_xacro_file = os.path.join(get_package_share_directory('assembly_station_description'), 'config', 'pick_object.urdf.xacro')
    doc = xacro.process_file(object_xacro_file, mappings={'radius': obj_r, 'height': obj_h})
    
    # 3. Save to a temporary file so Gazebo can read it
    temp_urdf = tempfile.NamedTemporaryFile(delete=False, mode='w', suffix='.urdf')
    temp_urdf.write(doc.toxml())
    temp_urdf.close()

    # 4. Create the spawn node
    spawn_object = Node(
        package='gazebo_ros', 
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'pick_object', 
            '-file', temp_urdf.name,
            '-x', obj_x, 
            '-y', obj_y, 
            '-z', obj_z
        ],
        output='screen'
    )

    return LaunchDescription([
        node_robot_state_publisher,
        world_arg,
        gazebo,
        spawn_entity,
        spawn_object,
        # load_controllers
    ])