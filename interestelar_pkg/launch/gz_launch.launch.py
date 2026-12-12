import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from xacro import process_file


PKG = 'interestelar_pkg'

ARGUMENTS = [
    DeclareLaunchArgument('world_name', default_value='world.sdf', description='Mundo a cargar (carpeta worlds/).'),
    DeclareLaunchArgument('ros_bridge', default_value='True', description='Lanzar el puente de /clock.'),
    DeclareLaunchArgument('initial_pose_x', default_value='0.0', description='Posición inicial x.'),
    DeclareLaunchArgument('initial_pose_y', default_value='0.0', description='Posición inicial y.'),
    DeclareLaunchArgument('initial_pose_z', default_value='0.0', description='Posición inicial z.'),
    DeclareLaunchArgument('initial_pose_yaw', default_value='0.0', description='Yaw inicial.'),
    DeclareLaunchArgument('robot_description_topic', default_value='robot_description', description='Tópico del robot_description.'),
    DeclareLaunchArgument('rsp_frequency', default_value='30.0', description='Frecuencia de robot_state_publisher.'),
    DeclareLaunchArgument('use_sim_time', default_value='true', description='Usar el reloj de Gazebo.'),
    DeclareLaunchArgument('entity', default_value='interestelar', description='Nombre del modelo en Gazebo.'),
    DeclareLaunchArgument('lanzar_central', default_value='True', description='Lanzar central_node en modo simulación.'),
    DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',description='Puerto serie del PIC16F18446'),
    DeclareLaunchArgument('baud', default_value='9600', description="Baudrate de comunicacion serial"),
    DeclareLaunchArgument('gui', default_value='true', description='Abrir la interfaz Qt'),
    DeclareLaunchArgument('hw', default_value='true', description='Lanzar uart_bridge (puerto serie con el PIC)'),
]

# ========== Get robot descrption files ==========
def get_robot_description():
    pkg = get_package_share_directory(PKG)
    xacro_file = os.path.join(pkg, 'URDF', 'interestelar.urdf.xacro')
    robot_desc = process_file(xacro_file, mappings={}).toprettyxml(indent='  ')
    return robot_desc.replace(f'package://{PKG}/', f'file://{pkg}/')


def generate_launch_description():
    ld = LaunchDescription(ARGUMENTS)

    pkg = get_package_share_directory(PKG)
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world_path = PathJoinSubstitution([pkg, 'worlds', LaunchConfiguration('world_name')])

    # ========== Gazebo Spawn ==========
    gz_spawn = IncludeLaunchDescription(
               PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])),
               launch_arguments={'gz_args': ['-r ', world_path], 'on_exit_shutdown': 'True'}.items(),
               )
    
    # ========== Clock Bridge Betwen ROS2 and gz ==========
    clock = Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen', condition=IfCondition(LaunchConfiguration('ros_bridge')),
                )
    
    # ========== Robot State Publisher ==========
    rsp = Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='both',
            parameters=[{
                'use_sim_time': use_sim_time,
                'publish_frequency': LaunchConfiguration('rsp_frequency'),
                'robot_description': get_robot_description(),
            }])
    
    # ========== Spawn robot in gz ==========
    spawn = Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=[
                '-name', LaunchConfiguration('entity'),
                '-topic', LaunchConfiguration('robot_description_topic'),
                '-x', LaunchConfiguration('initial_pose_x'),
                '-y', LaunchConfiguration('initial_pose_y'),
                '-z', LaunchConfiguration('initial_pose_z'),
                '-R', '0', '-P', '0',
                '-Y', LaunchConfiguration('initial_pose_yaw'),
                ])
    
    # ========== Join State Broadcaster ==========
    jsb = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            )

    # ========== Posicion Controller ==========
    pos = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['posicion_controller', '--controller-manager', '/controller_manager'],
                )


    #========== NODO central ==========
    central = Node(
                package=PKG, 
                executable='central_node', 
                output='screen',
                parameters=[{'modo_sim': True, 'use_sim_time': use_sim_time}],
                condition=IfCondition(LaunchConfiguration('lanzar_central')),
                )
    #========== NODO n2yo_connect ==========
    n2yo = Node(package='interestelar_pkg', 
                executable='n2yo_connect',
                name='n2yo_api', 
                output='screen'
                )
    #========== NODO uart_bridge ==========
    uart = Node(package='interestelar_pkg', 
                executable='uart_bridge',
                name='serial_bridge', 
                output='screen',
                condition=IfCondition(LaunchConfiguration('hw')),
                parameters=[{
                    'port': ParameterValue(LaunchConfiguration('port'), value_type=str),
                    'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int),
                    # Recibe el objetivo del central por /hw/goto, /hw/cmd y devuelve /hw/rx
                    'source': 'central',
                }])
    #========== NODO satelite gui ==========
    gui = Node(package='interfaz_QT',
               executable='satelite_gui',
               name='interfaz',
               output='screen'
               )
    
    # ========== Add to ld ==========
    ld.add_action(gz_spawn)
    ld.add_action(clock)
    ld.add_action(rsp)
    ld.add_action(spawn)
    ld.add_action(RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])))
    ld.add_action(RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[pos])))

    ld.add_action(central)
    ld.add_action(n2yo)
    ld.add_action(uart)   # puente serie con el PIC (desactivar con hw:=false)
    ld.add_action(gui)

   
    

    # RViz opcional:
    # ld.add_action(Node(
    #     package='rviz2', executable='rviz2',
    #     arguments=['-d', os.path.join(pkg, 'rviz', 'robot_config.rviz')],
    #     parameters=[{'use_sim_time': True}],
    # ))

    return ld