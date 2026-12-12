"""Ubuntu 24.04 / Jazzy complete simulation."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, EmitEvent, LogInfo)
from launch.conditions import IfCondition
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def share(name):
    return Path(get_package_share_directory(name))


def generate_launch_description():
    desc = share('athena_description')
    sim = share('athena_simulation')
    move = share('athena_moveit_config')/'config'
    config = share('athena_bringup')/'config'
    robot = {'robot_description':ParameterValue(
        xacro.process_file(str(desc/'urdf/athena.urdf.xacro')).toxml(),value_type=str)}
    semantic = {'robot_description_semantic':ParameterValue((move/'athena.srdf').read_text(),value_type=str)}
    clock = {'use_sim_time':True}
    def node(package,exe,**kwargs):
        params = kwargs.pop('parameters',[])
        return Node(package=package,executable=exe,output='screen',parameters=[clock,*params],**kwargs)

    def load(name):
        return yaml.safe_load((move/name).read_text())
    args = [DeclareLaunchArgument(n,default_value=v) for n,v in
            [('gui','true'),('rviz','false'),('dashboard','false'),('slam','false')]]
    args.append(DeclareLaunchArgument('odometry',default_value='gazebo',choices=['gazebo','feet'],
                                      description='Source of the odom to pelvis transform'))
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(share('ros_gz_sim')/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args':[PythonExpression(["'-r ' if '",LaunchConfiguration('gui'),
                                                      "'.lower() == 'true' else '-s -r '"]),
                                     '"',str(sim/'worlds/laboratory.sdf'),'"']}.items())
    spawn = node('ros_gz_sim','create',arguments=['-world','laboratory','-name','athena',
        '-topic','robot_description','-x','-0.72','-z','0.860'])
    # Aim the GUI camera at the home pelvis from the aisle, keeping the user's GUI layout.
    camera = ExecuteProcess(cmd=['gz','service','-s','/gui/move_to/pose',
        '--reqtype','gz.msgs.GUICamera','--reptype','gz.msgs.Boolean','--timeout','20000',
        '--req','pose: {position: {x: 1.65 y: -2.25 z: 1.50} '
                'orientation: {x: -0.089670 y: 0.035786 z: 0.924432 w: 0.368924}}'],
        condition=IfCondition(LaunchConfiguration('gui')),output='screen')
    controllers = Node(package='controller_manager',executable='spawner',output='screen',arguments=['joint_state_broadcaster',
        'legs_controller','head_controller','left_arm_controller','right_arm_controller',
        'left_hand_controller','right_hand_controller','--controller-manager-timeout','120',
        '--param-file',str(desc/'config/controllers.yaml'),'--activate-as-group'])
    plan = node('moveit_ros_move_group','move_group',parameters=[robot,semantic,{
        'robot_description_kinematics':load('kinematics.yaml'),
        'robot_description_planning':load('limits.yaml'),
        'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl','ompl':load('ompl.yaml'),
        'allow_trajectory_execution':False,'publish_robot_description_semantic':True}])
    def after(process,actions):
        def next_actions(event,context):
            if event.returncode==0:
                return actions
            return [LogInfo(msg='ATHENA bring-up process failed: '+str(event.returncode)),
                    EmitEvent(event=Shutdown(reason='bring-up failure'))]
        return RegisterEventHandler(OnProcessExit(target_action=process,on_exit=next_actions))
    return LaunchDescription(args+[
        after(spawn,[controllers,camera]),after(controllers,[node('athena_runtime','supervisor')]),
        gazebo,node('robot_state_publisher','robot_state_publisher',parameters=[robot]),
        node('ros_gz_bridge','parameter_bridge',parameters=[{'config_file':str(sim/'config/bridge.yaml')}]),
        spawn,plan,node('athena_runtime','detector'),
        node('athena_runtime','odometry',parameters=[{'source':LaunchConfiguration('odometry')}]),
        node('rviz2','rviz2',arguments=['-d',str(config/'lab.rviz')],parameters=[robot,semantic],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        node('athena_runtime','dashboard',condition=IfCondition(LaunchConfiguration('dashboard'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('slam_toolbox')/'launch/online_async_launch.py')),
            launch_arguments={'slam_params_file':str(config/'slam.yaml'),'use_sim_time':'true'}.items(),
            condition=IfCondition(LaunchConfiguration('slam')))])
