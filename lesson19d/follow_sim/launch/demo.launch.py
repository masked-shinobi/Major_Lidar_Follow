import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,OpaqueFunction,Shutdown
from launch_ros.actions import Node


def start(ctx):
    args = ctx.launch_configurations
    root = Path(get_package_share_directory('follow_sim'))
    name = args['world']
    os.environ['FOLLOW_LAYOUT'] = str(root/'config'/f'{name}.json')
    ctx.environment['FOLLOW_LAYOUT'] = os.environ['FOLLOW_LAYOUT']
    sim = ['gz','sim',str(root/'worlds'/f'{name}.sdf')]
    if args['gui']=='false':
        sim += ['-s','--headless-rendering']
        if args['paused']=='false':
            sim += ['-r']
    else:
        sim += ["--gui-config",str(root/"config"/"arena.config")]
    python = os.environ['FOLLOW_WS']+'/py312/bin/python'
    common = ['--ros-args','-p','use_sim_time:=true']

    def process(cmd):
        return ExecuteProcess(cmd=cmd,output='screen',on_exit=Shutdown())

    def script(n,*extra):
        return process([python,str(root.parents[1]/'lib'/'follow_sim'/n),*common,*extra])

    keyboard = []
    if args['gui']=='true' and args['external_keyboard']=='false':
        keyboard.append(process(['/usr/bin/python3',str(root.parents[1]/'lib'/'follow_sim'/'teleop.py'),
                                 '--gui-only',*common]))
    return [
        *keyboard,
        process(sim),
        Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',
             parameters=[{'config_file':str(root/'config'/f'{name}.yaml'),'use_sim_time':True}],
             on_exit=Shutdown()),
        Node(package='tf2_ros',executable='static_transform_publisher',
             arguments=['--frame-id','follower/base_link','--child-frame-id','follower/laser','--z','.28'],
             parameters=[{'use_sim_time':True}]),
        script('detector.py','-p',f'layout:={root}/config/{name}.json'),
        script('controller.py','-p','mode:='+args['mode'],'-p','seed:='+args['seed'])]


def generate_launch_description():
    choices = dict(world=['demo','multiple','empty','single','narrow','moving','occlusion'],
                   mode=['hybrid_v5','hybrid_v4','classical_v4','classical_v5'],
                   seed=['51000101','42','51000102','51000103'],gui=['true','false'],external_keyboard=['false','true'],paused=['false','true'])
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v[0],choices=v)
                              for k,v in choices.items()]+[OpaqueFunction(function=start)])
