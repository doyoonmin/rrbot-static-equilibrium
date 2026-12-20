"""Gazebo Classic에 로봇팔, 책상, 상자를 띄우고 컨트롤러와 제어 노드를 차례로 실행합니다.

실행 순서: Gazebo → joint_state_broadcaster → effort_controller → 제어 노드
(앞 단계의 spawner가 끝나야 다음 단계가 시작됩니다.)
"""

import glob
import os
import re
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def prepare_models(pkg_share):
    """model.sdf의 컨트롤러 설정 경로를 설치 경로로 바꾼 모델 폴더를 임시로 만든다.

    gazebo_ros2_control 플러그인은 <parameters>에 절대 경로가 필요하므로,
    PC마다 다른 경로를 소스에 적지 않고 실행할 때 채워 넣는다.
    """
    controllers_yaml = os.path.join(pkg_share, 'config', 'rrbot_controllers.yaml')
    models_dir = os.path.join(tempfile.mkdtemp(prefix='rrbot_sim_'), 'models')
    shutil.copytree(os.path.join(pkg_share, 'models'), models_dir)

    sdf_path = os.path.join(models_dir, 'rrbot', 'model.sdf')
    with open(sdf_path, encoding='utf-8') as f:
        sdf = f.read()
    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(sdf.replace('__CONTROLLERS_YAML__', controllers_yaml))
    return models_dir


def generate_launch_description():
    pkg_share = get_package_share_directory('rrbot_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    models_dir = prepare_models(pkg_share)
    # Gazebo 기본 모델 폴더도 넣어야 sun, ground_plane을 온라인에서 찾느라 멈추지 않는다.
    model_path = os.pathsep.join(
        p for p in (models_dir, os.environ.get('GAZEBO_MODEL_PATH', ''),
                    *glob.glob('/usr/share/gazebo-*/models')) if p)

    with open(os.path.join(pkg_share, 'urdf', 'rrbot.urdf'), encoding='utf-8') as f:
        # gazebo_ros2_control이 URDF를 파라미터 인자로 넘길 때 주석이 있으면 파싱에 실패한다.
        robot_description = re.sub(r'<!--.*?-->', '', f.read(), flags=re.DOTALL)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': os.path.join(pkg_share, 'worlds', 'rrbot_world.world'),
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
        output='screen',
    )

    spawn_effort_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager-timeout', '60'],
        output='screen',
    )

    static_equilibrium_controller = Node(
        package='rrbot_sim',
        executable='static_equilibrium_controller',
        name='static_equilibrium_controller',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        gazebo,
        robot_state_publisher,
        spawn_joint_state_broadcaster,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_joint_state_broadcaster,
            on_exit=[spawn_effort_controller])),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_effort_controller,
            on_exit=[static_equilibrium_controller])),
    ])
