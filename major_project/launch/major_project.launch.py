from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# NOTE: change this to the name of YOUR project package
PROJECT_PACKAGE = 'major_project'
WORLD_VERSION = 'v1.0'


def generate_launch_description():
    # Map file name (inside <project_package>/map/), overridable from the CLI:
    #   ros2 launch my_project turtlebot4_nav_bringup.launch.py map_file:=other_map.yaml
    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='RPFB4' + WORLD_VERSION + '.yaml',
        description='Map yaml filename located in the project package map directory',
    )

    # <install>/share/my_project/map/<map_file>
    map_path = PathJoinSubstitution([
        FindPackageShare(PROJECT_PACKAGE),
        'worlds',
        LaunchConfiguration('map_file'),
    ])

    # 1) Localization (with the project map)
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('turtlebot4_navigation'),
                'launch',
                'localization.launch.py',
            ])
        ),
        launch_arguments={'map': map_path}.items(),
    )

    # 2) Nav2 (delayed so localization/map server is up first)
    nav2 = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('turtlebot4_navigation'),
                        'launch',
                        'nav2.launch.py',
                    ])
                )
            )
        ],
    )

    # 3) RViz navigation view
    view_navigation = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('turtlebot4_viz'),
                        'launch',
                        'view_navigation.launch.py',
                    ])
                )
            )
        ],
    )

    return LaunchDescription([
        map_file_arg,
        localization,
        nav2,
        view_navigation,
    ])
