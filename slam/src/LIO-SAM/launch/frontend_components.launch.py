from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

import os


def generate_launch_description():
    share_dir = get_package_share_directory('lio_sam')
    parameter_file = LaunchConfiguration('params_file')
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)
    enable_pipeline_timing = ParameterValue(
        LaunchConfiguration('enable_pipeline_timing'), value_type=bool)
    save_pcd = ParameterValue(
        LaunchConfiguration('save_pcd'), value_type=bool)
    imu_ready_max_age_ms = ParameterValue(
        LaunchConfiguration('imu_ready_max_age_ms'), value_type=float)
    mapping_process_interval = ParameterValue(
        LaunchConfiguration('mapping_process_interval'), value_type=float)
    loop_closure_enabled = ParameterValue(
        LaunchConfiguration('loop_closure_enabled'), value_type=bool)
    no_improvement_exit = ParameterValue(
        LaunchConfiguration('no_improvement_exit'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                share_dir, 'config', 'params_rslidar.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'enable_pipeline_timing', default_value='false'),
        DeclareLaunchArgument('save_pcd', default_value='false'),
        DeclareLaunchArgument(
            'imu_ready_max_age_ms', default_value='250.0'),
        DeclareLaunchArgument(
            'mapping_process_interval', default_value='0.15'),
        DeclareLaunchArgument(
            'loop_closure_enabled', default_value='false'),
        DeclareLaunchArgument('no_improvement_exit', default_value='true'),
        ComposableNodeContainer(
            package='rclcpp_components',
            executable='component_container_mt',
            name='lio_sam_frontend_container',
            namespace='',
            composable_node_descriptions=[
                ComposableNode(
                    package='lio_sam',
                    plugin='ImageProjection',
                    name='lio_sam_imageProjection',
                    parameters=[
                        parameter_file,
                        {
                            'use_sim_time': use_sim_time,
                            'enablePipelineTiming': enable_pipeline_timing,
                            'imuReadyScanMaxAgeMs': imu_ready_max_age_ms,
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='lio_sam',
                    plugin='FeatureExtraction',
                    name='lio_sam_featureExtraction',
                    parameters=[
                        parameter_file,
                        {
                            'use_sim_time': use_sim_time,
                            'enablePipelineTiming': enable_pipeline_timing,
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='lio_sam',
                    plugin='mapOptimization',
                    name='lio_sam_mapOptimization',
                    parameters=[
                        parameter_file,
                        {
                            'use_sim_time': use_sim_time,
                            'enablePipelineTiming': enable_pipeline_timing,
                            'savePCD': save_pcd,
                            'mappingProcessInterval': mapping_process_interval,
                            'loopClosureEnableFlag': loop_closure_enabled,
                            'scanToMapEnableNoImprovementExit': no_improvement_exit,
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ],
            output='screen',
        ),
    ])
