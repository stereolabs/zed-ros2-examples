# Copyright 2026 Stereolabs
#
# Licensed under the Apache License, Version 2.0 (the 'License');
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an 'AS IS' BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
    LogInfo
)
from launch.substitutions import (
    LaunchConfiguration,
    TextSubstitution
)
from launch_ros.actions import (
    ComposableNodeContainer,
    LoadComposableNodes,
    Node
)
from launch_ros.descriptions import (
    ComposableNode
)

# Enable colored output
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"

# Monocular camera models: no depth, so no point cloud
MONO_CAMERA_MODELS = ['zedxonegs', 'zedxone4k', 'zedxonehdr']


def launch_setup(context, *args, **kwargs):

    package_share = get_package_share_directory('zed_isaac_ros5_april_tag')

    # Get the path to the camera configuration file
    camera_config_override_path = os.path.join(package_share, 'config', 'zed_params.yaml')

    # Get the path to the AprilTag configuration file
    apriltag_config_path = os.path.join(
        package_share, 'config', 'zed_isaac_ros5_april_tag.yaml')

    # List of actions to be launched
    actions = []

    namespace_val = 'zed_isaac'
    camera_name_val = 'zed'
    apriltag_namespace = namespace_val + '/apriltag'

    camera_model = LaunchConfiguration('camera_model')
    svo_path = LaunchConfiguration('svo_path')
    tag_family_val = LaunchConfiguration('tag_family').perform(context)
    tag_size_val = LaunchConfiguration('tag_size').perform(context)
    backends_val = LaunchConfiguration('backends').perform(context)
    rviz_val = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    stereo_val = camera_model.perform(context) not in MONO_CAMERA_MODELS

    # RViz 2 displays the point cloud of the stereo cameras: enable the depth processing,
    # disabled in the configuration file because the AprilTag node does not use it
    if rviz_val and stereo_val:
        with open(camera_config_override_path, 'r') as f:
            camera_config = yaml.safe_load(f)
        camera_config['/**']['ros__parameters'].setdefault('depth', {})['depth_mode'] = 'NEURAL_LIGHT'
        with tempfile.NamedTemporaryFile(
                'w', prefix='zed_isaac_ros5_april_tag_', suffix='.yaml', delete=False) as f:
            yaml.safe_dump(camera_config, f)
            camera_config_override_path = f.name
        info = '* RViz 2: depth processing enabled to display the point cloud (NEURAL_LIGHT)'
        actions.append(LogInfo(msg=TextSubstitution(text=info)))

    # ZED topics: the rectified color image, the left image for stereo cameras
    zed_topic_root = '/' + namespace_val + '/' + camera_name_val + '/'
    zed_image_topic = zed_topic_root + 'rgb/color/rect/image'
    zed_camera_info_topic = zed_topic_root + 'rgb/color/rect/camera_info'

    # ROS 2 Component Containers
    # The ZED node and the AprilTag node run in two different containers: the
    # ZED images are shared with the AprilTag node through cross-process CUDA IPC.
    # The same-process CUDA IPC path of `cuda_buffer_backend` can deliver an image
    # block already recycled by the ZED node, which stops the container.
    container_name = 'zed_container'
    apriltag_container_name = 'apriltag_container'

    # Note: It is crucial that the containers use the multi-threaded executor
    #  so that the created nodes can be started and communicated correctly within the same process.
    for name, ns in [(container_name, namespace_val),
                     (apriltag_container_name, apriltag_namespace)]:
        info = '* Starting Composable node container: ' + ns + '/' + name
        actions.append(LogInfo(msg=TextSubstitution(text=info)))
        actions.append(ComposableNodeContainer(
            name=name,
            namespace=ns,
            package='rclcpp_components',
            executable='component_container',
            # The buffer typesupport logs several INFO lines for each CUDA buffer message
            arguments=['--executor-type', 'multi-threaded',
                       '--ros-args', '--log-level', 'info',
                       '--log-level', 'serialize_buffer_with_endpoint:=warn',
                       '--log-level', 'deserialize_buffer_with_endpoint:=warn'],
            output='screen',
        ))

    # ZED Wrapper launch file
    # Note: rclcpp Intra-Process Communication delivers the messages without
    # the buffer backend negotiation, so the ZED node publishes CPU data to the
    # intra-process subscribers. IPC is disabled to always publish CUDA buffers.
    zed_wrapper_launch = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource([
            get_package_share_directory('zed_wrapper'),
            '/launch/zed_camera.launch.py'
        ]),
        launch_arguments={
            'camera_model': camera_model,
            'camera_name': camera_name_val,
            'container_name': container_name,
            'namespace': namespace_val,
            'svo_path': svo_path,
            'enable_ipc': 'false',
            'ros_params_override_path': camera_config_override_path
        }.items()
    )
    actions.append(zed_wrapper_launch)

    # AprilTag node parameters: the configuration file, then the launch arguments that are set
    apriltag_overrides = {}
    if tag_family_val:
        apriltag_overrides['tag_family'] = tag_family_val
    if tag_size_val:
        apriltag_overrides['size'] = float(tag_size_val)
    if backends_val:
        apriltag_overrides['backends'] = backends_val
    apriltag_params = [apriltag_config_path]
    if apriltag_overrides:
        apriltag_params.append(apriltag_overrides)

    # Isaac ROS AprilTag node: it reads the 'bgr8' ZED image directly
    # (`video.enable_24bit_output: true`), no format conversion is required
    apriltag_node = ComposableNode(
        package='isaac_ros_apriltag',
        plugin='nvidia::isaac_ros::apriltag::AprilTagNode',
        name='apriltag',
        namespace=apriltag_namespace,
        parameters=apriltag_params,
        remappings=[
            ('image', zed_image_topic),
            ('camera_info', zed_camera_info_topic)
        ]
    )

    load_apriltag_node = LoadComposableNodes(
        composable_node_descriptions=[apriltag_node],
        target_container=apriltag_namespace + '/' + apriltag_container_name
    )
    actions.append(load_apriltag_node)

    # RViz 2: the TF frames of the detected tags, with the point cloud of the stereo cameras
    # or the image of the monocular cameras
    if rviz_val:
        rviz_config = 'zed_isaac_ros5_april_tag.rviz' if stereo_val \
            else 'zed_isaac_ros5_april_tag_mono.rviz'
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=namespace_val,
            output='screen',
            arguments=['-d', os.path.join(package_share, 'rviz2', rviz_config)]
        )
        actions.append(rviz_node)

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'camera_model',
                description='[REQUIRED] The model of the camera. Using a wrong camera model can disable camera features.',
                choices=['zed', 'zedm', 'zed2', 'zed2i', 'zedx', 'zedxm', 'zedxnano', 'zedxhdr', 'zedxhdrmini', 'zedxhdrmax', 'virtual', 'zedxonegs', 'zedxone4k', 'zedxonehdr']),
            DeclareLaunchArgument(
                'svo_path',
                default_value='live',
                description='Path to an input SVO file, to run the example without a camera.'),
            DeclareLaunchArgument(
                'tag_family',
                default_value='',
                description='The tag family, for example `tag36h11` or `tag25h9`. Default: the value of the `config/zed_isaac_ros5_april_tag.yaml` file (`tag36h11`).'),
            DeclareLaunchArgument(
                'tag_size',
                default_value='',
                description='The edge size of the tags in meters. Default: the value of the `config/zed_isaac_ros5_april_tag.yaml` file (`0.22`).'),
            DeclareLaunchArgument(
                'backends',
                default_value='',
                description='The detection backend: `CUDA` (`tag36h11` only), `CPU` or `PVA`. Default: the value of the `config/zed_isaac_ros5_april_tag.yaml` file (`CUDA`).'),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                description='Start RViz 2 to display the TF frames of the detected tags, with the point cloud of the stereo cameras (the depth processing is enabled) or the image of the monocular cameras.'),
            OpaqueFunction(function=launch_setup)
        ]
    )
