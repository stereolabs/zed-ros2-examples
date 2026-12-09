# ZED + Isaac ROS AprilTag Example

This example detects [AprilTags](https://april.eecs.umich.edu/software/apriltag) in the images of a ZED camera with the [Isaac ROS 5 AprilTag](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_apriltag/index.html) package, and publishes the pose of each tag as a TF frame. AprilTags are used as visual markers to localize a robot, to dock it, or to locate objects and work areas.

It works with all the ZED cameras: with stereo cameras, the tags are detected in the left image. The monocular **ZED X One** cameras are a good fit for this application, as the tag pose is estimated from a single image.

The images stay in GPU memory from the ZED node to the AprilTag detector, thanks to the CUDA zero-copy transport of ROS 2 Lyrical (`rosidl::Buffer` with the `cuda` buffer backend). The ZED node publishes `bgr8` images, a format the AprilTag node reads directly: no format conversion is required.

```text
ZED node ──────────────► AprilTag ─► tag_detections (AprilTagDetectionArray)
 (bgr8 image,             node    └► /tf: one frame per tag, child of the camera optical frame
  camera_info)
```

The ZED node runs in the `/zed_isaac/zed_container` component container, and the AprilTag node in the `/zed_isaac/apriltag/apriltag_container` component container. The ZED images are shared between the two processes through CUDA IPC, without copies. The two nodes are not loaded in the same container: with `cuda_buffer_backend` 0.1.2, the same-process CUDA IPC path can deliver an image buffer already reused by the ZED node, which stops the container.

> [!NOTE]
> For the Isaac ROS 3 version of this example (ROS 2 Humble, NITROS), see [isaac_ros_3/zed_isaac_ros_april_tag](../../isaac_ros_3/zed_isaac_ros_april_tag/).

## Requirements

- A Jetson Thor or Orin device with JetPack 7.2, or an x86_64 machine with an NVIDIA GPU (Ampere or newer), Ubuntu 24.04 and CUDA 13.2
- NVIDIA Isaac ROS 5 with ROS 2 Lyrical, in Docker or Bare Metal mode, using the `rmw_fastrtps_cpp` (default) or the `rmw_zenoh_cpp` (v0.10.5 or newer) middleware
- ZED SDK v5.1 or newer
- ZED ROS 2 Wrapper v5.6.0 or newer, built with the `cuda_buffer` package
- The `cuda_buffer_backend` plugin, built from source
- A printed AprilTag: you can generate one with an online AprilTag generator. Use the `tag36h11` family, the only one supported by the fastest backend (`CUDA`)

Follow these guides, in Docker or in Bare Metal mode:

1. [Setting up Isaac ROS 5](https://docs.stereolabs.com/docs/integrations/isaac-ros/setup-and-installation/), to install Isaac ROS 5.
2. [Use ZED with Isaac ROS](https://docs.stereolabs.com/docs/integrations/isaac-ros/use-zed-with-isaac-ros/), to install the ZED SDK and the ZED ROS 2 Wrapper.
3. [Set up the CUDA zero-copy transport](https://docs.stereolabs.com/docs/integrations/isaac-ros/cuda-zero-copy/#set-up-the-cuda-zero-copy-transport), to install the `cuda_buffer` package, build the `cuda_buffer_backend` plugin and rebuild the ZED ROS 2 Wrapper.

> [!WARNING]
> Do not install the `ros-lyrical-cuda-buffer-backend` Debian package: it is built for the NVIDIA desktop drivers and the CUDA 12 runtime. On Jetson, it tries to install desktop driver packages that conflict with JetPack and leaves the package manager in a broken state.

Without the `cuda_buffer_backend` plugin, the example works, but the ZED node publishes the images in CPU memory and the AprilTag node uploads them to the GPU. The ZED node reports the transport in use at startup, for example `* Buffer transport: CUDA zero-copy`.

## Installation

Run all the commands in the Isaac ROS environment: in Docker mode, run `isaac-ros activate` to open a shell in the Isaac ROS container; in Bare Metal mode, run `isaac-ros activate` in your terminal.

### 1. Get the source code

Clone the ZED ROS 2 Examples repository in the workspace, next to the ZED ROS 2 Wrapper:

```bash
cd ${ISAAC_ROS_WS}/src
git clone https://github.com/stereolabs/zed-ros2-examples.git
```

### 2. Install the dependencies

```bash
cd ${ISAAC_ROS_WS}
sudo apt-get update
rosdep update
rosdep install --from-paths src/zed-ros2-wrapper src/zed-ros2-examples/isaac_ros/isaac_ros_5/zed_isaac_ros5_april_tag --ignore-src -r -y
```

`rosdep` installs the Isaac ROS AprilTag package. The ZED ROS 2 Wrapper folder is listed so that `rosdep` uses the wrapper built in your workspace, instead of looking for its Debian packages.

**Docker**: the packages installed with `apt-get` in the container are lost when the container is removed. To keep them, add `ros-${ROS_DISTRO}-isaac-ros-apriltag` to a custom image layer, as described for the [object detection example](../zed_isaac_ros_object_detection/README.md#2-install-the-dependencies).

### 3. Build the example

```bash
cd ${ISAAC_ROS_WS}
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-up-to zed_isaac_ros5_april_tag
source install/local_setup.bash
```

Run `source ${ISAAC_ROS_WS}/install/local_setup.bash` in every new shell.

## Usage

Measure the printed tag: the tag size is the outer edge of the black border, without the white margin. Measure it on the paper, as printers often scale the page to fit the margins. Start the example with your camera model and the tag size in meters, for example for a 150 mm `tag36h11` tag and a ZED X Mini:

```bash
ros2 launch zed_isaac_ros5_april_tag zed_isaac_ros5_april_tag.launch.py camera_model:=zedxm tag_size:=0.150
```

Replace `zedxm` with the model of your camera, for example `zedxonegs`, `zedxone4k`, `zedx` or `zed2i`. Add `rviz:=true` to display the TF frame of each detected tag in RViz 2, over the colored point cloud of a stereo camera, or next to the image of a monocular camera. With a stereo camera, `rviz:=true` enables the depth processing (`NEURAL_LIGHT`) to compute the point cloud, which increases the GPU load.

A wrong tag size does not prevent the detection, but the distance of the tags is wrong in the same proportion: a tag printed at 150 mm instead of 176 mm is placed 17% too far.

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `camera_model` | (required) | The model of the camera. |
| `tag_family` | `tag36h11` | The tag family. |
| `tag_size` | `0.22` | The edge size of the tags in meters: the outer edge of the black border. |
| `backends` | `CUDA` | The detection backend, see [Detection backends](#detection-backends). |
| `rviz` | `false` | Start RViz 2 to display the tags with the point cloud (stereo cameras, depth processing enabled) or the image (monocular cameras). |
| `svo_path` | `live` | Path to an SVO file, to run the example without a camera. |

The default values of `tag_family`, `tag_size` and `backends` are set in the [config/zed_isaac_ros5_april_tag.yaml](./config/zed_isaac_ros5_april_tag.yaml) file, with the other parameters of the AprilTag node.

### Topics

| Topic | Type | Description |
| --- | --- | --- |
| `/zed_isaac/apriltag/tag_detections` | `isaac_ros_apriltag_interfaces/msg/AprilTagDetectionArray` | The detected tags: family, ID, center and corners in the image, pose in the camera optical frame. |
| `/tf` | `tf2_msgs/msg/TFMessage` | One frame per detected tag, named `<family>:<id>` (for example `tag36h11:69`), child of the optical frame of the image: `zed_left_camera_frame_optical` for stereo cameras, `zed_camera_frame_optical` for monocular cameras. |

### Detection backends

| Backend | Tag families | CPU load of the AprilTag container | Notes |
| --- | --- | --- | --- |
| `CUDA` (default) | `tag36h11` | 15% | NVIDIA cuAprilTags on the GPU, the fastest. Recommended. |
| `PVA` | all | 42% | VPI on the Programmable Vision Accelerator of the Jetson. |
| `CPU` | all | 105% (one core) | VPI on the CPU. |

Measured on a Jetson AGX Orin with a ZED X Mini at 1920x1200 and 30 FPS: the three backends process every image.

The families supported by `CPU` and `PVA` are `tag36h11`, `tag16h5`, `tag25h9`, `tag36h10`, `circle21h7`, `circle49h12`, `custom48h12`, `standard41h12` and `standard52h13`. For example, to detect `tag25h9` tags on the PVA:

```bash
ros2 launch zed_isaac_ros5_april_tag zed_isaac_ros5_april_tag.launch.py camera_model:=zedxm tag_family:=tag25h9 tag_size:=0.150 backends:=PVA
```

## The launch file explained

- **ZED camera parameters** ([config/zed_params.yaml](./config/zed_params.yaml)): the images are published at the full camera resolution (`general.pub_resolution: 'NATIVE'`), to detect smaller and farther tags, in the `bgr8` format (`video.enable_24bit_output: true`) read directly by the AprilTag node, with the CUDA zero-copy transport (`general.buffer_backend: 'cuda'`). The depth processing of the stereo cameras is disabled (`depth.depth_mode: 'NONE'`): the AprilTag node estimates the pose of the tags from the color image only. With `rviz:=true`, the launch file enables it (`NEURAL_LIGHT`) to display the point cloud. To reduce the GPU load, publish smaller images with `general.pub_resolution: 'CUSTOM'` and `general.pub_downscale_factor`: the tags are detected at a shorter distance.
- **Two component containers**: the ZED node runs in `/zed_isaac/zed_container` and the AprilTag node in `/zed_isaac/apriltag/apriltag_container`, as explained above. Intra-process communication is disabled (`enable_ipc:=false`): with it, the ZED node sends CPU images to the subscribers of its own container.
- **Latest image only**: the AprilTag node subscribes with a queue depth of 1 (`image_qos_depth` and `camera_info_qos_depth` in [config/zed_isaac_ros5_april_tag.yaml](./config/zed_isaac_ros5_april_tag.yaml)), because the `cuda` buffer backend can reuse the GPU memory of an image about 100 ms after it is published.

## Known issues

These issues are in the Isaac ROS 5.1 AprilTag package, with `cuda_buffer_backend` 0.1.2:

- **The AprilTag container stops with an error on Ctrl+C**: `double free or corruption (!prev)` and `process has died [..., exit code -6]`. It happens when the example is stopped, with all the backends, also when the ZED node publishes CPU images. The detections are not affected.
- **`CPU` backend: the AprilTag container can stop while running** with `from_input_buffer called on empty buffer`, after `IPC block recycled before import (stale UID)`: the ZED node reused the GPU memory of an image before the AprilTag node read it. We observed it once in four runs of two minutes. Use the `CUDA` or `PVA` backend, or set `general.buffer_backend: 'cpu'` in [config/zed_params.yaml](./config/zed_params.yaml) to publish CPU images.
