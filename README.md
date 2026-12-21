<div align="center">
  <h1>QRB ROS Benchmark</h1>
  <p align="center">
   <img src="./docs/assets/qrb_ros_benchmark.png" width="300">
  </p>
  <p>ROS2 package for evaluating performance of ROS components on Qualcomm robotics platforms</p>
  <a href="https://ubuntu.com/download/qualcomm-iot" target="_blank"><img src="https://img.shields.io/badge/Qualcomm%20Ubuntu-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Qualcomm Ubuntu"></a>
  <a href="https://docs.ros.org/en/jazzy/" target="_blank"><img src="https://img.shields.io/badge/ROS%20Jazzy-1c428a?style=for-the-badge&logo=ros&logoColor=white" alt="Jazzy"></a>
</div>

> [!NOTE]
> This repository is currently migrating to ROS 2 Lyrical. Documentation may still reference Jazzy, and some features may not be fully supported yet.

---

## 👋 Overview
**QRB ROS Benchmark** is a benchmarking tool designed for evaluating performance of ROS components on Qualcomm robotics platforms. It provides reusable components for benchmarking various message types and ROS nodes, with a focus on zero-copy transport mechanisms.

<div align="center">
  <img src="./docs/assets/architecture.png" alt="architecture">
</div>

<br>

**QRB ROS Benchmark** builds on [ros2_benchmark](https://github.com/NVIDIA-ISAAC-ROS/ros2_benchmark) and extends it with specialized components for benchmarking QRB ROS transport types, including:

- QRB transport types (Image, IMU, PointCloud2)
- DMABuf transport types (Image, PointCloud2)
- Standard ROS message types

---

## 🔎 Table of Contents
  * [APIs](#-apis)
  * [Supported Targets](#-supported-targets)
  * [Installation](#-installation)
  * [Usage](#-usage)
  * [Build from Source](#-build-from-source)
  * [Contributing](#-contributing)
  * [License](#-license)

---

## ⚓ APIs
The basic usage is same to [ros2_benchmark](https://github.com/NVIDIA-ISAAC-ROS/ros2_benchmark) and following are the exclusive message tyeps supported by QRB ROS Benchmark:

**QRB Transport Types:**
- `qrb_ros/transport/type/Image`
- `qrb_ros/transport/type/Imu`
- `qrb_ros/transport/type/PointCloud2`
- `qrb_ros_tensor_list_msgs::msg::TensorList`

**DMABuf Transport Types:**
- `dmabuf_transport/type/Image`
- `dmabuf_transport/type/PointCloud2`

---

## 🎯 Supported Targets

<table >
  <tr>
    <th>Development Hardware</th>
    <th>Hardware Overview</th>
  </tr>
  <tr>
  </tr>
    <tr>
    <td>Qualcomm Dragonwing™ IQ-9075 EVK</td>
    <th><a href="https://www.qualcomm.com/products/internet-of-things/industrial-processors/iq9-series/iq-9075"><img src="https://s7d1.scene7.com/is/image/dmqualcommprod/dragonwing-IQ-9075-EVK?$QC_Responsive$&fmt=png-alpha" width="160"></a></th>
  </tr>
</table>

---

## ✨ Installation

> [!IMPORTANT]
> **PREREQUISITES**: The following steps need to be run on **Qualcomm Ubuntu** and **ROS Jazzy**.<br>
> Reference [Install Ubuntu on Qualcomm IoT Platforms](https://ubuntu.com/download/qualcomm-iot) and [Install ROS Jazzy](https://docs.ros.org/en/jazzy/index.html) to setup environment. <br>
> For Qualcomm Linux, please check out the [Qualcomm Intelligent Robotics Product SDK](https://docs.qualcomm.com/bundle/publicresource/topics/80-70018-265/introduction_1.html?vproduct=1601111740013072&version=1.4&facet=Qualcomm%20Intelligent%20Robotics%20Product%20(QIRP)%20SDK) documents.

Add Qualcomm IOT PPA for Ubuntu:

```bash
sudo add-apt-repository ppa:ubuntu-qcom-iot/qcom-ppa
sudo add-apt-repository ppa:ubuntu-qcom-iot/qirp
sudo apt update
```

Install Debian package:

```bash
sudo apt install ros-jazzy-qrb-ros-benchmark
```

## 🚀 Usage

Install the qrb-ros-transport-image-type message:
```bash
sudo add-apt-repository ppa:ubuntu-qcom-iot/qcom-ppa
sudo add-apt-repository ppa:ubuntu-qcom-iot/qirp
sudo apt update
sudo apt install ros-jazzy-qrb-ros-transport-image-type
```

Here comes the minimum template for evaluating [qrb_ros/transport/type/Image](https://github.com/qualcomm-qrb-ros/qrb_ros_transport/tree/main/qrb_ros_transport_image_type):

```bash
vim qrb-ros-transport-image-type_launch.py
```

Write code below into qrb-ros-transport-image-type_launch.py
```python
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ros2_benchmark import ImageResolution
from ros2_benchmark import ROS2BenchmarkConfig, ROS2BenchmarkTest

def launch_setup(container_prefix, container_sigterm_timeout):
    data_loader_node = ComposableNode(
        name='DataLoaderNode',
        namespace=TestQrbNode.generate_namespace(),
        package='ros2_benchmark',
        plugin='ros2_benchmark::DataLoaderNode',
    )

    # QrbPlaybackNode
    playback_node = ComposableNode(
        name='QrbPlaybackNode',
        namespace=TestQrbNode.generate_namespace(),
        package='qrb_ros_benchmark',
        plugin='qrb_ros::benchmark::QrbPlaybackNode',
        parameters=[{
            'data_formats': [
                'qrb_ros/transport/type/Image'
            ],
        }],
        remappings=[
            ('buffer/input0', '/data_loader_image'),
            ('input0', '/playback_image')
        ]
    )

    # Insert QRB ROS nodes

    # QrbMonitorNode
    monitor_node = ComposableNode(
        name='QrbMonitorNode',
        namespace=TestQrbNode.generate_namespace(),
        package='qrb_ros_benchmark',
        plugin='qrb_ros::benchmark::QrbMonitorNode',
        parameters=[{
            'monitor_data_format': 'qrb_ros/transport/type/Image',
        }]
    )

    composable_node_container = ComposableNodeContainer(
        name='container',
        namespace=TestQrbNode.generate_namespace(),
        package='rclcpp_components',
        executable='component_container_mt',
        prefix=container_prefix,
        sigterm_timeout=container_sigterm_timeout,
        composable_node_descriptions=[
            data_loader_node,
            playback_node,
            monitor_node,
            # Insert QRB ROS nodes
        ],
        output='screen'
    )

    return [composable_node_container]

def generate_test_description():
    return TestQrbNode.generate_test_description_with_nsys(launch_setup)

class TestQrbNode(ROS2BenchmarkTest):
    config = ROS2BenchmarkConfig(
        benchmark_name='Qrb_ros_transport image Test Benchmark',
        input_data_path='/path/to/rosbag',
        publisher_upper_frequency=100.0,
        publisher_lower_frequency=10.0,
        playback_message_buffer_size=10
    )

    def test_benchmark(self):
        self.run_benchmark()
```

Start the qrb-ros-transport-image-type benchmark:
```bash
source /opt/ros/jazzy/setup.bash
launch_test qrb-ros-transport-image-type_launch.py
```

For more usage, please see: [ros2_benchmark](https://github.com/NVIDIA-ISAAC-ROS/ros2_benchmark)

## 👨‍💻 Build from Source

`main` targets Ubuntu 26.04 ARM64 with ROS Lyrical installed. The Lyrical
build and runtime validation is tracked in [issue #23](https://github.com/qualcomm-qrb-ros/qrb_ros_benchmark/issues/23).
The benchmark framework does not directly depend on QNN: synthetic Image/IMU
playback and monitoring can be validated independently. Benchmarking a pipeline
that includes QNN inference still requires a ready QNN runtime.

Install build tools and Qualcomm dependencies (the QIRP PPA has no Resolute index):

```bash
sudo apt-get update
sudo apt-get install -y git git-lfs curl software-properties-common python3-colcon-common-extensions python3-rosdep
sudo add-apt-repository -y ppa:ubuntu-qcom-iot/qcom-ppa
sudo apt-get update
source /opt/ros/lyrical/setup.bash
mkdir -p ~/ros-ws/src
cd ~/ros-ws/src
git lfs install
for repo in ros2_benchmark qrb_ros_transport lib_mem_dmabuf dmabuf_transport qrb_ros_benchmark qrb_ros_interfaces; do
  git clone --branch main https://github.com/qualcomm-qrb-ros/${repo}.git
done
cd ~/ros-ws
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
curl -fsSL https://raw.githubusercontent.com/qualcomm-qrb-ros/qrb_ros_distro/main/qrb-ros-dep/qcom-distribution.yaml -o qcom-distribution.yaml
printf 'yaml file://%s/qcom-distribution.yaml\n' "$PWD" | sudo tee /etc/ros/rosdep/sources.list.d/30-qcom.list
rosdep update
rosdep install -y --rosdistro lyrical --from-paths src --ignore-src
colcon build --packages-up-to qrb_ros_benchmark
source install/setup.bash
```

### Non-QNN functional validation

Run the synthetic Image and QRB IMU recording/playback/monitoring checks:

```bash
export ROS_DOMAIN_ID=97
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 src/qrb_ros_benchmark/scripts/benchmark_smoke_test.py
```

Each case records 10 messages, replays 100 messages, and checks that the monitor
receives all 100. Logs and `results.json` are written to `functional-results/`;
the script exits unsuccessfully on a failed case. This checks functional message
flow, not target performance or QNN inference. No physical IMU or model is needed.

On a target with working DMA heaps, additionally test the image adapters:

```bash
python3 src/qrb_ros_benchmark/scripts/benchmark_smoke_test.py --include-dma --output functional-results-dma
```

CI runs the non-DMA cases against the built Debian packages. Target-device results
and any remaining dependency blockers are recorded in issue #23. The Jazzy
installation and live IMU example above require their matching Jazzy environment;
the live example also requires an installed and working `qrb_ros_imu` driver.

---

## 🤝 Contributing

We love community contributions! Get started by reading our [CONTRIBUTING.md](CONTRIBUTING.md).
Feel free to create an issue for bug report, feature requests or any discussion.

---

## 📜 License

Project is licensed under the [BSD-3-Clause](https://spdx.org/licenses/BSD-3-Clause.html) License. See [LICENSE](./LICENSE) for the full license text.
