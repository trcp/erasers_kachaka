# 🤖 Setup via ROS 2 (Ubuntu 22.04 / Humble)

[English](setup_via_ros.md) | [日本語](setup_via_ros_ja.md)

> [!IMPORTANT]
> This repository is designed for **Ubuntu 22.04** and **ROS 2 Humble**. Before proceeding with this setup, please install ROS 2 Humble by following the [**ROS 2 Humble Installation Documentation**](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

## Setup Procedure <a id="setup-procedure"></a>

1. **Create a ROS 2 workspace and clone `erasers_kachaka`**<br>
    Create a workspace directory (e.g., `~/ros2_ws` ) and clone `erasers_kachaka` into `src/erasers_kachaka`.
    ```bash
    mkdir -p ~/ros2_ws/src ~/ros2_ws/thirdparty
    cd ~/ros2_ws
    git clone https://github.com/trcp/erasers_kachaka.git src/erasers_kachaka
    ```

1. **Verify required commands**<br>
    After installing ROS 2 Humble on Ubuntu 22.04, ensure that `git`, `vcs`, `colcon`, `pip`, `protoc`, and `grpc_cpp_plugin` are available. See the [ROS 2 Humble Installation Documentation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) for ROS 2 installation details.
    Workspace package dependencies will be installed later using `rosdep install`.

1. **Download dependent repositories**<br>
    Clone the dependent packages of `erasers_kachaka` into the `thirdparty` directory.
    ```bash
    vcs import thirdparty < src/erasers_kachaka/depends.repos
    ```

1. **Install protobuf and gRPC dependencies**<br>
    ```bash
    sudo apt update && \
    sudo apt install -y \
        libprotobuf-dev \
        libgrpc++-dev \
        nlohmann-json3-dev \
        protobuf-compiler-grpc
    ```

1. **Generate gRPC source code from protobuf**<br>
    Generate the C++ source files used by `kachaka_grpc_ros2_bridge` from the protobuf definitions in `kachaka-api`.
    ```bash
    mkdir -p thirdparty/kachaka-api/ros2/kachaka_grpc_ros2_bridge/gen-src
    protoc -I thirdparty/kachaka-api/protos \
      --grpc_out=thirdparty/kachaka-api/ros2/kachaka_grpc_ros2_bridge/gen-src \
      --plugin=protoc-gen-grpc=/usr/bin/grpc_cpp_plugin \
      --cpp_out=thirdparty/kachaka-api/ros2/kachaka_grpc_ros2_bridge/gen-src \
      thirdparty/kachaka-api/protos/*.proto
    ```

1. **Initialize `rosdep` and install package dependencies**<br>
    If this is your first time using `rosdep`, run `sudo rosdep init` once. If you receive an error stating it is already initialized, proceed to `rosdep update`.
    ```bash
    sudo rosdep init
    rosdep update
    ```
    Update your `apt` package index.
    ```bash
    sudo apt update
    ```
    Source the ROS 2 Humble environment.
    ```bash
    source /opt/ros/humble/setup.bash
    ```
    Install dependencies using `rosdep`. This step may take some time.
    ```bash
    rosdep install -y -i --from-path thirdparty
    rosdep install -y -i --from-path src \
      --skip-keys "emcl2 rclpy_util kachaka_grpc_ros2_bridge kachaka_description kachaka_interfaces kachaka_shelf_description"
    ```
    If `rosdep update` fails, check your internet connection and proxy settings before retrying. If errors occur for the skipped keys when resolving `src` dependencies, verify that none of the `--skip-keys` entries are missing.

1. **Replace `kachaka-api` source code**<br>
    Copy the project-specific dynamic TF bridge implementation into `kachaka-api`.
    ```bash
    cp src/erasers_kachaka/customs/dynamic_tf_bridge.cpp \
      thirdparty/kachaka-api/ros2/kachaka_grpc_ros2_bridge/src/dynamic_tf_bridge.cpp
    ```

1. **Install Python dependencies**<br>
    Install the required Python packages.
    ```bash
    pip install -r src/erasers_kachaka/requirements.txt ipython
    ```

1. **Configure local environment variables**<br>
    The environment variables described in [Environment Variables](setup_env.md) are required. Append the following lines to the end of `~/.bashrc`, and update `KACHAKA_IP` to match your Kachaka's IP address.
    ```bash
    export ROS_DOMAIN_ID=1
    export ROS_LOCALHOST_ONLY=0
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export KACHAKA_NAME="er_kachaka"
    export KACHAKA_IP=192.168.8.11
    export SHELF_TYPE=0
    export USE_RVIZ=True
    export USE_TOF_POINTS=True
    export GRPC_PORT=26400
    export API_GRPC_BRIDGE_SERVER_URI="${KACHAKA_IP}:${GRPC_PORT}"
    ```
    Apply the changes to your current terminal session.
    ```bash
    source ~/.bashrc
    ```

1. **Build the workspace**<br>
    Build the workspace with `colcon`.
    ```bash
    colcon build --symlink-install --packages-up-to erasers_kachaka_bringup
    ```
    Once the build finishes, source the workspace setup script.
    ```bash
    source install/setup.bash
    ```
    To avoid running this every time, it is recommended to append it to `~/.bashrc` using the absolute path to your workspace.
    ```bash
    source ~/ros2_ws/install/setup.bash
    ```

1. **Verify the installation**<br>
    Run the following command to verify that the `kachaka` packages have been built.
    ```bash
    ros2 pkg list | grep kachaka
    ```
    If the following packages are listed, the setup is complete.
    ```text
    erasers_kachaka_bringup
    erasers_kachaka_cartographer
    erasers_kachaka_common
    erasers_kachaka_description
    erasers_kachaka_navigation
    erasers_kachaka_teleop
    erasers_kachaka_vision
    kachaka_description
    kachaka_grpc_ros2_bridge
    kachaka_interfaces
    kachaka_shelf_description
    ```

## Troubleshooting <a id="troubleshooting"></a>

1. **ROS 2 commands not found**<br>
    If `ros2` or `colcon` cannot be found, source the ROS 2 Humble setup script.
    ```bash
    source /opt/ros/humble/setup.bash
    ```

1. **Cannot communicate with Kachaka**<br>
    Verify that `KACHAKA_IP` is correct and test connectivity with `ping`.
    ```bash
    ping $KACHAKA_IP
    ```
