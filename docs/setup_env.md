# Environment Variables <a id="environment-variables"></a>

[English](setup_env.md) | [日本語](setup_env_ja.md)

The following environment variables are required to communicate with Kachaka. They must be configured in your shell configuration file such as `~/.bashrc`.

## ROS Settings <a id="ros-settings"></a>

| Environment Variable | Default / Example | Description |
| --- | --- | --- |
| `ROS_DOMAIN_ID` | `1` | ROS 2 communication domain ID. Only nodes with the same ID communicate with each other. |
| `ROS_LOCALHOST_ONLY` | `0` | Restricts communication scope. `0` allows communication across the network rather than localhost only. |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | Specifies Cyclone DDS as the ROS 2 middleware implementation. |

## Kachaka Connection Settings <a id="kachaka-connection-settings"></a>

| Environment Variable | Default / Example | Description |
| --- | --- | --- |
| `KACHAKA_NAME` | `er_kachaka` | Name (ROS 2 namespace) of the target Kachaka. |
| `KACHAKA_IP` | `192.168.195.189` | IP address of the target Kachaka. |

## Launch Arguments <a id="launch-arguments"></a>

| Environment Variable | Default / Example | Description |
| --- | --- | --- |
| `SHELF_TYPE` | `0` | Specifies the mounted shelf type.<br>- `0`: No shelf<br>- `1`: Kachaka Base Shelf<br>- `2`: 2-tier Shelf<br>- `3`: 3-tier Shelf |
| `USE_RVIZ` | `True` | Whether to launch RViz. Set to `True` to enable. |
| `USE_TOF_POINTS` | `True` | Whether to use ToF sensor point clouds. Set to `True` to enable. |

## Fixed Settings <a id="fixed-settings"></a>

| Environment Variable | Default / Example | Description |
| --- | --- | --- |
| `GRPC_PORT` | `26400` | Port number used for gRPC communication with Kachaka. Normally unchanged. |
