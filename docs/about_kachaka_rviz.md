# RViz Display Items for Kachaka <a id="rviz-display-items"></a>

[English](about_kachaka_rviz.md) | [日本語](about_kachaka_rviz_ja.md)

Based on [`erasers_kachaka_bringup/rviz/erasers_kachaka.rviz`](../erasers_kachaka_bringup/rviz/erasers_kachaka.rviz), the display items registered when RViz starts are listed below.

| Display Item | Description |
| --- | --- |
| Grid | Displays a grid on the XY plane. |
| Kachaka | Displays the Kachaka robot model. |
| LiDAR | Displays LiDAR scan results. |
| Front Camera | Displays the front camera image. |
| Object Detect Image | Displays the image used for object detection. |
| Back Camera | Displays the rear camera image. |
| ToF Camera | Displays the ToF camera image. |
| ToF Points | Displays the ToF camera point cloud. |
| Map | Displays the generated map. |
| Local CostMap | Displays the local costmap. |
| Global CostMap | Displays the global costmap. |
| Goal Pose | Displays the configured goal pose. |
| TF | Displays TF (coordinate frame transforms). |
| Path | Displays the navigation path. |
| Kachaka Detect Object Pose | Displays the pose of detected objects. |
| Kachaka Detect Object Marker | Displays markers for detected objects. |

Note that `ToF Camera` and `ToF Points` are registered in the configuration but hidden at startup. You can enable them from the RViz Displays panel as needed.
