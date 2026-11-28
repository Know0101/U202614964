# AirHUST 2026 新人筛选 · 代码提交

本仓库包含第一关、第二关、第三关的代码实现。

## 目录结构

```
.
├── level1/drone_bringup/        第一关：起飞与避障
├── level2/template/             第二关：绕圈飞行任务
└── level3/tutorial_pcl_basic/   第三关：点云处理（PCL）
```

## 第一关 level1/drone_bringup

- 修复 `CMakeLists.txt`：声明 `drone_backend` 依赖，编译 `flight_node` 目标，补充 include 路径
- 修复 `package.xml`：补齐 `geometry_msgs`、`std_msgs` 的 build/exec 依赖
- `src/flight_node.cpp`：实现 10Hz 心跳、订阅障碍物距离、起飞到 1.5m、距离小于 0.5m 时降落

## 第二关 level2/template

基于 template 副本实现圆周绕飞：

- `include/template.h`：起飞高度 `ALTITUDE` 改为 2.0
- `config/template.yaml`：外置圆心、半径、分段数等参数
- `src/template.cpp`：状态机 case 2 飞向圆周起点，case 3 按角度参数化依次飞 N 个航点绕一圈

参数修改后无需重新编译，用 `roslaunch` 启动即生效。

## 第三关 level3/tutorial_pcl_basic

基于 PCL 的点云处理填空练习，点云类型统一为 `pcl::PointCloud<pcl::PointXYZI>`：

- `src/01_io.cpp`：读取 `demo_room.pcd`，打印点数/包围盒/单点信息，另存为二进制 PCD
- `src/02_publish.cpp`：用 `pcl::toROSMsg` 把点云转成 `sensor_msgs::PointCloud2` 发到 `/demo_room`，rviz 可视化
- `src/03_filter.cpp`：VoxelGrid 体素降采样 → StatisticalOutlierRemoval 统计去噪 → CropBox 区域提取
- `src/05_cluster.cpp`：EuclideanClusterExtraction 欧式聚类 + `compute3DCentroid` 算每堆质心
- `src/07_pipeline.cpp`：在线处理流水线（累加建图→降采样→去噪→聚类），订阅 `/cloud_registered`，需仿真环境

验证输出（`./run 1` / `./run 3` / `./run 5`）：点数 112400，体素降采样 91064，去噪 90311，区域提取 3987，聚类分出 3 堆。
