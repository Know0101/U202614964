# AirHUST 2026 新人筛选 · 代码提交

本仓库包含第一关、第二关的代码实现。

## 目录结构

```
.
├── level1/drone_bringup/   第一关：起飞与避障
└── level2/template/        第二关：绕圈飞行任务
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
