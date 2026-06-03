# LIO-SAM 初始世界坐标系创建逻辑说明

本文档基于当前工作区这份已修改的 LIO-SAM 代码，不只描述上游原版行为。

相关代码主要在：

- `include/lio_sam/utility.hpp`
- `src/imageProjection.cpp`
- `src/mapOptmization.cpp`
- `config/params.yaml`
- `launch/run.launch.py`
- `launch/run_with_navsat.launch.py`

## 1. LIO-SAM 中“世界坐标系”指什么

LIO-SAM 内部并没有单独创建一个数学意义上的 `world` 对象。它用 `transformTobeMapped[6]` 表示当前 lidar 在全局坐标系下的位姿：

```text
transformTobeMapped = [roll, pitch, yaw, x, y, z]
```

这个全局坐标系就是发布 odometry、path、key pose、地图点云时使用的 `odometryFrame`。

在当前代码里，发布位置包括：

- `/lio_sam/mapping/odometry`
- `/lio_sam/mapping/odometry_incremental`
- `/lio_sam/mapping/path`
- `/lio_sam/mapping/cloud_registered`
- `/lio_sam/mapping/map_local`
- `/lio_sam/mapping/map_global`

这些消息的 `header.frame_id` 基本都来自 `odometryFrame`。

因此，实际使用时应把 `odometryFrame` 理解为 LIO-SAM 的世界坐标系名称。

## 2. 当前代码如何选择 odometryFrame

参数在 `include/lio_sam/utility.hpp` 中读取：

```cpp
if (mappingMode == "gps_odom_only") {
    odometryFrame = gpsOdomOnlyOdometryFrame;
    gpsTopic = gpsOdomOnlyTopic;
} else {
    odometryFrame = lioSamOdometryFrame;
}
```

当前 `config/params.yaml` 中：

```yaml
mappingMode: "lio_sam"
lioSamOdometryFrame: "gps_enu"
gpsOdomOnlyOdometryFrame: "gps_enu"
mapFrame: "map"
```

所以当前普通 LIO-SAM 模式下，实际世界坐标系名是：

```text
gps_enu
```

不是默认的 `odom`。

launch 文件里还发布了一个静态变换：

```text
map -> gps_enu = identity
```

所以 RViz Fixed Frame 使用 `map` 时，视觉上等价于在 `gps_enu` 下看 LIO-SAM 结果。

注意：`mapFrame` 参数在当前 `mapOptmization.cpp` 的主要发布路径中基本没有参与位姿计算；真正决定 LIO-SAM 输出 frame 的是 `odometryFrame`。

## 3. 第一帧位姿如何决定世界坐标系

第一帧进入 `mapOptimization::updateInitialGuess()` 时，如果还没有 key pose：

```cpp
if (cloudKeyPoses3D->points.empty()) {
    ...
}
```

此时 `transformTobeMapped` 的第一次赋值就定义了 LIO-SAM 世界坐标系相对第一帧 lidar 或外部 odometry 的关系。

后续第一帧会作为 GTSAM 的 prior 加入：

```cpp
gtSAMgraph.add(PriorFactor<Pose3>(0, trans2gtsamPose(transformTobeMapped), priorNoise));
initialEstimate.insert(0, trans2gtsamPose(transformTobeMapped));
```

因此第一帧初始化不是临时量，而是整个轨迹和地图坐标系的起点。

## 4. 当前代码新增的最高优先级：initializePoseFromGpsOdom

当前代码中，第一帧初始化优先判断：

```cpp
if (initializePoseFromGpsOdom) {
    findGpsOdomPoseForTime(..., transformTobeMapped);
} else {
    transformTobeMapped[0] = cloudInfo.imu_roll_init;
    transformTobeMapped[1] = cloudInfo.imu_pitch_init;
    transformTobeMapped[2] = cloudInfo.imu_yaw_init;

    if (!useImuHeadingInitialization)
        transformTobeMapped[2] = 0;
}
```

所以：

```text
initializePoseFromGpsOdom 优先级高于 useImuHeadingInitialization
```

只要 `initializePoseFromGpsOdom: true`，第一帧位姿就直接来自 GPS odometry，`useImuHeadingInitialization` 不再决定第一帧 yaw。

当前配置是：

```yaml
initializePoseFromGpsOdom: true
useImuHeadingInitialization: true
gpsTopic: "/odometry/gps"
lioSamOdometryFrame: "gps_enu"
```

因此当前实际行为是：

```text
第一帧 lidar 位姿 = /odometry/gps 中与当前点云时间最接近的 pose
世界坐标系 = /odometry/gps 所在的坐标系语义
输出 frame_id = gps_enu
```

这里有一个重要假设：`/odometry/gps` 的 position 和 orientation 已经表达的是 lidar 原点在 `gps_enu` 下的位姿。

`findGpsOdomPoseForTime()` 只是把 `/odometry/gps.pose.pose` 直接拆成 RPY 和 XYZ，没有乘 `gpsOdomToLidarAffine`。因此如果 `/odometry/gps` 是后轴中心、GNSS 天线、IMU 或其他点的位姿，而不是 lidar 原点，第一帧初始化就会带有杆臂误差。

## 5. initializePoseFromGpsOdom: false 时的原版初始化逻辑

当：

```yaml
initializePoseFromGpsOdom: false
```

第一帧初始化回到 LIO-SAM 常规逻辑。

### 5.1 useImuHeadingInitialization: true

第一帧：

```text
x = 0
y = 0
z = 0
roll  = imu_roll_init
pitch = imu_pitch_init
yaw   = imu_yaw_init
```

含义：

```text
世界坐标系原点 = 第一帧 lidar 原点
世界坐标系姿态 = IMU 初始 roll/pitch/yaw 对齐后的姿态
```

如果 IMU 的 yaw 来自 GNSS/INS 或磁航向，并且已经转换到 lidar/ROS 约定，那么 LIO-SAM 初始世界系的水平朝向会采用这个 yaw。

这通常用于有 GPS/ENU 约束的场景：让 LIO-SAM 初始 yaw 和外部 ENU/GPS odometry 的 yaw 尽量一致，避免 GPS factor 在后续把轨迹强行扭转。

### 5.2 useImuHeadingInitialization: false

第一帧：

```text
x = 0
y = 0
z = 0
roll  = imu_roll_init
pitch = imu_pitch_init
yaw   = 0
```

含义：

```text
世界坐标系原点 = 第一帧 lidar 原点
世界坐标系 yaw = 把第一帧 lidar heading 当作 0
世界坐标系 roll/pitch = 使用 IMU 初始 roll/pitch 做重力方向对齐
```

这也是很多人说“LIO-SAM 世界系是第一帧 lidar 坐标系”的来源。但严格说，这句话只说对了一部分：

- 原点确实是第一帧 lidar 原点。
- yaw 确实把第一帧水平朝向当作 0。
- 但 roll/pitch 没有强制为 0，而是来自 IMU。

因此它不是完整的第一帧原始 lidar 坐标系，除非第一帧 IMU roll/pitch 本身接近 0。

## 6. 为什么 useImuHeadingInitialization: false 时还保留 roll/pitch

IMU 可以通过重力观测比较可靠地知道设备的 roll 和 pitch：

```text
roll  = 左右倾斜
pitch = 前后俯仰
```

但单靠重力无法确定 yaw：

```text
yaw = 水平面内朝向
```

所以 LIO-SAM 默认做法是：

```text
roll/pitch 使用 IMU
yaw 是否使用 IMU 由 useImuHeadingInitialization 控制
```

保留 roll/pitch 的主要作用是把世界坐标系的 z 轴和重力方向对齐，使地图的 XY 平面接近水平面，Z 轴接近竖直方向。

这样做有几个实际意义。

第一，IMU 预积分需要正确处理重力。如果初始 roll/pitch 错了，一部分重力会被误解释成车辆水平加速度，速度和位置会很快漂。

第二，建出来的地图更接近真实水平世界。如果车辆停在坡上，或 lidar 安装本身有俯仰角，直接使用原始第一帧 lidar 坐标轴会让整个地图跟着倾斜。

第三，后端优化、GPS factor、姿态约束在一个重力对齐的世界系下更容易保持物理一致。

## 7. “不是完整的第一帧原始 lidar 坐标系”是什么意思

如果严格定义：

```text
世界坐标系 = 第一帧原始 lidar 坐标系
```

那么第一帧 lidar 在世界系下的位姿应该是单位变换：

```text
T_world_lidar0 = Identity

x = 0
y = 0
z = 0
roll = 0
pitch = 0
yaw = 0
```

也就是第一帧 lidar 的 x/y/z 三根轴和 world 的 x/y/z 三根轴完全重合。

但 LIO-SAM 在 `useImuHeadingInitialization: false` 时实际是：

```text
T_world_lidar0 = [R(imu_roll_init, imu_pitch_init, 0), 0]
```

也就是：

```text
原点重合
yaw 方向归零
roll/pitch 按 IMU 做了旋转
```

举例：

如果第一帧车辆在坡上，IMU 测得：

```text
roll  = 0 deg
pitch = 5 deg
yaw   = 80 deg
```

且：

```yaml
initializePoseFromGpsOdom: false
useImuHeadingInitialization: false
```

那么 LIO-SAM 第一帧使用：

```text
roll  = 0 deg
pitch = 5 deg
yaw   = 0 deg
```

这时世界系原点在第一帧 lidar 原点，但世界系姿态已经根据 pitch 做了重力对齐，不是完全照搬第一帧 lidar 的原始坐标轴。

只有当：

```text
imu_roll_init  ≈ 0
imu_pitch_init ≈ 0
```

时，第一帧 lidar 坐标系才近似等于 LIO-SAM 的初始世界坐标系。

## 8. gps_odom_only 模式下的世界坐标系

当前代码还新增了：

```yaml
mappingMode: "gps_odom_only"
```

该模式下：

```text
scan-to-map 优化被绕过
GTSAM odom/GPS factor 被绕过
loop closure 被关闭
```

每一帧直接从 `gpsOdomOnlyTopic` 查找最近的 6DoF odometry，然后计算 lidar 位姿：

```cpp
gpsOdomPose = pose from gps odometry
lidarPose = gpsOdomPose * gpsOdomToLidarAffine
```

即：

```text
T_world_lidar = T_world_gps_odom * T_gps_odom_lidar
```

当前配置中：

```yaml
gpsOdomOnlyTopic: "/odometry/gps_enu"
gpsOdomOnlyOdometryFrame: "gps_enu"
gpsOdomToLidarX: 5.6632
gpsOdomToLidarY: 0.0
gpsOdomToLidarZ: 1.4111
```

因此 gps_odom_only 模式下，世界坐标系完全由 `/odometry/gps_enu` 的坐标系定义。LIO-SAM 只是把每帧点云按照外部 odometry 和杆臂外参放进这个世界系建图。

这和普通 `mappingMode: "lio_sam"` 加 `initializePoseFromGpsOdom: true` 不同：

- 普通模式只在第一帧用 `/odometry/gps` 初始化，后续仍然走 scan-to-map、IMU、GTSAM。
- `gps_odom_only` 模式每一帧都直接用外部 GPS/INS odometry，不再做 LIO-SAM scan-to-map 优化。

## 9. GPS factor 对世界坐标系的要求

普通 LIO-SAM 模式下，GPS factor 在 `addGPSFactor()` 中把 `/odometry/gps` 的 position 加入图优化：

```cpp
GPSFactor(..., Point3(gps_x, gps_y, gps_z), gps_noise)
```

这里同样没有做坐标系转换。代码直接假设：

```text
/odometry/gps 的 xyz 已经在 LIO-SAM 的 odometryFrame 下
```

当前配置中 `odometryFrame = gps_enu`，所以 `/odometry/gps` 必须已经是 `gps_enu` 下的 lidar 原点位置，或者至少和 LIO-SAM 当前世界系一致。

如果 `/odometry/gps` 是经纬度、UTM、后轴中心、GNSS 天线位置，或 frame 语义和 `odometryFrame` 不一致，需要在进入 LIO-SAM 之前转换好。LIO-SAM 的 GPS factor 不会根据 `frame_id` 自动查 TF 变换。

## 10. 当前配置的实际世界系总结

当前 `config/params.yaml` 的有效组合是：

```yaml
mappingMode: "lio_sam"
lioSamOdometryFrame: "gps_enu"
useImuHeadingInitialization: true
initializePoseFromGpsOdom: true
gpsTopic: "/odometry/gps"
```

因此当前运行时：

```text
LIO-SAM 世界坐标系名 = gps_enu
第一帧 lidar 初始位姿 = /odometry/gps 中最近时间戳的 pose
第一帧原点 = /odometry/gps 给出的 xyz
第一帧姿态 = /odometry/gps 给出的 quaternion 转 RPY
useImuHeadingInitialization 不决定第一帧 yaw
```

如果 `/odometry/gps` 第一帧被设计为：

```text
lidar 原点在 gps_enu 下的位置 = (0, 0, 0)
lidar yaw 与 ENU heading 对齐
```

那么 LIO-SAM 地图就会从 `gps_enu` 原点开始，方向也接近 ENU。

如果 `/odometry/gps` 第一帧不是零点，例如已经是全局 ENU 坐标中的某个绝对位置，那么 LIO-SAM 第一帧也会从这个绝对坐标开始建图。

## 11. 参数组合速查表

| mappingMode | initializePoseFromGpsOdom | useImuHeadingInitialization | 第一帧原点 | 第一帧 roll/pitch | 第一帧 yaw | 世界系语义 |
| --- | --- | --- | --- | --- | --- | --- |
| `lio_sam` | `true` | 任意 | `/odometry/gps` 的 xyz | `/odometry/gps` 姿态 | `/odometry/gps` 姿态 | 由 `/odometry/gps` 和 `lioSamOdometryFrame` 定义 |
| `lio_sam` | `false` | `true` | 第一帧 lidar 原点 | IMU 初始 roll/pitch | IMU 初始 yaw | 第一帧位置为零，姿态采用 IMU 全姿态 |
| `lio_sam` | `false` | `false` | 第一帧 lidar 原点 | IMU 初始 roll/pitch | 0 | 第一帧位置为零，水平朝向归零，重力方向对齐 |
| `gps_odom_only` | 不关键 | 不关键 | 外部 odometry 决定 | 外部 odometry 与杆臂外参决定 | 外部 odometry 与杆臂外参决定 | 完全由 `gpsOdomOnlyTopic` 的坐标系定义 |

## 12. 实用判断方法

可以通过以下方式确认当前世界系是否符合预期。

查看第一帧 `/lio_sam/mapping/odometry`：

```bash
ros2 topic echo --once /lio_sam/mapping/odometry
```

重点看：

```text
header.frame_id
pose.pose.position
pose.pose.orientation
```

如果 `initializePoseFromGpsOdom: true`，第一帧应该接近 `/odometry/gps` 同时间 pose。

如果 `initializePoseFromGpsOdom: false` 且 `useImuHeadingInitialization: false`，第一帧 position 应接近 0，orientation 的 yaw 应接近 0，但 roll/pitch 可能不是 0。

查看 TF：

```bash
ros2 run tf2_ros tf2_echo gps_enu odom_mapping
```

或 RViz 中看 TF tree，确认：

```text
map -> gps_enu
gps_enu -> odom_mapping
```

其中 `gps_enu -> odom_mapping` 是 LIO-SAM 发布的当前 lidar pose。

## 13. 常见误区

误区一：

```text
useImuHeadingInitialization: false 就等于完全使用第一帧 lidar 坐标系
```

不完全对。它只是不使用 IMU yaw，roll/pitch 仍来自 IMU。

误区二：

```text
打开 useImuHeadingInitialization: true 后，当前代码第一帧 yaw 一定来自 IMU
```

不一定。当前配置 `initializePoseFromGpsOdom: true` 时，第一帧 yaw 来自 `/odometry/gps`，不是 IMU。

误区三：

```text
GPS odometry 的 frame_id 写对了，LIO-SAM 就会自动变换
```

不对。当前 LIO-SAM GPS factor 和 GPS 初始化逻辑直接使用 odometry 数值，不根据 `frame_id` 自动查 TF。

误区四：

```text
mapFrame: "map" 决定 LIO-SAM 内部世界系
```

当前主要建图和 odometry 发布使用的是 `odometryFrame`。在当前配置中，普通 LIO-SAM 模式下 `odometryFrame` 被设置为 `lioSamOdometryFrame`，即 `gps_enu`。

