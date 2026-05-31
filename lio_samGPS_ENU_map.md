![alt text](image.png)

2026/5月31号，之前使用的初始雷达坐标系（第一帧雷达坐标系位置）为世界坐标系，第一帧雷达坐标系原点为定位和建图的世界坐标系原点（0，0），map_converter节点将后轴中心GPS位置输出转化为odometry/gps为雷达坐标系，就是以初始雷达坐标系原点输出GPS坐标（0，0）

之前存在的问题是：建出来的图是正确的，但不知道正北方的位置，就是建图的世界坐标是第一帧雷达坐标，但是我不清楚正北方是在那边。如果我要将建出来的图和真实的矢量地图（RTK数据导出来的定位）或者和google卫星地图进行比较，需要进行一个旋转和平移（因为真实的矢量地图是以第一帧的GPS位置ENU坐标系为初始世界坐标系的，这和第一帧雷达坐标系不一样），旋转平移起来比较麻烦。

所以当前程序是将世界坐标系修改为第一帧GPS位置的ENU坐标系。这样为了跟真实的矢量地图（RTK数据导出来的定位）进行比较，只需要平移一下就行了，获取第一帧GPS的位置信息（经纬度信息），然后给地图点云施加一个平移即可

codex resume 019e7990-021c-7192-a47a-bc715893cc58

初始第一帧输出的inspva：
lr@lr:~/jzxy_ws$ ros2 topic echo /sensing/gnss/jzxyuartinspva --once 
week_no: 2420
second_ofweek: 367922.65
latitude: 29.36711252307
longitude: 106.44578552681
altitude: 191.32
east_speed: 0.007
north_speed: -0.0
upper_speed: -0.002
pitch: -1.248
roll: 1.249
yaw: 209.967
vc: 0.007
gyro_x: -0.00129
gyro_y: 0.00813
gyro_z: -0.00267
acce_x: -0.49086
acce_y: -0.42623
acce_z: 9.83491
nsv1: 39
nsv2: 38
age: 1.0
align_st: 2
nav_st: 4
odo_st: 0
---

初始第一帧输出的/odometry/gps
lr@lr:~/LIO_SAM_ws$ ros2 topic echo --once /odometry/gps
header:
  stamp:
    sec: 1779948698
    nanosec: 869544419
  frame_id: gps_enu
child_frame_id: lidar_link_top
pose:
  pose:
    position:
      x: -2.87009800209496
      y: -4.916196233538578
      z: 1.2870856621498128
    orientation:
      x: 0.014881518950175428
      y: -0.003989285935048319
      z: -0.8658379772747802
      w: 0.5000872154936387
  covariance:
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
twist:
  twist:
    linear:
      x: 0.0
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: 0.0
  covariance:
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
---

初始第一帧输出的/odometry/gps_enu 
lr@lr:~/jzxy_ws$ ros2 topic echo --once /odometry/gps_enu 
header:
  stamp:
    sec: 1779948698
    nanosec: 869544419
  frame_id: gps_enu
child_frame_id: base_link
pose:
  pose:
    position:
      x: 0.0
      y: 0.0
      z: 0.0
    orientation:
      x: 0.014881518950175431
      y: -0.0039892859350483196
      z: -0.8658379772747804
      w: 0.5000872154936388
  covariance:
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
twist:
  twist:
    linear:
      x: 0.0
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: 0.0
  covariance:
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
---


  /odometry/gps_enu：

  表示后轴中心位姿
  坐标系：gps_enu
  原点：第一帧后轴中心
  方向：ENU/正北
  第一帧位置：x=0, y=0, z=0
  child_frame_id：baseFrame，一般是 base_link

  也就是说它是组合导航/RTK 输出的后轴中心轨迹，适合代表车辆定位中心。

  /odometry/gps：

  表示 lidar_link_top 位姿
  坐标系：gps_enu
  原点：第一帧后轴中心
  方向：ENU/正北
  第一帧位置：后轴中心到 lidar 的杆臂旋转到 gps_enu 后的位置
  child_frame_id：lidarFrame，一般是 lidar_link_top

  它是给普通 LIO-SAM 用的，因为 LIO-SAM 优化和保存地图时的 pose 表示的是 lidar 位姿，不是后轴中心位姿。

  两者关系是：

  /odometry/gps = /odometry/gps_enu + R * rearAxleToLidar

  更严格写成变换：

  T_gps_enu_lidar = T_gps_enu_rear * T_rear_lidar

  其中：

  rearAxleToLidarX: 5.6632
  rearAxleToLidarY: 0.0
  rearAxleToLidarZ: 1.4111

  举例，第一帧后轴中心是：

  /odometry/gps_enu.position = (0, 0, 0)

  如果第一帧 yaw 约为 -120 deg，那么 lidar 第一帧大约是：

  /odometry/gps.position = (-2.87, -4.92, 1.29)

  这正是你看到的初始化：

  Initialized first lidar pose from GPS odometry:
  xyz [-2.870, -4.916, 1.287]

  所以总结：

  /odometry/gps_enu：后轴中心，给 gps_odom_only 作为车辆/后轴里程计输入
  /odometry/gps：lidar 原点，给普通 LIO-SAM 初始化和 GPSFactor 使用
