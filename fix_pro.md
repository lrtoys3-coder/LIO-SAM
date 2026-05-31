可以顺利使用lio-sam进行建图，主要修改：
1. 将gps定位点修改至lidar坐标原点（之前为后轴中心，补偿杆臂）
2. 将imutopic修改为imu_correct,之前使用的/sensing/imu/tamagawa/imu_raw为6轴imu只有加速度和角速度，缺少姿态信息，imu_correct的加速度和角速度信息为/sensing/gnss/jzxyuartrawimu获取，，姿态信息由/sensing/gnss/jzxyuartinspva中的姿态信息获取，需要经过坐标变换得到（jzxyuartrawimu和jzxyuartinspva为x右y前z上，imu_correct坐标系为x前y左z上）

/imu_correct的角速度（弧度制）来自/sensing/gnss/jzxyuartrawimu（角度制）
/imu_correct和/sensing/gnss/jzxyuartrawimu和/sensing/imu/tamagawa/imu_raw的角速度/加速度完全一样（除了单位需要转换一下）
/sensing/gnss/jzxyuartinspva中有加速度/角速度/姿态信息
/sensing/gnss/jzxyuartinspva中的角速度和/sensing/gnss/jzxyuartrawimu中的角速度并不相等，相位相差几个毫秒，大小近似相等，说明/sensing/gnss/jzxyuartinspva中的角速度和加速度是有滤波处理的。
/sensing/gnss/jzxyuartinspva中的yaw角是和正北方的夹角，顺时针为正
/sensing/gnss/jzxyuartinspva中的roll角是绕x轴旋转的角，但是/sensing/gnss/jzxyuartinspva中为x右y前z上，所以这里的roll角等于车辆坐标系x前y左z上的-pitch角，现场观测车辆加速时，车辆抬头，roll角为正
/sensing/gnss/jzxyuartinspva中的pitch角是绕y轴旋转的角，但是/sensing/gnss/jzxyuartinspva中为x右y前z上，所以这里的pitch角等于车辆坐标系x前y左z上的roll角。




```bash
# 启动lio-sam

cd ~/LIO_SAM_ws
source install/setup.bash
ros2 launch lio_sam run.launch.py use_sim_time:=true
```

```bash
# 播放bag数据

cd ~/calibration_project/rslidar_driver_ws
source install/setup.bash

cd ~/jzxy_ws
source install/setup.bash

ros2 bag play /home/lr/LIO_SAM_ws/datasets/ros2bag/rosbag2_20260429_1052_50/ --clock
```

```bash
# 启动激光雷达驱动

cd ~/calibration_project/rslidar_driver_ws
source install/setup.bash
ros2 launch rslidar_sdk start.py
```

---

```bash
#检查topic信息，ROS 2 系统中检查 QoS：

ros2 topic info /lio_sam/points -v
```

---
```bash
# 编译lio-sam和robosense_liosam_bridge

cd ~/LIO_SAM_ws
colcon build --symlink-install --packages-select robosense_liosam_bridge lio_sam
source install/setup.bash
```

```bash
#启动robosense_liosam_bridge

cd ~/LIO_SAM_ws
source install/setup.bash
ros2 launch robosense_liosam_bridge bridge.launch.py
```

```bash
#启动lio-sam

cd ~/LIO_SAM_ws
source install/setup.bash
ros2 launch lio_sam run.launch.py
```


```bash
#启动jzxy_map

cd ~/jzxy_ws
source install/setup.bash
ros2 launch map_converter start.launch.xml
```


```bash
# 保存地图
cd ~/LIO_SAM_ws
source install/setup.bash
ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap "{resolution: 0.1, destination: '/Downloads/LIO_SAM_PCD'}"
```


---

运行过程中出现的问题：
map_converter功能包，gps的frame_id开始为gnss_link修改为odom，虽然lio-sam中不会查gps的frame_id，而是直接默认就是就是转化为lio-sam初始世界坐标系下的坐标值，加入gps-factor。但是这会影响rviz中的显示。

---

```bash
# gps里程计，lidar累计建图
source /home/lr/jzxy_ws/install/setup.bash
ros2 launch gps_odom_cloud_mapper gps_odom_cloud_mapper.launch.xml
```
![alt text](calibration_info.png)
