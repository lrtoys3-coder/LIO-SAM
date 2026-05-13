可以顺利使用lio-sam进行建图，主要修改：
1. 将gps定位点修改至lidar坐标原点（之前为后轴中心，补偿杆臂）
2. 将imutopic修改为imu_correct,之前使用的/sensing/imu/tamagawa/imu_raw为6轴imu只有加速度和角速度，缺少姿态信息，imu_correct的加速度和角速度信息为/sensing/gnss/jzxyuartrawimu获取，，姿态信息由/sensing/gnss/jzxyuartinspva中的姿态信息获取，需要经过坐标变换得到（jzxyuartrawimu和jzxyuartinspva为x右y前z上，imu_correct坐标系为x前y左z上）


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
