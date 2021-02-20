Factor graph is used to estimate global UAV pose by fusing multiple modular odometers such as VIO and GPS+IMU.

## Unifying Coordinate Systems
![camera uav transform](https://github.com/ZhiangChen/gps_vio/blob/master/doc/camera_uav_transform.png)  
We have two odometries, one from VIO and one from GPS+IMU (flight controller pose estimation). Given the external calibration **T_vio_uav**, a transform from VIO coordinates to UAV coordinates, we need to transfer the UAV's pose measured from VIO (in VIO coordinates) to UAV's coordinates,  
**P_uav_uav = T_vio_uav * P_vio_vio * T_uav_vio**

To rotate covariance matrix, https://robotics.stackexchange.com/questions/2556/how-to-rotate-covariance


## Factor graph

