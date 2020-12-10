The external calibration for T265 is to find the estimates of the transform between the T265 and Pixhawk FCU.

## Estimation Method
Before introducing how to estimate the transform between camera and UAV. Let us first define some math notations for conciseness. 

**P_cc**: camera position in camera coordinates.  
**T_rc**: transform from camera coordinates to UAV coordinates. (UAV coordinates align with FUC coordinates)  
**P_rc**: camera position in UAV coordinates.  
**P_rr**: UAV position in UAV coordinates.  
  
We can get the camera pose in UAV coordinates,  

Eq(1): **P_rc = T_rc*P_cc**.  

**T_rc** is the transform to be estimated. If we have a bunch of **{P_cc(t)}** and **{P_rc(t)}**, **T_rc** can be estimated in the above linear system. However, **{P_rc(t)}** is unknown. To solve the problem, we assume the UAV only translates during calibration. Since the camera is fixed on UAV, so the relative position between **P_rr** and **P_rc** is a constant (when no rotation movement is involved). 

**P_rc - P_rr = P_const**  
or  
Eq(2): **Delta(P_rc) = Delta(P_rr)**

We substitute Eq(2) to Eq(1)  

Eq(3):  **Delta(P_rr) = Delta(P_rc) = T_rc*Delta(P_cc)**.  

Since **Delta(P_rr)** and **Delta(P_cc)** can be separately sampled from FCU odometry and VIO odometry, we can estimate **T_rc** in the linear system. **T_rc** can be estimated from linear regression from a bunch of **Delta(P_rr)** and **Delta(P_cc)** pairs. However, in practice, there may be large noises in  **P_rr(t)** and **P_cc(t)** due to the inaccurate estimation of FCU and VIO. RANSAC has been commonly used for such scenarios with large noises in data. Here, an [M-estimator or Robust Error Model](https://gtsam.org/2019/09/20/robust-noise-model.html) is used to reduce the effect of outliers.

## Sampling Strategy
We introduce one sampling strategy to provide more accurate and less noisy data of **{Delta(P_rr)_i}** and **{Delta(P_cc)_i}**. Since VIO has a good pose estimation locally, **Delta(P_cc)** should be accurate and reliable. Thus, we sample position points from their odometry and then obtain **{Delta(P_rr)_i}** and **{Delta(P_cc)_i}** from the differences of successive points.  

## Appendix
#### PX4 and Realsense T265 coordinate systems

[PX4 coordinate system](https://dev.px4.io/v1.9.0/en/ros/external_position_estimation.html#ros_reference_frames)  
ENU(X East, Y North, and Z Up) has been used here.

[Realsense T265 coordinate system](https://github.com/IntelRealSense/librealsense/blob/master/doc/t265.md)  
![realsense t265 external calibration](https://github.com/ZhiangChen/gps_vio/blob/master/doc/T265_sensor_extrinsics.png)
