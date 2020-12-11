The external calibration for T265 is to find the estimates of the transform between the T265 and Pixhawk FCU.

## Estimation Method
Before introducing how to estimate the transform between camera and UAV. Let us first define some math notations for conciseness. 

**p_cc**: camera position in camera coordinates.  
**T_rc**: transform from camera coordinates to UAV coordinates. (UAV coordinates align with FUC coordinates)  
**p_rc**: camera position in UAV coordinates.  
**p_rr**: UAV position in UAV coordinates.  
  
We can get the camera pose in UAV coordinates,  

Eq.(1): **p_rc = T_rc*p_cc**.  

**T_rc** is the transform to be estimated. If we have a bunch of **{p_cc(t)}** and **{p_rc(t)}**, **T_rc** can be estimated in the above linear system. However, **{p_rc(t)}** is unknown. To solve the problem, we assume the UAV only translates during calibration. Since the camera is fixed on UAV, so the relative position between **p_rr** and **p_rc** is a constant (when no rotation movement is involved). 

Eq.(2): **p_rc - p_rr = p_const**  
or  
Eq.(3): **Delta(p_rc) = Delta(p_rr)**

We substitute Eq(3) to Eq(1)  

Eq.(4): **Delta(p_rr) = Delta(p_rc) = T_rc*Delta(p_cc)**.  

Since **Delta(p_rr)** and **Delta(p_cc)** can be separately sampled from FCU odometry and VIO odometry, we can estimate **T_rc** in the linear system. **T_rc** can be estimated from linear regression from a bunch of **Delta(p_rr)** and **Delta(p_cc)** pairs. However, in practice, there may be large noises in  **p_rr(t)** and **p_cc(t)** due to the inaccurate estimation of FCU and VIO. RANSAC has been commonly used for such scenarios with large noises in data. Here, an [M-estimator or Robust Error Model](https://gtsam.org/2019/09/20/robust-noise-model.html) is used to reduce the effect of outliers.

## Sampling Strategy
We introduce one sampling strategy to provide more accurate and less noisy data of **{Delta(p_rr)_i}** and **{Delta(p_cc)_i}**. Since VIO has a good pose estimation locally, **Delta(p_cc)** should be accurate and reliable. Thus, we sample position points from their odometry and then obtain **{Delta(p_rr)_i}** and **{Delta(p_cc)_i}** from the differences of successive points.  

## Future Work
The above estimation method requires the movement to be translational. Here is an idea of expanding the calibration to any type of movement. Let us denote **P_rr** as UAV pose in UAV coordinates, **P_rr = [R_rr | p_rr]**. Then the UAV rotation transform is **R = [R_rr | 0]** in **SE(3)**. When the rotation is considered, Eq.(2) and Eq.(3) can be extended to any type of movement,

Eq.(5): **inv(R) * p_rc - p_rr = p_const**  
Eq.(6): **p_rc(t1) - p_rc(t2) = R(t1) * p_rr(t1) - R(t2) * p_rr(t2)**  

And the corresponding equation of Eq.(4) becomes 

Eq.(7): **R(t1) * p_rr(t1) - R(t2) * p_rr(t2) = T_rc*Delta(p_cc)**

## Appendix
#### PX4 and Realsense T265 coordinate systems

[PX4 coordinate system](https://dev.px4.io/v1.9.0/en/ros/external_position_estimation.html#ros_reference_frames)  
ENU(X East, Y North, and Z Up) has been used here.

[Realsense T265 coordinate system](https://github.com/IntelRealSense/librealsense/blob/master/doc/t265.md)  
![realsense t265 external calibration](https://github.com/ZhiangChen/gps_vio/blob/master/doc/T265_sensor_extrinsics.png)
