
***

# Overview of the FastLIO2 SLAM Algorithm

FastLIO2 (Fast LiDAR-Inertial Odometry v2) is a **tightly-coupled LiDAR-IMU SLAM** system designed for high-speed and robust 3D motion tracking. It uses an **iterated Extended Kalman Filter (EKF)** to fuse raw LiDAR point clouds with IMU measurements in real time ([[FAST-LIO2: Fast Direct LiDAR-inertial Odometry | Jiarong Lin](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=FAST,package%20address%20many%20key%20issues)](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=FAST,package%20address%20many%20key%20issues)) ([[FAST-LIO2: Fast Direct LiDAR-inertial Odometry | Jiarong Lin](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)). Unlike traditional SLAM (e.g., LOAM) which separates feature extraction and odometry mapping, FastLIO2 performs **direct scan-to-map matching on raw LiDAR points** without explicit feature extraction. Key differences from traditional approaches include:

- **Direct LiDAR Odometry:** FastLIO2 avoids computing edge or planar features. Instead, it uses all raw LiDAR points for scan matching, improving accuracy and supporting various LiDAR types (spinning and solid-state) ([[FAST-LIO2: Fast Direct LiDAR-inertial Odometry | Jiarong Lin](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)). Traditional methods (like LOAM) extract a sparse set of features, potentially losing information.
- **Tightly-Coupled IMU Fusion:** IMU data is integrated at **every scan** (not just for initial guess) via an on-manifold EKF. This provides robust motion prediction and **motion distortion correction** for the point cloud. In contrast, loosely-coupled systems might use IMU only for initial pose guess or separate post-fusion.
- **Iterated Kalman Filter vs. Batch Optimization:** FastLIO2’s EKF is iterated each scan to refine the linearization (similar to iterative ICP). This achieves similar accuracy to batch nonlinear optimization but with the efficiency of a filter. Many SLAM systems use two-thread optimization or factor graphs (which can be slower); FastLIO2 maintains 100+ Hz update rates ([[FAST-LIO2: Fast Direct LiDAR-inertial Odometry | Jiarong Lin](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)).
- **Incremental Mapping with ikd-Tree:** The algorithm builds the map on-the-fly using an **incremental KD-tree** (ikd-Tree) data structure for fast nearest-neighbor search and dynamic updates ([[GitHub - hku-mars/FAST_LIO: A computationally efficient and robust LiDAR-inertial odometry (LIO) package](https://github.com/hku-mars/FAST_LIO#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)](https://github.com/hku-mars/FAST_LIO#:~:text=1.%20Incremental%20mapping%20using%20ikd,Support%20external%20IMU)). Traditional methods often rebuild a k-d tree each frame or use static voxel grids, which is less efficient for high-frequency LiDAR data.

**Workflow Summary:** FastLIO2 operates in a continuous loop synchronized with incoming sensor data:
1. **Data Synchronization:** It collects a group of IMU measurements and one LiDAR scan into a `MeasureGroup`. The IMU readings spanning the scan are buffered so that each LiDAR scan is paired with all IMU samples during that scan’s acquisition.
2. **IMU Preintegration & Deskew:** The IMU data is **pre-integrated** to predict the motion during the scan. This yields an initial pose estimate for the new scan and is used to **undistort (deskew) the point cloud**, correcting motion blur.
3. **Scan-to-Map Matching:** The undistorted scan is matched against the current map. For each point, the algorithm finds nearby map points (using the ikd-tree) and fits a local plane. The **point-to-plane distance** is treated as the measurement residual.
4. **Kalman Filter Update:** An iterated EKF uses those residuals to update the state (robot pose, velocity, IMU biases, etc.). This refines the pose estimate of the scan. The filter runs multiple inner iterations to ensure the solution converges.
5. **Map Update:** Newly acquired points are added to the map (with filtering to avoid adding redundant points). Old points outside the effective range/field of view can be removed to keep the map size bounded.
6. **Output:** The system publishes the estimated pose (as a ROS `nav_msgs/Odometry` and TF transform) and the processed point cloud of the scan. A path (trajectory) message is also built over time for visualization.

This tightly-coupled pipeline allows FastLIO2 to accurately track motion even in **fast, aggressive trajectories or in feature-sparse environments**, where pure LiDAR odometry might struggle ([[FAST-LIO2: Fast Direct LiDAR-inertial Odometry | Jiarong Lin](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=FAST,package%20address%20many%20key%20issues)](https://ziv-lin.github.io/project/proj_fastlio/#:~:text=FAST,package%20address%20many%20key%20issues)). Below, we break down each module of this pipeline in detail, with annotated C++ code excerpts from the FastLIO2 GitHub repository to illustrate their roles.
  

<br><br><br><br>
***

## IMU Preintegration and Point Cloud Undistortion

**IMU Preintegration** is the first step for each new LiDAR scan. The goal is to predict how the platform moved during the scan using high-rate IMU readings. This prediction serves two purposes: (1) provide an initial guess for the scan’s pose, and (2) correct the point cloud for motion distortion (since the LiDAR scans points over a finite time, not all at once).

In FastLIO2, IMU data is handled by the `ImuProcess` class (see `IMU_Processing.hpp`). When a LiDAR scan arrives, the system calls `ImuProcess::Process(meas, kf_state, feats_undistort)` with the grouped measurements:
```cpp
// After receiving a LiDAR scan and corresponding IMU measurements:
p_imu->Process(Measures, kf, feats_undistort);
state_point = kf.get_x(); 
pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
```
In the code above, `Measures` contains the current LiDAR `PointCloud` and a deque of IMU messages covering the scan’s time span. `kf` is the EKF state (of type `esekf<state_ikfom,...>`), and `feats_undistort` is an output point cloud pointer for the undistorted scan ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=p_imu,initialize%20the%20map%20kdtree)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=p_imu,initialize%20the%20map%20kdtree)). After `Process()`, the `kf` state is updated to `state_point` (an object holding the current estimated state), and `pos_lid` computes the LiDAR sensor’s world position by applying the IMU-LiDAR extrinsic offset (`offset_T_L_I`) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=p_imu,initialize%20the%20map%20kdtree)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=p_imu,initialize%20the%20map%20kdtree)).

Inside `ImuProcess::Process`, the algorithm does roughly:

- **Initial IMU Bias/Gravity Estimation:** On startup, if not initialized, it will call `IMU_init()` for a few frames to estimate initial gyro bias and align the gravity vector. This uses the first few IMU readings (assuming the device is stationary for a brief moment) to set the initial orientation (gravity direction) and biases.
- **State Propagation (Predict Step):** Using the IMU measurements, it **propagates the EKF state** from the last LiDAR frame time to the current frame’s time. This involves integrating the IMU angular velocities and accelerations. The integration is done on-manifold (using quaternions or rotation matrices) to update the orientation, and using trapezoidal or midpoint integration for velocity and position. IMU biases are accounted for in this step. The result is a predicted state `\hat{x}_{k}` at the current scan’s timestamp *before* seeing the LiDAR points.
- **Point Cloud Undistortion:** As the IMU is integrated, each incoming LiDAR point is **“deskewed”** to compensate for motion. FastLIO2’s LiDAR driver encodes each point’s time offset within the scan in the point’s `curvature` field (in milliseconds) ([[large drift when up and down the stairs · Issue #65 - GitHub](https://github.com/hku-mars/FAST_LIO/issues/65#:~:text=FAST_LIO%2Fsrc%2Fpreprocess,curvature)](https://github.com/hku-mars/FAST_LIO/issues/65#:~:text=FAST_LIO%2Fsrc%2Fpreprocess,curvature)). The algorithm sorts points by time and uses the IMU pose at each point’s timestamp to rectify it. Essentially, for a point at time `t` (relative to the scan start), it computes the relative pose between time `t` and the scan’s reference time (usually the beginning or end of the scan) and transforms the point to the reference pose. This removes motion blur. 

For example, if we treat the scan’s start as reference, a point at 50 ms after the start will be transformed by the IMU rotation/translation that occurred in that 50 ms interval. Pseudocode for deskewing one point might look like:

```cpp
double point_time = lidar_beg_time + point.curvature/1000.0; // curvature in ms
// Integrate IMU from lidar_beg_time to point_time to get delta rotation and translation:
Eigen::Quaterniond R_delta = integrateGyro(lidar_beg_time, point_time);
Eigen::Vector3d   T_delta = integrateAccel(lidar_beg_time, point_time, R_delta);
// Transform point from LiDAR frame at point_time to LiDAR frame at scan start:
Eigen::Vector3d p_local(point.x, point.y, point.z);
Eigen::Vector3d p_un = R_delta.inverse() * p_local - R_delta.inverse() * T_delta;
```

*(The actual code uses the EKF state directly to transform points in one pass.)*

After processing, `feats_undistort` holds the **undistorted LiDAR cloud** in the *LiDAR’s own frame* at the reference time (e.g., end of scan). The IMU propagation also updates the filter state mean and covariance, which serve as a prior for the subsequent scan matching.

**Tip – Debugging IMU Integration:** It’s helpful to verify the IMU propagation alone first. For example, if the device is static, check that the integrated orientation settles such that the gravity (acceleration) is along -Z axis of the world frame. You can print the initial roll/pitch or acceleration bias estimates after `IMU_init` to ensure they make sense. If the IMU has significant bias, you should see the filter estimating non-zero biases over the first few frames. You can also publish the IMU-only orientation as a ROS `sensor_msgs/Imu` or TF to visualize that the orientation tracks movement correctly before even using the LiDAR data.

***

## LiDAR Scan Matching (Scan-to-Map Alignment)

Once the new scan is undistorted and we have an initial pose estimate, FastLIO2 performs **scan-to-map matching**. The “map” here is a collection of past points (stored in a KD-tree) representing the environment. Instead of full ICP (Iterative Closest Point), FastLIO2 uses a **point-to-plane distance** metric: each point in the new scan is matched to a locally planar patch of map points, and the distance from the point to that plane is used as a measurement.

**Map Representation:** FastLIO2 uses an **ikd-Tree** (incremental k-d tree) to store map points. This data structure allows fast nearest-neighbor queries and dynamic insertion/removal of points. The map is typically maintained as a **local map** around the robot (points outside a certain range or FOV are removed for efficiency). Before matching, the map may be segmented to only keep points within the LiDAR’s field of view (FOV) plus some margin ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%28feats_undistort,5%29%20%7B%20ikdtree.set_downsample_param%28filter_size_map_min)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%28feats_undistort,5%29%20%7B%20ikdtree.set_downsample_param%28filter_size_map_min)). This prevents unnecessary searching in distant areas that the sensor can’t observe.

**Downsampling:** The incoming scan is filtered to reduce computation. FastLIO2 applies a voxel grid filter (`pcl::VoxelGrid`) on the undistorted cloud to produce `feats_down_body` – a downsampled set of points (e.g., voxel size ~0.5 m) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=first_lidar_time%29%20,points%5Bi)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=first_lidar_time%29%20,points%5Bi)). This limits the number of points to match while preserving the overall structure.

Now, for each downsampled point, the algorithm finds its neighbors in the map and fits a plane. Here’s an annotated snippet from the FastLIO2 source (function `h_share_model`) showing this process:

```cpp
for (int i = 0; i < feats_down_size; ++i) {
    PointType &point_body = feats_down_body->points[i];
    PointType &point_world = feats_down_world->points[i];
    // Transform this point to world frame using current state estimate 's'
    V3D p_body(point_body.x, point_body.y, point_body.z);
    V3D p_global = s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos;
    point_world.x = p_global(0);
    point_world.y = p_global(1);
    point_world.z = p_global(2);
    // Nearest neighbor search in map for this world point:
    std::vector<PointType> &points_near = Nearest_Points[i];
    std::vector<float> pointSearchSqDis;
    ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
    // Check if enough close neighbors were found and within distance threshold:
    bool feasible = (points_near.size() >= NUM_MATCH_POINTS && 
                     pointSearchSqDis.back() < 5.0);
    if (!feasible) {
        point_selected_surf[i] = false;
        continue; // not enough close points or too far -> skip
    }
    // Fit a plane to the nearest points:
    VF(4) pabcd; // plane parameters ax+by+cz+d=0
    if (esti_plane(pabcd, points_near, 0.1f)) { 
        // Compute point-to-plane distance (pd2):
        float pd2 = pabcd(0)*point_world.x + pabcd(1)*point_world.y 
                  + pabcd(2)*point_world.z + pabcd(3);
        // Check if this point is close enough to the plane (relative to distance):
        float s = 1 - 0.9f * fabs(pd2) / sqrt(p_body.norm());
        if (s > 0.9f) {
            // Accept this point as a planar correspondence
            point_selected_surf[i] = true;
            // Store the plane normal (abc) and the residual (pd2):
            normvec->points[i].x = pabcd(0);
            normvec->points[i].y = pabcd(1);
            normvec->points[i].z = pabcd(2);
            normvec->points[i].intensity = pd2; // using intensity to store distance
            res_last[i] = fabs(pd2);
        }
    }
}
```
**Code explanation:**

- Each downsampled point (in **body frame** coordinates) is first transformed to the **world frame** (`point_world`) using the current state estimate `s` (which includes the rotation `s.rot` and position `s.pos` of the IMU, and the extrinsic transform of the LiDAR `s.offset_R_L_I`, `s.offset_T_L_I`). This gives the point’s predicted position in the map ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=0%3B%20i%20,ikdtree.Nearest_Search%28point_world)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=0%3B%20i%20,ikdtree.Nearest_Search%28point_world)).
- A **nearest neighbor search** finds the `NUM_MATCH_POINTS` closest map points around this transformed point using the ikd-tree ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%3D%20point_body,NUM_MATCH_POINTS%20%3F%20false)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%3D%20point_body,NUM_MATCH_POINTS%20%3F%20false)). Typically `NUM_MATCH_POINTS=5` or 5-10 neighbors.
- If there are not enough neighbors or the furthest neighbor is beyond a distance threshold (here  $\sqrt{pointSearchSqDis.back()} > \sqrt{5} \approx 2.24$ meters), the point is skipped as it likely doesn’t lie on a well-defined local surface ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%26points_near%20%3D%20Nearest_Points,i%5D%20%3D%20false)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%26points_near%20%3D%20Nearest_Points,i%5D%20%3D%20false)).
- If neighbors are found, a plane is fitted through them (`esti_plane` function). This usually does a least-squares plane fit or uses the eigenvector of the covariance of neighbors (the code likely checks the smallest eigenvalue ratio against 0.1f as threshold, indicating a planar surface).
- The point-to-plane distance `pd2` is computed by plugging the point’s coordinates into the plane equation ax+by+cz+d=0 ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%28%21point_selected_surf,effct_feat_num)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=%28%21point_selected_surf,effct_feat_num)). 
- They apply an additional check `s > 0.9` which essentially ensures the residual is small relative to the distance of the point from the sensor: `s = 1 - 0.9 * |pd2| / dist_point`. If this point is very far or the residual is not small, it might be an outlier. If `s > 0.9`, the point is considered an **effective planar feature** ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_world.x%20%2B%20pabcd%281%29%20,ekfom_data.valid)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_world.x%20%2B%20pabcd%281%29%20,ekfom_data.valid)).
- For accepted points, the plane normal `(a,b,c)` and the residual `pd2` are stored. The code uses `normvec->points[i]` to store the normal and encodes the distance in the `intensity` field for convenience ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_world.x%20%2B%20pabcd%281%29%20,ekfom_data.valid)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_world.x%20%2B%20pabcd%281%29%20,ekfom_data.valid)). `laserCloudOri->points` stores the original (body-frame) coordinates of these selected points for use in the filter update.

After this loop, we have a set of “correspondences”: each selected point has an associated plane (represented by the normal and distance). The total number of effective points is `effct_feat_num`. If this is below a minimum (say none found), the measurement update will be considered invalid (the code flags `ekfom_data.valid=false` and warns “No Effective Points!”) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=normvec,Computation%20of%20Measuremnt%20Jacobian)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=normvec,Computation%20of%20Measuremnt%20Jacobian)).

**Debugging Scan Matching:** You can visualize the selected correspondences by publishing them as a separate point cloud. FastLIO2 has a (commented-out) publisher for “effected” points (look for a topic like `/cloud_effected`). Enabling that and viewing in RViz can show which points are being used for constraints – they should lie on nice surfaces. If you see very few or no points in this topic, the scan matching might be failing (perhaps the initial IMU guess is too poor or the environment lacks planar features at that moment). You can also print `effct_feat_num` and the average residual `res_mean_last` ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=normvec,Computation%20of%20Measuremnt%20Jacobian)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=normvec,Computation%20of%20Measuremnt%20Jacobian)) to monitor convergence. In a well-converged state, residuals should be small (few centimeters or less, depending on noise).

***

## Kalman Filter Update for State Estimation

With the IMU prediction (prior) and LiDAR correspondences (measurements), FastLIO2 performs a **Kalman Filter update** to estimate the new pose (and other state components). The state vector in FastLIO2’s EKF (`state_ikfom`) typically includes: 
- IMU orientation (as a rotation matrix or quaternion) 
- IMU position 
- IMU velocity 
- IMU biases (gyro and accel biases) 
- (Optionally) LiDAR-IMU extrinsic parameters if being calibrated (3 for rotation, 3 for translation).

Not all state components are directly observed by LiDAR – for example, velocity and biases are not measured by the LiDAR scan directly – but they are included for the IMU dynamics. The filter uses an **error-state formulation on manifolds**, meaning rotations are updated with small-angle error vectors to avoid singularities, and the covariance evolves accordingly.

FastLIO2 uses a custom EKF library (IKFoM) to handle on-manifold math. The measurement model is implemented in the `h_share_model` function (shown above). When the EKF update is called, it internally computes the measurement Jacobian **H** and innovation **r** using the data prepared in `laserCloudOri` and `normvec`. Let’s see how the measurement matrix is constructed for each point-plane correspondence:

```cpp
// Inside h_share_model, after selecting planar correspondences:
ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12);
ekfom_data.h.resize(effct_feat_num);
for (int j = 0; j < effct_feat_num; ++j) {
    // Get the j-th corresponding point and plane normal
    const PointType &laser_p = laserCloudOri->points[j];   // point in body frame
    const PointType &norm_p  = corr_normvect->points[j];   // plane normal (abc) and pd2 in intensity
    Eigen::Vector3d point_be(laser_p.x, laser_p.y, laser_p.z);
    Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);
    // Useful intermediate calculations for Jacobian:
    Eigen::Vector3d point_imu = state_point.offset_R_L_I * point_be + state_point.offset_T_L_I;
    // point_imu: point coordinates in IMU frame
    Eigen::Vector3d norm_imu = state_point.rot.conjugate() * norm_vec;
    // norm_imu: plane normal in IMU frame (rotate world normal into IMU)
    // Skew-symmetric of point in IMU frame:
    Eigen::Matrix3d point_cross = skewSymmetric(point_imu);
    // Skew-symmetric of point in LiDAR frame:
    Eigen::Matrix3d point_be_cross = skewSymmetric(point_be);
    // Compute Jacobian blocks:
    Eigen::Vector3d Hj_pos   = norm_vec;                        // ∂res/∂(IMU position)
    Eigen::Vector3d Hj_rot   = point_cross * norm_imu;          // ∂res/∂(IMU orientation error)
    Eigen::Vector3d Hj_extRot, Hj_extTrans;
    if (extrinsic_est_en) {
        Hj_extRot   = point_be_cross * (state_point.offset_R_L_I.conjugate() * norm_imu);
        Hj_extTrans = norm_imu;
    } else {
        Hj_extRot   = Eigen::Vector3d::Zero();
        Hj_extTrans = Eigen::Vector3d::Zero();
    }
    // Fill the Jacobian row (assuming state ordering: pos(0:2), rot(3:5), extRot(6:8), extTrans(9:11)...):
    ekfom_data.h_x.block<1,12>(j,0) << 
         Hj_pos.x(), Hj_pos.y(), Hj_pos.z(),
         Hj_rot.x(), Hj_rot.y(), Hj_rot.z(),
         Hj_extRot.x(), Hj_extRot.y(), Hj_extRot.z(),
         Hj_extTrans.x(), Hj_extTrans.y(), Hj_extTrans.z();
    // Measurement value = - distance (we want residual = 0 at plane):
    ekfom_data.h(j) = - norm_p.intensity;
}
```

In simpler terms, for each point-plane correspondence, the measurement is the signed distance of the point to the plane (we want this to be zero after correction). The Jacobian of this distance w.r.t. the state is computed. If we ignore extrinsic calibration for simplicity, the Jacobian has:
- ∂(distance) / ∂(position) = plane normal (n) – moving the IMU position along the normal direction changes the distance.
- ∂(distance) / ∂(orientation) = nᵀ * (ΔR * (p_Lidar in IMU frame)), which results in a cross product term (the code uses `point_cross * norm_imu` to compute this) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=for%20,z%2C%20VEC_FROM_ARRAY%28A%29%2C%20VEC_FROM_ARRAY%28B%29%2C%20VEC_FROM_ARRAY%28C%29%3B)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=for%20,z%2C%20VEC_FROM_ARRAY%28A%29%2C%20VEC_FROM_ARRAY%28B%29%2C%20VEC_FROM_ARRAY%28C%29%3B)).
- ∂(distance) / ∂(velocity, biases) = 0 (LiDAR measurement doesn’t directly constrain velocity or IMU biases at that instant).
- If extrinsic parameters are included in the state, their Jacobians (`Hj_extRot`, `Hj_extTrans`) are also computed: the effect of a slight rotation or translation in the LiDAR-IMU calibration on the distance. These appear as additional columns in **H** ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_crossmat%3B%20point_crossmat,norm_p.intensity%3B)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=point_crossmat%3B%20point_crossmat,norm_p.intensity%3B)).

After constructing the measurement matrix **H** and residual vector **r** (`ekfom_data.h`), the EKF performs the **Kalman gain computation and state update**. FastLIO2 calls a modified iterated Kalman update function:
```cpp
kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
state_point = kf.get_x();
```
Here `LASER_POINT_COV` is the measurement noise variance for each point (set to a small value, e.g., 0.001, since LiDAR points are very accurate) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=estimation%20,)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=estimation%20,)). The filter will iteratively linearize and solve for the state correction that best aligns the points to the planes (minimizing the residuals). Typically, it runs a fixed number of iterations (e.g., 2–4 iterations as set by `max_iteration` parameter ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=nh.param%28,time_diff_lidar_to_imu%2C%200.0)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=nh.param%28,time_diff_lidar_to_imu%2C%200.0))) or until the state update is small. The result is the updated `state_point` which contains the refined pose, velocity, biases, etc.

**Output Pose:** The updated state is then used to compute the **pose of the LiDAR/vehicle**. In the snippet above, `pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I` was calculated. This `pos_lid` along with `state_point.rot * state_point.offset_R_L_I` (the LiDAR orientation in world) gives the full transform of the LiDAR sensor. FastLIO2 then publishes this as a ROS odometry message and TF transform. For example, it uses `publish_odometry()` and a TF broadcaster to send the transform with frame `"camera_init"` (world frame) to `"body"` (sensor frame) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=q,static%20int)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=q,static%20int)). It also appends the pose to a `nav_msgs/Path` message for trajectory visualization ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=q,path.poses.push_back%28msg_body_pose)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=q,path.poses.push_back%28msg_body_pose)).

**Covariance Update:** The EKF also updates the state covariance. This is important for sensor fusion (though FastLIO2 in its basic form doesn’t fuse other sensors besides IMU/LiDAR, the covariance is still used internally for weighting the information). The iterated EKF ensures the linearization point is consistent with the updated state, improving accuracy in case of strong non-linearities (e.g., big rotation changes).

**Debugging the Filter Update:** If you suspect issues in the filter, you can:
- Monitor how many iterations the filter is using (the code likely outputs or could output if it reached max iterations or converged early). If it’s always hitting the max iterations, the initial guess might be poor or noise is high.
- Print state components (position, orientation, velocity, biases) before and after update to see if they jump dramatically. Large jumps might indicate unstable correspondences or an incorrect measurement model.
- Check the innovation residuals `total_residual` and `res_mean_last` ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=laserCloudOri,Computation%20of%20Measuremnt%20Jacobian)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=laserCloudOri,Computation%20of%20Measuremnt%20Jacobian)). They should decrease after each iteration. FastLIO2 logs these values; a consistently high residual means many points aren’t fitting well – possibly mis-associations or moving objects in scan.

***

## Map Update (Integration of New Points)

After estimating the pose for the new scan, FastLIO2 **updates the map** with the current LiDAR points. The map update is done carefully to maintain efficiency and avoid drift:

- **Transform Points to World:** The downsampled points (feats_down_body) are transformed to world frame using the *final* pose estimate. In code, this is similar to what was done for matching but now using the converged state. For example, the function `pointBodyToWorld()` applies `state_point` transform to each point ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=pointBodyToWorld%28PointType%20const%20,intensity)](https://[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=match%20at%20L193%20pointBodyToWorld%28%26%28feats_down_body,true%3B%20BoxPointType%20Box_of_Point%3B%20PointType%20downsample_result)/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=pointBodyToWorld%28PointType%20const%20,intensity)) ([github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=match%20at%20L193%20pointBodyToWorld%28%26%28feats_down_body,true%3B%20BoxPointType%20Box_of_Point%3B%20PointType%20downsample_result)).
- **Downsample Map Integration:** FastLIO2 avoids adding points that are too close to existing map points. It uses a **voxel grid criterion**: essentially, it divides space into cubes of size `filter_size_map_min` (e.g., 0.5m). For each new point, it checks the nearest map point(s) in its neighborhood:
  - It finds the center of the voxel cell (`mid_point`) that the new point falls into.
  - It looks at the nearest map points (from the earlier search results `Nearest_Points[i]` during matching) to decide if this voxel already has a representative point.
  - If the nearest map point is within the same voxel (distance less than half voxel size in x/y/z) and is closer to the voxel center than the new point, then the new point is redundant and **not added** ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=floor%28feats_down_world,points%5Bi%5D%29%3B%20%7D%20else)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=floor%28feats_down_world,points%5Bi%5D%29%3B%20%7D%20else)). If the new point is better centered in an empty voxel, it will be added.
- **Add Points to ikd-Tree:** The selected new points (stored in a list like `PointToAdd`) are inserted into the ikd-tree map. The ikd-tree handles rebalancing and making them available for the next frame’s search. This incremental insertion is much faster than rebuilding the tree from scratch.
- **Remove Old Points:** If using a **sliding map**, points that have left the sensor’s range or FOV are removed. FastLIO2 does this by maintaining a bounding box around the current position (e.g., a cube of side length `cube_len`) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=kdtree_delete_time%20%3D%200,0%3B)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=kdtree_delete_time%20%3D%200,0%3B)). When the sensor moves such that points fall outside a range (e.g.,  **Det_range** ~ 300m or outside FOV), those points are deleted via `ikdtree.Delete_Point_Boxes()` (you can see calls to delete in the code) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=mov_dist%3B%20cub_needrm.push_back%28tmp_boxpoints%29%3B%20,process%28msg%2C%20ptr)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=mov_dist%3B%20cub_needrm.push_back%28tmp_boxpoints%29%3B%20,process%28msg%2C%20ptr)). This keeps the map focused and also limits memory usage over long runs.

Here is a simplified snippet demonstrating how map integration might work (not exact code, but conceptually):

```cpp
PointVector pointsToAdd;
for (int i = 0; i < feats_down_size; ++i) {
    PointType Pw = feats_down_world->points[i];
    if (!flg_EKF_inited) {
        // If filter not yet stable, add all initial points
        pointsToAdd.push_back(Pw);
        continue;
    }
    auto &neighbors = Nearest_Points[i];
    bool need_add = true;
    // Compute voxel grid cell center for Pw
    PointType cell_center;
    cell_center.x = floor(Pw.x / filter_size_map) * filter_size_map + 0.5*filter_size_map;
    cell_center.y = floor(Pw.y / filter_size_map) * filter_size_map + 0.5*filter_size_map;
    cell_center.z = floor(Pw.z / filter_size_map) * filter_size_map + 0.5*filter_size_map;
    float dist_cell = calc_dist(Pw, cell_center);
    // Check if any neighbor is closer to the cell center than Pw
    for (auto &p_existing : neighbors) {
        if (calc_dist(p_existing, cell_center) < dist_cell) {
            need_add = false;
            break;
        }
    }
    if (need_add) {
        pointsToAdd.push_back(Pw);
    }
}
// Add selected points to map:
ikdTree.Add_Points(pointsToAdd);
```

The above logic ensures the map remains a fairly uniform sampling of the environment. Over time, as the sensor moves, it will keep adding new regions and removing far-away regions, effectively performing mapping.

Finally, after updating the map, the cycle repeats for the next scan. FastLIO2 achieves a high throughput by overlapping some of these steps (IMU reading is continuous, and the system likely uses multi-threading for the LiDAR preprocessing vs. scan matching).

**Visualization of Map and Trajectory:** The algorithm publishes topics that you can use in ROS RViz for visualization:
- `cloud_registered` (usually the transformed full point cloud of the current scan in world frame) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=t_update_end%20%3D%20omp_get_wtime%28%29%3B%20%2F,pubLaserCloudFull_body%29%3B)](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=t_update_end%20%3D%20omp_get_wtime%28%29%3B%20%2F,pubLaserCloudFull_body%29%3B)). This lets you see the accumulated points in the world as the robot moves. In RViz, you can set this topic to a point cloud display; over time it will look like a 3D map of the environment (since each scan is published in the world frame, earlier scans will persist in RViz if you don't clear them).
- `odom` or `path` topic: The pose is published as an Odometry message (`pubOdomAftMapped`) and the path as a `nav_msgs/Path` (`pubPath`) ([[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=estimation%20,)](https://[github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=t_update_end%20%3D%20omp_get_wtime%28%29%3B%20%2F,pubLaserCloudFull_body%29%3B)/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=estimation%20,)) ([github.com](https://github.com/hku-mars/FAST_LIO/raw/refs/heads/main/src/laserMapping.cpp#:~:text=t_update_end%20%3D%20omp_get_wtime%28%29%3B%20%2F,pubLaserCloudFull_body%29%3B)). Add these to RViz to see the trajectory (Path can be shown as a line strip).
- Optionally, if you modify the code to publish the local map or all map points (e.g., via a service or by periodically publishing `ikdTree.PCL_Storage`), you could visualize the map. But since `cloud_registered` essentially accumulates scans, it already gives a good view of the mapped environment.

For debugging, you might also publish the *undistorted scan before alignment* vs. *after alignment* to see the effect of the EKF correction. Because FastLIO2’s odometry is very precise, visually the scans will already line up well if the filter is working.

