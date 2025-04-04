Below is a detailed, **function-by-function** breakdown of `preprocess.cpp`. This file is responsible for **preprocessing LiDAR point clouds** before feeding them into the rest of the FastLIO2 pipeline, including:

- Filtering raw points
- Dividing them by scan line
- Handling different LiDAR types (e.g., Livox, Ouster, Velodyne)
- Optionally extracting “feature” points for edges and planar surfaces.

---

## 1. **Constructor & Destructor**

```cpp
Preprocess::Preprocess()
  : feature_enabled(0), lidar_type(AVIA), blind(0.01), point_filter_num(1)
{
  // Initialization of various thresholds and default parameters
  inf_bound = 10;
  N_SCANS   = 6;
  SCAN_RATE = 10;
  group_size = 8;
  disA = 0.01;
  disA = 0.1; // B? todo
  p2l_ratio = 225;
  limit_maxmid = 6.25;
  limit_midmin = 6.25;
  limit_maxmin = 3.24;
  jump_up_limit = 170.0;
  jump_down_limit = 8.0;
  cos160 = 160.0;
  edgea = 2;
  edgeb = 0.1;
  smallp_intersect = 172.5;
  smallp_ratio = 1.2;
  given_offset_time = false;

  jump_up_limit = cos(jump_up_limit/180*M_PI);
  jump_down_limit = cos(jump_down_limit/180*M_PI);
  cos160 = cos(cos160/180*M_PI);
  smallp_intersect = cos(smallp_intersect/180*M_PI);
}

Preprocess::~Preprocess() {}
```

- **Purpose**: 
  - Initializes configuration parameters for feature extraction, thresholds, LiDAR type, scan count, etc.
  - `blind`: distance below which points are ignored (near-range blind zone).
  - `point_filter_num`: factor to sub-sample incoming points (e.g., keep every nth point).
  - `feature_enabled`: controls whether to run feature extraction or just downsampling.
  - For angles and thresholds like `jump_up_limit`, the code converts degrees to radians using `cos(...)` for direct comparisons with dot products.

- **Key Variables**:
  - `N_SCANS`: number of scan lines (rings) your LiDAR data is grouped into. For example, Livox can have 6 lines in some modes, Ouster 64 has 64 lines, etc.
  - `SCAN_RATE`: LiDAR rotation frequency (10 Hz, 20 Hz, etc.).
  - `disA`, `disB`, `p2l_ratio`: used internally in planar segment detection (`plane_judge`).
  - `limit_*`: thresholds that help classify local geometry (planes vs. edges).
  - `jump_up_limit`, `jump_down_limit`: used in edge detection (the dot product/cosine threshold for “jump edges”).
  - `cos160`, `smallp_intersect`, etc.: more geometry thresholds.

---

## 2. **`Preprocess::set(...)`**

```cpp
void Preprocess::set(bool feat_en, int lid_type, double bld, int pfilt_num)
{
  feature_enabled = feat_en;
  lidar_type = lid_type;
  blind = bld;
  point_filter_num = pfilt_num;
}
```

- **Purpose**: Allows configuration of the preprocessing parameters at runtime.
- **Parameters**:
  - `feat_en`: whether feature extraction is enabled (`true`) or not (`false`).
  - `lid_type`: enumerated LiDAR type (e.g., AVIA=Livox, OUST64, VELO16, RS128).
  - `bld`: sets the `blind` distance threshold.
  - `pfilt_num`: sub-sampling rate for points (e.g., keep every nth point).
- **Effect**: updates class member variables accordingly.

---

## 3. **`Preprocess::process(...)`** — **Livox CustomMsg** Version

```cpp
void Preprocess::process(const livox_ros_driver::CustomMsg::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  avia_handler(msg);
  *pcl_out = pl_surf; // Output downsampled or feature-extracted point cloud
}
```

- **Purpose**: Entry point for processing **Livox** LiDAR data, which is given as a `CustomMsg`.
- **Workflow**:
  1. Calls `avia_handler(msg)` to parse and handle the Livox custom message.
  2. Copies the results (stored in `pl_surf`) to the output point cloud `pcl_out`.

---

## 4. **`Preprocess::process(...)`** — **PointCloud2** Version

```cpp
void Preprocess::process(const sensor_msgs::PointCloud2::ConstPtr &msg, PointCloudXYZI::Ptr &pcl_out)
{
  switch (lidar_type)
  {
  case OUST64:
    oust64_handler(msg);
    break;

  case VELO16:
    velodyne_handler(msg);
    break;

  case RS128:
    rs_handler(msg);
    break;

  default:
    printf("Error LiDAR Type");
    break;
  }
  *pcl_out = pl_surf;
}
```

- **Purpose**: Overloaded function for **other LiDAR types** that publish standard `sensor_msgs::PointCloud2`.
- **Workflow**:
  - Uses a `switch` based on `lidar_type` to pick the correct handler:  
    - `oust64_handler` → Ouster 64  
    - `velodyne_handler` → Velodyne 16  
    - `rs_handler` → RoboSense 128, etc.
  - Fills `pl_surf` and returns it in `pcl_out`.

---

## 5. **`Preprocess::avia_handler(...)`**

```cpp
void Preprocess::avia_handler(const livox_ros_driver::CustomMsg::ConstPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  ...
}
```

- **Purpose**: Processes **Livox Avia** data (from `livox_ros_driver::CustomMsg`).
- **Key Steps**:
  1. **Clear buffers**: `pl_surf`, `pl_corn`, `pl_full`, and `pl_buff[i]` for each scan line.
  2. **Reserve space** for incoming points. 
  3. **Check `feature_enabled`**:
     - If `true`:  
       - Splits points by scan line (`msg->points[i].line` < `N_SCANS`), skipping invalid tags (`0x30`).  
       - Saves them in `pl_buff[line_index]`.  
       - After grouping, calls `give_feature(...)` for each scan line to detect planar or edge features, storing results in `pl_surf` and `pl_corn`.  
     - If `false`:  
       - Simply downsample points based on `point_filter_num` and ignore points within `blind` distance.  
       - Saves the filtered points in `pl_surf`.

- **Important**: Notice how `curvature` is used to store **timestamp** for each LiDAR point in seconds or milliseconds (`offset_time / 1e6`).

---

## 6. **`Preprocess::oust64_handler(...)`**

```cpp
void Preprocess::oust64_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  ...
}
```

- **Purpose**: Parses and processes **Ouster OS1/OS2** data (with 64 rings).
- **Flow**:
  1. Convert from `sensor_msgs::PointCloud2` to an internal PCL type `pcl::PointCloud<ouster_ros::Point>`.
  2. If `feature_enabled`:
     - Allocate `pl_buff[i]` for each ring (`N_SCANS`).
     - For each point, compute range. If greater than `blind`, add to the ring buffer `pl_buff[ring_index]`.
     - For each ring, fill an array `types` with distances between consecutive points (`types[i].dista`) and range from origin (`types[i].range`), then call `give_feature(...)`.
  3. If not feature extraction:
     - Downsample by `point_filter_num` and ignore near-range points.
     - Store the final set in `pl_surf`.

---

## 7. **`Preprocess::velodyne_handler(...)`**

```cpp
void Preprocess::velodyne_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  ...
}
```

- **Purpose**: Handles **Velodyne** LiDAR data, particularly VLP-16 (16 beams).
- **Flow**:
  1. Convert `sensor_msgs::PointCloud2` to `pcl::PointCloud<velodyne_ros::Point>`.
  2. Determine if the cloud has **actual timestamp offsets** in each point (`pl_orig.points[i].time`). If not, it tries to approximate the offset time based on the yaw angle difference.
  3. If `feature_enabled`:
     - Sort points into `pl_buff[layer]` by ring index.
     - For each ring, compute consecutive distances, range, etc., store in `types`, and call `give_feature(...)`.
  4. Otherwise, if feature extraction is off:
     - Downsample by `point_filter_num`.
     - Filter out points with range < `blind`.
     - Store in `pl_surf`.

---

## 8. **`Preprocess::rs_handler(...)`**

```cpp
void Preprocess::rs_handler(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  pl_surf.clear();
  pl_corn.clear();
  pl_full.clear();
  ...
}
```

- **Purpose**: Processes **RoboSense (RS) LiDAR** data (e.g., RS128).
- **Structure**: Very similar to `velodyne_handler`, using `rslidar_ros::Point` structure. 
- **Steps**:
  1. Convert from `sensor_msgs::PointCloud2` to `pcl::PointCloud<rslidar_ros::Point>`.
  2. Check if timestamps are provided. If not, estimate offset times from yaw difference.
  3. If `feature_enabled`, group points by ring in `pl_buff[layer]`, then call `give_feature(...)`.
  4. Else, do simpler downsampling and store in `pl_surf`.

---

## 9. **`Preprocess::give_feature(...)`**

```cpp
void Preprocess::give_feature(pcl::PointCloud<PointType> &pl, vector<orgtype> &types)
{
  // Detect plane vs. edge features in the current scan line
  ...
}
```

- **Purpose**: **Feature extraction** for a single scan line (ring).  
  This is the core logic that decides if each point is part of a **plane** or **edge** or “normal” point.
- **Key Steps**:
  1. **Ignore near-range points** (`types[i].range < blind`).
  2. **Detect consecutive “plane” segments** using `plane_judge(...)`.
     - If a local neighborhood of points forms a consistent plane, mark them as **plane** features (`Real_Plane` or `Poss_Plane`).
  3. **Check for “jump edges”**: large differences in consecutive distances or big angle jumps are flagged as `Edge_Jump` or `Edge_Plane`.
  4. For points not categorized, it might be `Wire`, `Nor`, or remain unclassified.  
  5. Finally:
     - Collect plane points into `pl_surf` (with some sub-sampling).
     - Collect edge points into `pl_corn`.
- **Variables**:
  - `types[i].dista`: distance to the next point in the same ring.
  - `types[i].range`: distance from origin.
  - `types[i].ftype`: enumerates feature type (real plane, edge jump, wire, etc.).
- **Output**:
  - Updates `pl_surf` and `pl_corn` with extracted features or general points depending on classification logic.

---

## 10. **`Preprocess::plane_judge(...)`**

```cpp
int Preprocess::plane_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i_cur, uint &i_nex, Eigen::Vector3d &curr_direct)
{
  // Decides if a local group of points forms a planar segment
  ...
}
```

- **Purpose**: Checks whether a group of consecutive points (starting at `i_cur`) forms a consistent plane.  
- **Flow**:
  1. **Compute `group_dis`** = `disA * range + disB`. This sets how big a local neighborhood can be around the current point. 
  2. Expand from `i_cur` forward in the same scan line until the distance is too large or out of range. This identifies `[i_cur..i_nex]`.
  3. **Compute the maximum cross product** among points in the local group to see if it forms a stable plane.  
     - If the ratio `(max_distance^2 / max_cross_area)` is < `p2l_ratio`, it’s not considered planar. 
  4. Perform additional checks like `dismax_min`, `limit_maxmin`, etc., to rule out anomalies.
  5. If planar, `plane_judge` returns `1`; if invalid, it returns `0` or `2`.
  6. `curr_direct` is set to the normalized vector from the first to the last point in the local group (`(pl[i_nex] - pl[i_cur])`).

**Return values**:
- `1` → local set is recognized as a plane segment.
- `0` → fails ratio checks, not a plane.
- `2` → encountered blind/invalid range, terminate.

---

## 11. **`Preprocess::edge_jump_judge(...)`**

```cpp
bool Preprocess::edge_jump_judge(const PointCloudXYZI &pl, vector<orgtype> &types, uint i, Surround nor_dir)
{
  // Distinguish if a point is truly an edge jump
  ...
}
```

- **Purpose**: Fine-tunes the detection of “jump edges” by checking local geometry around point `i`.
- **Logic**:
  1. Checks neighboring points in the specified direction (`nor_dir == 0` means backward, `1` means forward).
  2. Evaluates distances `d1, d2` among consecutive neighbors.  
  3. If the distances differ too much or exceed certain thresholds (`edgea`, `edgeb`), it disqualifies the point from being an edge jump.
  4. If conditions pass, it returns `true`, meaning the point is indeed an edge jump.

---

## 12. **`Preprocess::pub_func(...)`** (Utility)

```cpp
void Preprocess::pub_func(PointCloudXYZI &pl, const ros::Time &ct)
{
  // Convert PCL to ROS msg and publish
}
```

- **Purpose**: A helper function to **publish** a point cloud (`pl`) as a ROS message, setting the frame ID and timestamp.
- **Usage**: Potentially used (though commented out in the snippet) to quickly visualize partial results (e.g., `pl_surf`, `pl_corn`).

---

## **Putting It All Together**

1. **Raw LiDAR data** comes in via ROS:  
   - **Livox** → `CustomMsg` → `avia_handler`  
   - **Ouster** → `oust64_handler`  
   - **Velodyne** → `velodyne_handler`  
   - **RoboSense** → `rs_handler`  
2. **Feature Extraction** (if enabled) splits points by ring, calculates distances between consecutive points, and classifies them into **plane**, **edge**, or normal points:
   - Stored in `pl_surf` (mostly planar) and `pl_corn` (edges).
3. **Downsampling** (if features are disabled) simply filters and sub-samples points, ignoring near-range points.  
4. **Outputs**: The final, processed cloud is placed in `pl_surf` or returned via the function parameter `pcl_out`.

**Why so many code paths?**  
- Different LiDARs have different data structures (rings vs. lines, timestamps, reflectivity tags).  
- Some sensors (like Livox) do not have equally spaced ring indexes and rely on different metadata.  

**Important**: The structure for “feature extraction” is partially borrowed from LiDAR-based front-end pipelines (e.g., LOAM-like approaches). In FastLIO2, the system typically does **direct** LiDAR odometry, but the code base still has optional feature extraction for certain advanced or test use-cases.

---

### **Key Takeaways**

- **`preprocess.cpp`** organizes LiDAR data by ring/line, discards out-of-range points, optionally extracts edges and planar features, and normalizes timestamps for each point (storing them in `curvature`).
- This preprocessed data can then be fed into the main LIO pipeline (IMU + LiDAR fusion).
- The code is flexible, allowing you to **enable/disable feature extraction** depending on your use case.
