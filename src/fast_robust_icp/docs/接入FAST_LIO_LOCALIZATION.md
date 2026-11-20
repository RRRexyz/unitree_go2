# 接入 FAST_LIO_LOCALIZATION 的初始化方案

本方案用 `fricp_reloc_node` 的六自由度结果提供一次 `/initialpose`，然后由 FAST_LIO_LOCALIZATION 用先验地图持续跟踪。仓库已验证到离线 CSV 和 4×4 矩阵输出，在线交接需按所用定位版本验收。下文的 `roslaunch` 和 `rosrun` 用于上游 ROS 1 环境。[离线数据流](BTC回环精配准接入.md) · [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)

---

## 一、结论

**可行，而且正是该仓库设计支持的用法。**

上游 [koide3/FAST_LIO_LOCALIZATION](https://github.com/koide3/FAST_LIO_LOCALIZATION) 的说明里写得很直接：

> Realtime 3D global localization in a pre-built point cloud map... The initial localization can be provided either by rough manual estimation from RVIZ, **or pose from another sensor/algorithm**.

也就是说，"从别的算法拿一个 map 系下的粗位姿"是官方认可的入口，不是 hack。

但有三条边界必须承认：

1. **一次性、且必须是"发消息那一刻"的位姿**——`global_localization` 拿到 `/initialpose` 后要结合当时的 `/Odometry` 反推 `map→odom`，给一个"几分钟前所在位置"的位姿会直接把 `map→odom` 算错（详见第五节）。
2. 低频 scan-to-map ICP 需要可收敛的初值。应在目标定位版本、地图密度和对应距离参数下验证启动效果。
3. 校园数据上已验证从 BTC 完整位姿直接做点到面配准。批量精配准默认使用鲁棒点到面（`method:=5`），也支持普通点到面（`method:=4`）。[校园评估](精度评估与局限.md)

---

## 二、对方系统的接口与机制

| 项 | 内容 |
| --- | --- |
| 启动 | `roslaunch fast_lio_localization localization_avia.launch map:=/path/to/map.pcd`（Velodyne/Ouster 用对应 launch） |
| 初值入口 A | 话题 `/initialpose`，`geometry_msgs/PoseWithCovarianceStamped`，`frame_id: map` |
| 初值入口 B | `rosrun fast_lio_localization publish_initial_pose.py x y z yaw pitch roll` |
| 初值入口 C | RViz 的 "2D Pose Estimate"（手点，就是入口 A） |
| 全局定位 | 独立 Python 节点 `global_localization.py`，**0.5–0.2 Hz** 低频 scan-to-map ICP（Open3D），对 `/cloud_registered` 与先验地图配准 |
| 输出 | `/map_to_odom`，由 `transform_fusion` 与高频 FAST-LIO 里程计融合 |
| 定位频率 | 低频纠偏 + 高频 LIO 里程计，整体不追求高频全局配准 |

参考：[Global Localization Module](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/3.2-global-localization-module)、[Initial Pose Setup](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/8.2-initial-pose-setup)、[ROS Integration](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/6-ros-integration)。

若干实现细节（不同 fork 有差异，**上线前请以自己的代码为准**）：

- 全局定位节点先对 scan 做体素下采样（C++ 移植版默认 `scan_voxel_size=0.1`），ICP 参数里有 `max_correspondence_distance`、`transformation_epsilon`、`euclidean_fitness_epsilon` 一类 Open3D 选项。
- 匹配成功与否不是看 Open3D 的 fitness，而是自己算一个**内点比例**，与 `localization_threshold` 比较（C++ 移植版默认 0.95 量级）。
- 有 FOV 裁剪（`fov_rad`、`fov_far`），用于剔除视野外/过远的对应点。
- `initialize_pose` 回调里会记录"给定位姿"与"当前 odom 位姿"，算 `T_map_to_odom`；**这就是第一节第 1 条边界的来源。**

---

## 三、我们的输入与精度预算

`reloc_result.csv` 的 `x,y,z,qx,qy,qz,qw` 表示 `T_map←lidar`。地图系由 `campus1/pose.txt` 定义。输出中的 `ok`、`fitness`、`rmse` 与 `source` 可用于检查位姿来源和质量。

两种配准方法在 40 条校园命中中均有 39 条通过几何门限，38 条采用 ICP。沿途留出集相对同趟 FAST-LIO 位姿的平移和旋转误差中位数分别为鲁棒点到面的 0.0515 m、0.78°，普通点到面的 0.035 m、0.67°。在线启动成功率需用目标跟踪节点测量。[评价口径与结果](精度评估与局限.md)

---

## 四、多帧累计：三种做法，只推荐一种

### 方案 A（推荐）：位姿层鲁棒融合

在**同一位置**上取 5–10 帧（查询段末尾基本静止，天然满足），各自跑一次 `fricp_reloc_node`，然后：

1. 用 LIO 相对运动把各估计外推到窗口参考帧。第 i 帧对参考帧的估计为 `T_map←lidar_i · inverse(T_odom←lidar_i) · T_odom←lidar_ref`。
2. 根据位姿散布和相对运动一致性剔除离群结果。
3. 平移用鲁棒估计融合。对旋转统一四元数符号后再做加权融合。
4. 生成参考时刻的初始位姿，并保留时间戳、参与帧数和散布供后续诊断。

### 方案 B（不推荐，已实测负结果）

把窗口内 17 帧（±8，按 LIO 相对位姿）拼成一个稠密源点云再配准：79845 点 / 0.2 m 体素。结果 **1672 帧内点率从单帧的 0.318→0.520 退化到 0.164→0.502**。

原因判断：① 累计后视野更大，含更多地图未覆盖区域，把内点率分母撑大；② LIO 相对位姿自身有 0.1–0.3 m 误差，多次观测在 0.2–0.3 m 体素下"糊"成一层增厚的墙，而不是更锐利的表面。

⇒ **点云层累计不如位姿层融合。**

### 方案 C（可选增强）

同一条回环的多个候选（`max_candidates > 1`）各自精配准，按 `fitness` 加权融合。数据上每条回环通常只有 1 个候选，收益有限，优先级低于 A。

---

## 五、坐标系与姿态

1. 导出的位姿是 `T_map←lidar`。当定位节点的状态对应 IMU 时，按校园外参定义转换。

   ```text
   T_map←imu = T_map←lidar · inverse(T_imu←lidar)
   T_imu←lidar 取自 /home/rex/data/campus/campus.yaml 的 li_extrinsic
   ```

2. 姿态直接使用转换后的完整四元数。命令行接口接收欧拉角时，从该四元数计算 yaw、pitch、roll。

3. **协方差**：`PoseWithCovarianceStamped.covariance` 是 6×6 行主序（x, y, z, roll, pitch, yaw）。多数实现会忽略它，但填上一个诚实的值有利于后续 fusion：

   ```text
   σ_xy = 0.3 m, σ_z = 0.5 m, σ_rp = 5°, σ_yaw = 2°
   ```

4. **`frame_id` 与地图同源**：`/initialpose` 的 `frame_id` 必须是 `map`，而这个 `map` 必须是载入的 PCD 的坐标系。我们的 `save_map()` 导出的地图与 `campus1/pose.txt` 同源，**两边必须用同一份文件**，否则整体差一个刚体变换。

5. **地图密度**：定位侧 ICP 用的 PCD 建议比定位重定位用的更密（0.1–0.15 m 体素、数百万点），Open3D 在 0.5 Hz 下完全吃得下；本包内部 0.3 m 体素图是给"快"用的，不适合当 ICP 目标。

6. **时序**：`/initialpose` 的内容必须是**发消息那一刻**机器人的 map 位姿。如果重定位是在离线数据上算的（本项目的常态），那么"记录时刻"与"发送时刻"机器人已经动过了，必须用 LIO 相对位姿补偿：

   ```text
   T_map<-body(now) = T_map<-body(recorded) · T_body(recorded)<-body(now)
   ```

   否则 `T_map_to_odom` 会错一个"这段时间的位移"，定位一上来就是偏的。**最稳妥的做法是：车停稳 → 现场跑重定位 → 立刻发**。

---

## 六、接入流程

```text
[离线] reloc_result.csv  ──►  多帧融合(方案A)  ──►  init.json
        (含 fitness/source)      (剔除+加权)       {x,y,z,qx,qy,qz,qw,σ,fitness,n}

[在线]
1) roslaunch fast_lio_localization localization_xxx.launch map:=<同一份 map.pcd>
2) 等 /Odometry 稳定输出（IMU 初始化完成、LIO 出第一帧）
3) rosrun fast_lio_localization publish_initial_pose.py x y z yaw pitch roll
   （或按 init.json 组 PoseWithCovarianceStamped 发 /initialpose）
4) 观察 10–30 s：
   - /map_to_odom 是否稳定、无跳变
   - 全局定位的内点比例是否 > 阈值
   - RViz 中 scan 与 map 是否重合
5) 不达标 → 换下一个候选初值重发；仍不行 → 退回 RViz 手点
```

阶段 0/1 是离线到在线的一次性交接；阶段 2 之后**不再需要本包**。

### 门限（发不发这条初值）

| 条件 | 阈值 | 理由 |
| --- | --- | --- |
| `ok` | 1 | 最终位姿通过近距几何门限 |
| `source` | 优先 `icp` | `init` 表示保留了粗位姿，需再结合相邻帧确认 |
| 多帧一致性 | 用于复核发出的初值 | 根据实车轨迹、地图覆盖和 LIO 相对运动设定阈值 |

候选帧的传感器位置仅用于诊断。1608 帧在当前配置下因近距评分不足得到 `ok=0`。[低覆盖实例](精度评估与局限.md#质量门限与低覆盖实例)

---

## 七、启动精配准与后续跟踪

启动时先用 BTC 检索候选，再从完整 BTC 位姿直接做鲁棒或普通点到面精配准。交接后由定位节点持续跟踪。[BTC 回环精配准接入](BTC回环精配准接入.md)

---

## 八、验收标准

1. 发出 `/initialpose` 后 **30 s 内**，`/map_to_odom` 不再变化（收敛）；
2. 全局定位内点比例连续 ≥ 阈值（默认 0.95 量级，可按地图密度放宽到 0.9）；
3. RViz 中 `/cloud_registered` 与 map 的墙面/地面目视重合，无整体错层；
4. 原地静止 60 s，定位位姿漂移 < 0.1 m；
5. 低速走 20 m 再回来，回到起点时 map 位姿与起点误差 < 0.3 m；
6. 长直街道段单独记录：是否出现沿街方向缓慢漂移（这是我们已知的退化区，属场景问题，不是初值问题）。

---

## 九、风险清单

| 风险 | 影响 | 缓解 |
| --- | --- | --- |
| 发 `initialpose` 时机器已移动 | `map→odom` 整体偏移，定位一上来就错 | 停稳再发，或用 LIO 相对位姿补偿（第五节第 6 条） |
| 地图与初值不同源 | 整体差一个刚体变换 | 两边用同一份 `save_map()` 输出 |
| 姿态或外参方向错误 | 扫描与地图出现倾斜或错层 | 核对四元数与外参变换方向 |
| 长直街道/园区边缘（fitness 0.2–0.3） | 沿街漂移、内点比例上不去 | 该路段不依赖单次初值，改用更靠内的窗口帧 |
| 该仓库 fork 之间实现差异 | 接口细节与你手上的代码不一致 | 上线前读一遍 `global_localization.py` 的 `initialize_pose` 与 ICP 参数 |

---

## 十、参考

- [koide3/FAST_LIO_LOCALIZATION README](https://github.com/koide3/FAST_LIO_LOCALIZATION)（"initial localization can be provided ... or pose from another sensor/algorithm"）
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Initial Pose Setup](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/8.2-initial-pose-setup)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Global Localization Module](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/3.2-global-localization-module)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — ROS Integration](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/6-ros-integration)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Usage Guide](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/8-usage-guide)
- 本包内相关文档 [精度评估与局限](精度评估与局限.md) · [BTC 回环精配准接入](BTC回环精配准接入.md)
