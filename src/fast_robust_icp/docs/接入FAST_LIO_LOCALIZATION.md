# 接入 FAST_LIO_LOCALIZATION 的初始化方案

本文只讨论**离线初始化**：本包（`fricp_reloc_node`，邻域网格细化 + FRICP）先把查询帧的位姿算准，通过一次 `/initialpose` 交给 [HViktorTsoi/FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)，之后定位跟踪全部由它基于先验地图接管。**本包不进入在线链路。**

---

## 一、结论

**可行，而且正是该仓库设计支持的用法。**

上游 [koide3/FAST_LIO_LOCALIZATION](https://github.com/koide3/FAST_LIO_LOCALIZATION) 的说明里写得很直接：

> Realtime 3D global localization in a pre-built point cloud map... The initial localization can be provided either by rough manual estimation from RVIZ, **or pose from another sensor/algorithm**.

也就是说，"从别的算法拿一个 map 系下的粗位姿"是官方认可的入口，不是 hack。

但有三条边界必须承认：

1. **一次性、且必须是"发消息那一刻"的位姿**——`global_localization` 拿到 `/initialpose` 后要结合当时的 `/Odometry` 反推 `map→odom`，给一个"几分钟前所在位置"的位姿会直接把 `map→odom` 算错（详见第五节）。
2. **精度只需落进 ICP 收敛域，但必须落进去**——它的低频全局定位是"从当前位姿出发的 scan-to-map ICP"，本质仍是局部方法。我们实测：1 m 级初值可以，4 m 级不行。
3. **本包的 FRICP 可以留也可以去，但不是省时间的关键**——单帧 3.5 s 里网格搜索占 2.4–3.5 s，FRICP 只占 0.4–0.6 s（见第七节）。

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

> 我方需要注意：该系统的 ICP 收敛域大致是一个"对应距离"的量级（0.3–0.5 m）+ 几度。这正是我们实测"1 m 勉强、4 m 必败"的原因。

---

## 三、我们的输入与精度预算

`fricp_reloc_node` 的输出（`reloc_result.csv`）语义：

- 位姿是 `T_map<-lidar`，**4 自由度**（x, y, z, yaw），roll = pitch = 0；
- `map` 系 = `campus1/pose.txt` 的世界系 = FAST-LIO 建库那一次的 world 系；
- 每帧带 `fitness`（0.3 m 内点率）、`rmse`、`source`（`seed` / `icp` / `init`）。

当前实测画像（40 条回环）：

| 指标 | 数值 | 对初始化的意义 |
| --- | --- | --- |
| 0.3 m 内点率 | 初值 0.253 → 输出 0.799（39/40 达标） | 结构上确实贴合地图 |
| 与候选帧位姿距离 | 中位 0.91 m、均值 1.96 m；8 条 >3 m | 中位值可接受，长尾是风险 |
| 逐帧抖动 | ~0.4 m（等于网格步长量级） | 单帧不可信，需多帧融合 |
| 静态段一致性 | 1690→1742 期间 LIO 只走 0.063 m，我们的解散布均值 0.23 m / 最大 0.58 m | 有 ~0.2–0.6 m 随机抖动 |
| 失败帧 | 1608 那条回环本身差 13.09 m | 必须被门限剔除 |

**目标**：给 `/initialpose` 的位姿误差 ≤ 0.3 m、姿态 ≤ 2°，并且带一个"这帧可不可信"的判据。

---

## 四、多帧累计：三种做法，只推荐一种

### 方案 A（推荐）：位姿层鲁棒融合

在**同一位置**上取 5–10 帧（查询段末尾基本静止，天然满足），各自跑一次 `fricp_reloc_node`，然后：

1. 用 LIO 相对位姿把每帧结果搬到窗口首帧的 body 系：`T_i^{ref} = T_{ref}^{-1} · T_i`（LIO 相对运动的可信度我们已验证：0.72 m 位移下点云重迭率 0.915，对 identity 只有 0.451）；
2. 剔除离群：与加权中位数距离 > 0.5 m 的帧直接丢；
3. 平移取内点率加权平均，旋转用四元数加权平均（`w_i ∝ fitness_i`）；
4. 输出一条 `initialpose`，附带 `fitness`、参与帧数、散布（作为协方差近似）。

**收益**：随机抖动 0.4 m → 0.1–0.2 m 量级（按 1/√N 收敛，N=8、单帧 0.4 m ⇒ ~0.14 m，前提是误差独立）。

**注意**：**系统性偏差不会被平均掉**。回环初值 z 有 0.3–0.6 m 的单一方向偏差，多帧平均只会把它固化成"0.5 m 的 z 误差"。这一项要么交给 FAST-LIO 首次 ICP 吸收（`max_correspondence_distance` 0.3–0.5 m 时可以），要么用地面/重力约束单独纠。

### 方案 B（不推荐，已实测负结果）

把窗口内 17 帧（±8，按 LIO 相对位姿）拼成一个稠密源点云再配准：79845 点 / 0.2 m 体素。结果 **1672 帧内点率从单帧的 0.318→0.520 退化到 0.164→0.502**。

原因判断：① 累计后视野更大，含更多地图未覆盖区域，把内点率分母撑大；② LIO 相对位姿自身有 0.1–0.3 m 误差，多次观测在 0.2–0.3 m 体素下"糊"成一层增厚的墙，而不是更锐利的表面。

⇒ **点云层累计不如位姿层融合。**

### 方案 C（可选增强）

同一条回环的多个候选（`max_candidates > 1`）各自精配准，按 `fitness` 加权融合。数据上每条回环通常只有 1 个候选，收益有限，优先级低于 A。

---

## 五、坐标系与姿态补齐（必须做，否则必错）

1. **外参**：我们是 `T_map<-lidar`，FAST-LIO 的状态是 `T_map<-body(IMU)`。

   ```text
   T_map<-body = T_map<-lidar · E(lidar<-body)
   E 来自 /home/rex/data/campus/campus.yaml 的 li（当前是单位阵 + 小平移，修正量在厘米级）
   ```

2. **roll/pitch**：CSV 只有 yaw，我们输出 `Rz(yaw)`。若车体本身有 1–3° 的俯仰/横滚（地面不平、安装倾角），硬写 0 会让初值在姿态上偏几度——多数情况仍在 ICP 收敛域内，但**斜装雷达（如 mid360 侧倾安装）必须用重力方向对齐后再发**。建议：能拿到 IMU 重力方向就用；拿不到就发 0，但在协方差里放大这一项。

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
| `fitness`（0.3 m 内点率） | ≥ 0.5 | 39/40 达标帧的均值 0.799，0.5 是保守下限 |
| 修正量 `shift_m` | ≤ 2.0 m | 超过说明初值本身可疑（自由 ICP 会滑 4.5 m） |
| 与候选帧位姿距离 | ≤ 3.0 m | 长尾（8/39 >3 m）直接不信任 |
| `source` | `seed` 或 `icp` | `init` 表示连网格都没改善，不可用 |
| 多帧散布 | ≤ 0.5 m | 融合后仍然散，说明该处退化 |

1608 那类（差 13 m）会被上面任意一条挡住。

---

## 七、有了它的 ICP，还要不要 fricp？

**要，但只作为离线"粗配准引导器"。**

理由分三层：

1. **它的 ICP 是"局部精化"，不是"全局重定位"。** 从 `max_correspondence_distance` 0.3–0.5 m 的对应距离出发，1 m 以上的初值偏差就会开始建立错误对应。我们的原始 CSV 初值中位 0.91 m、长尾 3 m 以上、z 还偏 0.5 m——直接喂进去，有相当比例的帧会收敛到错的地方，而它的失败表现是"内点比例不达标，一直不定位"，排查成本很高。
2. **但它在锁上之后确实不需要我们。** 0.5 Hz 的 scan-to-map 会自己纠漂移，这正是它存在的意义。所以本包**不进在线链路**，只在启动时出现一次。
3. **去掉 fricp 省不了时间。** 单帧 3.5 s 里：邻域网格 2.4–3.5 s、FRICP 0.4–0.6 s。真要提速，砍的是**网格**，不是 FRICP：
   - 粗网格（xy 1.0 m / z 0.5 m / yaw 4°）+ FRICP：0.770（对比细网格 0.799，40 帧里 ICP 只救回 2 帧）；
   - 只做 z 修正 + FRICP：能吃掉 0.5 m 系统偏差的一半以上；
   - 完全不跑：回到 0.253，24/40 达标——不够用。

所以推荐保留现状（细网格 + FRICP），只在**只需要能启动、不追求精度**的场合退化成粗网格。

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
| z 系统偏差 0.3–0.6 m | 融合平均不掉；地面被压穿或悬空 | 靠首次 ICP 吸收（对应距离够大时），或用地面约束单独纠 |
| 斜装/俯仰未对齐 | 姿态偏几度，收敛慢甚至失败 | 重力对齐后再发 |
| 长直街道/园区边缘（fitness 0.2–0.3） | 沿街漂移、内点比例上不去 | 该路段不依赖单次初值，改用更靠内的窗口帧 |
| 该仓库 fork 之间实现差异 | 接口细节与你手上的代码不一致 | 上线前读一遍 `global_localization.py` 的 `initialize_pose` 与 ICP 参数 |

---

## 十、参考

- [koide3/FAST_LIO_LOCALIZATION README](https://github.com/koide3/FAST_LIO_LOCALIZATION)（"initial localization can be provided ... or pose from another sensor/algorithm"）
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Initial Pose Setup](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/8.2-initial-pose-setup)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Global Localization Module](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/3.2-global-localization-module)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — ROS Integration](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/6-ros-integration)
- [HViktorTsoi/FAST_LIO_LOCALIZATION — Usage Guide](https://deepwiki.com/HViktorTsoi/FAST_LIO_LOCALIZATION/8-usage-guide)
- 本包内相关文档：[精度评估与局限.md](精度评估与局限.md)、[邻域网格细化.md](邻域网格细化.md)
