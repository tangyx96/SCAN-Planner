# SCAN-Planner：环境表示与局部建图

`plan_env` 将激光点云或深度观测融合到三维局部占据地图，并将障碍物的体素占据状态转换为与机身航向相关的碰撞判定。`GridMap` 负责观测接入、数据存储、概率融合、窗口维护和碰撞查询。`RayCaster` 负责在体素网格中迭代遍历射线。搜索、轨迹优化和执行期检查共享同一个 `GridMap` 实例。

## 1. 地图表示与坐标约定

设体素边长为 $r$，配置的地图尺寸为 $\mathbf L=(L_x,L_y,L_z)$。各轴的体素数量为 $N_a=\lceil L_a/r\rceil$，实际窗口按体素边界对齐。世界坐标 $\mathbf p$ 对应的全局体素索引 $\mathbf i$ 及体素中心 $\mathbf p_c$ 为

$$
i_a=\left\lfloor p_a/r\right\rfloor,\qquad
p_{c,a}=(i_a+0.5)r.
$$

全局索引相对于世界坐标原点定义，在窗口移动时保持不变。设 $\mathbf c$ 为窗口中心索引，则有效索引区间为

$$
\mathbf i_{\min}=\mathbf c-\left\lfloor\mathbf N/2\right\rfloor,\qquad
\mathbf i_{\max}=\mathbf i_{\min}+\mathbf N-\mathbf 1.
$$

两端的体素索引均有效。世界坐标形式的边界为 $r\mathbf i_{\min}$ 和 $r(\mathbf i_{\max}+\mathbf 1)$，位置查询还会在边界内侧留出 $10^{-4}\,\mathrm m$。初始化时，窗口下界由 $(-L_x/2,-L_y/2,h_0)$ 对齐到体素，其中 $h_0$ 为 `ground_height`。滑动启用后，三轴均可随传感器位置平移。

地图用固定容量的环形数组存储体素。每个全局索引按轴取非负余数 $\ell_a=i_a\bmod N_a$，再展平为地址

$$
A(\mathbf i)=(\ell_x N_y+\ell_y)N_z+\ell_z.
$$

同一个窗口内，每个有效索引对应唯一地址。窗口平移时，重叠区域的全局索引和数组地址均保持不变，新进入的体素复用移出区域的地址。调用者须先检查窗口边界，避免窗外索引访问同余地址。

每个地址保存三类信息：

- 原始占据层 `occupancy_buffer_` 保存占据对数几率。新体素以 $\ell_{\min}-0.01$ 表示未知，其中 $\ell_{\min}$ 为融合下限。
- 膨胀层同时保存覆盖计数 `occupancy_buffer_inflate_cnt_` 和二值标志 `occupancy_buffer_inflate_`。计数大于零时，体素处于膨胀占据状态。
- 融合缓存包括本批次的命中数、总观测数、端点与穿越标记，以及待写回的全局索引队列。

实现入口见 [GridMap 数据结构、索引与查询](../src/planner/plan_env/include/plan_env/grid_map.h) 和 [地图初始化与边界计算](../src/planner/plan_env/src/grid_map.cpp#L7)。

## 2. 观测接入与坐标变换

建图输入包括传感器位姿 `/grid_map/sensor_pose`，以及按模式选用的 `/grid_map/cloud` 或 `/grid_map/depth`。位姿以 `nav_msgs/Odometry` 传入。设输入位姿为 $(R_{wb},\mathbf t_{wb})$，启用外参时，利用代码内定义的传感器外参 $(R_{bs},\mathbf t_{bs})$ 得到

$$
R_{ws}=R_{wb}R_{bs},\qquad
\mathbf t_{ws}=\mathbf t_{wb}+R_{wb}\mathbf t_{bs}.
$$

关闭 `need_extrinsic` 时，输入位姿直接作为传感器位姿。各模式的观测点最终以世界坐标存入 `proj_points_`。建图定时器的配置周期为 0.05 s，仅在收到待融合观测时运行。窗口滑动使用传感器位置，`/grid_map/body_pose` 在该模块内用于更新可视化 TF 的原点。

### 2.1 激光点云

`sensorPoseCallback()` 和 `cloudCallback()` 分别接收位姿与点云。点云回调使用最近保存的有效传感器位姿。`cloud_is_world` 为真时直接使用点坐标，否则按 $\mathbf p_w=R_{ws}\mathbf p_s+\mathbf t_{ws}$ 变换。射线融合使用当时缓存中的传感器原点。两路订阅独立运行，代码按缓存值配对，实际接入时应核对点云与位姿的时间和坐标约定。

对有限坐标点，记 $\mathbf d=\mathbf p_w-\mathbf t_{ws}$。若点落在任一轴的 `local_update_range` 之外且距离 $\|\mathbf d\|$ 不超过 `max_ray_length`，该点会被过滤。超过最大射线长度的点保留到射线处理阶段，以便沿其方向更新量程内的自由空间。

### 2.2 深度图

深度图与传感器位姿通过 ROS `ApproximateTime` 同步。`32FC1` 深度图乘以 `k_depth_scaling_factor` 后转为 `16UC1`。`projectDepthImage()` 用同一系数将整数深度还原为距离，按 `depth_filter_margin` 裁剪图像边缘，以 `skip_pixel` 为步长采样。首次进入投影函数时仅设置初始化标志。

对像素 $(u,v)$ 和深度 $D$，针孔投影为

$$
\mathbf p_s=
\left(\frac{(u-c_x)D}{f_x},\frac{(v-c_y)D}{f_y},D\right)^\top,
\qquad \mathbf p_w=R_{ws}\mathbf p_s+\mathbf t_{ws}.
$$

非零但小于近端阈值的深度会被跳过。零值和超过远端阈值的深度被替换为 `max_ray_length + 0.1`，使投影点进入后续的量程裁剪分支，只提供空闲证据。

深度投影直接按下标写入数组。初始化容量按 $640\times480$ 和采样步长计算，激光点云分支支持动态扩容。更换深度相机分辨率或采样配置时，需要核对采样点数与缓存容量。

实现见 [深度投影](../src/planner/plan_env/src/grid_map.cpp#L471)、[更新定时器和感知回调](../src/planner/plan_env/src/grid_map.cpp#L746) 及 [启动话题重映射](../src/planner/plan_manage/launch/run.launch#L17)。

## 3. 射线遍历与占据融合

### 3.1 一批观测的处理流程

1. `raycastProcess()` 将滑动窗口更新到当前传感器位置。对每个观测点，若点位于窗口外，先沿观测方向裁剪到窗口内侧。若裁剪后距离仍超过 `max_ray_length`，再按量程缩短射线。原始点在窗口内且未超过量程时，对端点记一次命中。经过任一种裁剪的端点记一次未命中。
2. 端点证据先写入统计，再检查 `flag_rayend_`。本批次中落入同一体素的多个端点会分别贡献统计，只有首次遇到该端点体素时才继续遍历射线。
3. 将裁剪后的端点和传感器位置同时除以 $r$，从端点向传感器反向遍历。对每次 `step()` 返回真的体素，以体素中心为位置记录一次未命中。若该体素已有本批次的穿越标记，则在记录这次未命中后终止当前射线。
4. 对本批次涉及的体素逐一融合。首次记录某体素时将索引入队，后续记录只更新统计。每个入队体素在写回时只选取一次对数几率增量。

按当前 `step()` 的返回约定，跨越多个体素时，循环包含观测端点体素，传感器所在的终止体素使 `step()` 返回假。因此，有效端点可能在同一批观测里同时收到命中与未命中。若两端同格，射线循环为空，仅保留端点证据。穿越标记用于提前截断重复射线，后续是否仍会经过相同体素取决于各射线的离散序列。

窗口裁剪在连续坐标下进行。以传感器位置 $\mathbf o$ 为起点，原始观测点 $\mathbf p$ 定义方向 $\mathbf v=\mathbf p-\mathbf o$。`closetPointInMap()` 对各轴的窗口上下边界 $b_a$ 计算交点参数 $(b_a-o_a)/v_a$，跳过 $v_a=0$ 的轴，取最小的正值 $t_*$。裁剪点为 $\mathbf o+(t_*-10^{-3})\mathbf v$，其中 $10^{-3}$ 是线段参数的退让量。该求交过程以传感器位于窗口内为前提。

### 3.2 逐体素遍历

`RayCaster` 采用三维 DDA 的逐轴跨界方式。以单位体素坐标表示射线起终点 $\mathbf s,\mathbf e$，初始索引 $\mathbf i=\lfloor\mathbf s\rfloor$，目标索引 $\mathbf j=\lfloor\mathbf e\rfloor$。当前实现以 $\mathbf d=\mathbf j-\mathbf i$ 作为跨界比较的方向量。对于 $d_a\ne0$ 的轴，步进方向为 $\operatorname{sgn}(d_a)$，相邻边界之间的参数增量为 $1/|d_a|$。

记 $\{s\}=s-\lfloor s\rfloor$ 为小数部分，则 `intbound()` 给出的首次跨界参数为 $(1-\{s_a\})/d_a$（$d_a>0$）或 $(1-\{-s_a\})/|d_a|$（$d_a<0$）。当某轴的起终索引相同，该轴保持不变。每轮选取下一次跨界参数最小的轴，将其索引向目标移动一格，再将该轴的跨界参数增加 $1/|d_a|$。并列时按代码分支优先选择 $z$、$y$、$x$，每轮只推进一轴。

连续线段的精确网格交点取决于实际方向 $\mathbf e-\mathbf s$。在端点偏离体素中心的情形下，索引差可能改变跨界顺序。例如，二维截面上的 $\mathbf s=(2.2,1.9)$ 到 $\mathbf e=(0.9,0.1)$，当前实现从 $(2,1)$ 依次走到 $(1,1)$、$(0,1)$，最后到达 $(0,0)$。按连续线段的边界交点排序，从 $(1,1)$ 出发会先到 $(1,0)$。因此，精确几何遍历与当前建图使用的离散遍历需要分别理解。

`RayCaster` 按需输出索引，单步开销和额外存储均为 $O(1)$。正常走完整段时，步数为 $\sum_a|j_a-i_a|$。同文件还定义两种批量 `Raycast()` 重载，其输出和终止规则独立于迭代接口，当前建图链路使用的是 `RayCaster`。

### 3.3 对数几率更新

将概率 $p$ 写成对数几率 $\operatorname{logit}(p)=\ln[p/(1-p)]$。设某体素在本批次累计收到 $n_h$ 次命中、$n_m$ 次未命中。融合规则为

$$
\Delta\ell=
\begin{cases}
\operatorname{logit}(p_{\mathrm{hit}}), & n_h\ge n_m,\\
\operatorname{logit}(p_{\mathrm{miss}}), & n_h<n_m.
\end{cases}
$$

命中与未命中票数相等时取命中。对普通写回路径，更新为

$$
\ell_{\mathrm{new}}=
\operatorname{clip}\bigl(\ell_{\mathrm{old}}+\Delta\ell,\,
\operatorname{logit}(p_{\min}),\operatorname{logit}(p_{\max})\bigr).
$$

代码先处理饱和情况。上限仍收到正增量时跳过。处于下限或未知初值且收到非正增量时写为下限。其余待写回体素若落在以传感器为中心的 `local_update_range` 框外，先将原值重置为下限，再叠加增量。未入队的体素保留原值。最终以 $\ell>\operatorname{logit}(p_{\mathrm{occ}})$ 判定原始占据，阈值相等时视为非占据。

按启动配置，$p_{\mathrm{hit}}=0.85$、$p_{\mathrm{miss}}=0.30$、$p_{\min}=0.12$、$p_{\max}=0.98$、$p_{\mathrm{occ}}=0.80$。以窗口内的未知体素为例，初始对数几率约为 $-2.002$，两批次各取一次命中增量后约为 $1.467$，超过占据阈值 $1.386$。该例中的计数单位是融合批次。

实现见 [缓存、射线处理与裁剪](../src/planner/plan_env/src/grid_map.cpp#L445)、[RayCaster](../src/planner/plan_env/src/raycast.cpp#L228) 和 [建图参数](../src/planner/plan_manage/launch/advanced_param.xml#L40)。

## 4. 障碍膨胀与双圆柱碰撞模型

### 4.1 增量维护膨胀占据

设水平膨胀半径为 $R$，向上、向下膨胀长度为 $H_\uparrow$、$H_\downarrow$。初始化时枚举整数偏移 $\mathbf k$，保留满足下列条件的偏移：

$$
r\sqrt{k_x^2+k_y^2}<R,\qquad
-\left\lceil H_\downarrow/r\right\rceil\le k_z\le
\left\lceil H_\uparrow/r\right\rceil.
$$

水平距离采用严格小于，垂向端点包含在偏移集合内。偏移量表示从障碍体素到膨胀体素的方向。例如，向上膨胀意味着障碍上方的查询点也可能被判为占据。

`applyOccupancyUpdate()` 比较写入前后的原始占据状态。若体素新成为障碍，则将其全部有效膨胀邻居的计数加一。若体素从障碍变为非占据，则将对应计数减一。二值标志由计数是否大于零确定。因此，有多个障碍覆盖同一体素时，单个障碍解除只撤销自身贡献。一次状态翻转的开销与膨胀核的偏移数量成正比。

### 4.2 航向相关查询

给定机身参考点 $\mathbf p$、航向角 $\psi$ 和圆柱中心偏移量 $b$，两个查询点为

$$
\mathbf c_{\pm}=\mathbf p\pm b(\cos\psi,\sin\psi,0)^\top.
$$

`getInflateOccupancy(p, yaw)` 先查询前方圆柱中心，结果非零时直接返回，否则查询后方圆柱中心。圆柱半径及垂向范围由共享的膨胀层表示，航向仅用于计算两个中心的水平位置。该查询的开销与地图尺寸无关，模型随位置和 yaw 变化。它表示近似机身包络在给定采样位姿处的碰撞状态，姿态滚转、俯仰或相邻采样点之间的连续扫掠不在该查询的计算变量中。

查询返回值及其含义如下。

- `getOccupancy(p)` 读取原始体素，`1` 为超过占据阈值，`0` 为未超过阈值，`-1` 为越界。
- `getInflateOccupancy(p, yaw)` 中，`0` 表示两个查询点均在窗内且膨胀标志均为零，`1` 表示查询到膨胀占据，`-1` 表示查询到越界。前方非零结果有优先权。
- `isUnknown(i)` 比较原始值与未知阈值。`isKnownFree(i)` 要求原始值至少达到融合下限且膨胀标志为零。`isKnownOccupied(i)` 直接读膨胀标志。这组辅助接口会先将索引限制在边界内，因此查询窗外索引时，返回的是对应边界体素的状态。

窗内未知体素可以具有零膨胀标志，所以碰撞查询返回 `0` 仅能说明该位姿未触发当前地图的膨胀占据。A*、B 样条优化和执行期轨迹检查通常以非零结果作为受阻条件，因而也会拒绝其查询遇到的越界点。

实现见 [膨胀核与占据状态更新](../src/planner/plan_env/src/grid_map.cpp#L193)、[碰撞查询](../src/planner/plan_env/include/plan_env/grid_map.h#L365) 和 [执行期检查](../src/planner/plan_manage/src/scan_replan_fsm.cpp#L1031)。

## 5. 滑动窗口的更新

`updateSlidingMap()` 先将传感器位置换算为候选窗口中心索引 $\mathbf c'$，得到位移 $\Delta\mathbf c=\mathbf c'-\mathbf c$。当任一轴的位移绝对值达到 $\max(1,\lceil s/r\rceil)$ 时，窗口才移动，其中 $s$ 为 `map_sliding_thresh`。若任一轴的位移达到该轴的体素总数，两个窗口无重叠，整张地图重置为未知。

对存在重叠的滑动，更新顺序如下：

1. 逐轴枚举移出旧窗口的体素切片。正向移动时枚举低索引侧，负向移动时枚举高索引侧。通过 `clear_mask` 对多个轴的交叠地址去重。
2. 仍使用旧窗口边界，将待清理地址还原为旧全局索引。对其中的原始占据体素撤销膨胀贡献，计数更新只作用于继续保留的地址。
3. 将待复用地址的原始占据恢复为未知，清零膨胀层和观测统计，重置射线标记。
4. 更新窗口中心和边界，将最近一次观测区域的索引范围限制在新窗口内。

由此，重叠区域的原始占据值可直接留在原地址，新进入区域的膨胀计数则以零初始化。滑动函数未将重叠区域既有障碍的膨胀核重新传播到新进入区域，窗口边缘的膨胀可能因此不完整。部分滑动虽只重置移出切片，仍要创建并初始化与地图体素总数同长的掩码。按配置 $r=0.05\,\mathrm m$、名义尺寸 $10\times10\times5\,\mathrm m$，窗口共 $200\times200\times100$ 个体素，滑动阈值 $0.2\,\mathrm m$ 对应 4 格。

实现见 [环形地址反解、计数更新与窗口滑动](../src/planner/plan_env/src/grid_map.cpp#L228)。

## 6. 规划接口与复用边界

`SCANPlannerManager::initPlanModules()` 创建地图并指派给 B 样条优化器和 A*。当前 A* 沿搜索步的平面方向估计航向。优化器在检测初值碰撞、构造 rebound 约束和复查轨迹时，使用线段方向或控制点邻域方向。执行期状态机沿待执行轨迹取样，以相邻采样点估计航向并调用同一接口。

若项目已有地图，搜索和优化依赖的主要能力是 `getResolution()` 与 `getInflateOccupancy(pos, yaw)`。接入时需要明确机身参考点的坐标系和高度基准、yaw 的单位（弧度）和方向、机体几何，以及未知和越界如何处理。当前两个算法的接口直接持有 `GridMap::Ptr`，接入其他地图类型需要在这些调用处引入查询接口，或使用保留当前调用签名的封装。

若沿用本模块建图，传感器适配集中在输入话题、传感器外参与深度内参、点云所在坐标系及观测和位姿的时间关系。地图分辨率同时影响存储规模、射线遍历粒度、膨胀核离散化及 A* 的步长，调整时应一并核对这些参数的实际含义。用于可视化的 `/grid_map/occupancy` 和 `/grid_map/occupancy_inflate` 还受 `vis_height` 裁剪，规划查询直接读体素缓冲区。

相关入口见 [规划模块初始化](../src/planner/plan_manage/src/planner_manager.cpp#L55)、[A* 占据查询](../src/planner/path_searching/include/path_searching/dyn_a_star.h#L73) 和 [B 样条碰撞段初始化](../src/planner/bspline_opt/src/bspline_optimizer.cpp#L63)。
