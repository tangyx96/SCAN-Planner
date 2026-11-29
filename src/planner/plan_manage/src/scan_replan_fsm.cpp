
#include <plan_manage/scan_replan_fsm.h>
#include <cmath>
#include <cstdlib>

namespace
{
  std::string shellQuote(const std::string &value)
  {
    std::string quoted = "'";
    for (const char c : value)
    {
      if (c == '\'')
        quoted += "'\\''";
      else
        quoted += c;
    }
    quoted += "'";
    return quoted;
  }
} // namespace

namespace scan_planner
{

  void SCANReplanFSM::init(ros::NodeHandle &nh)
  {
    // ==================== 1. 初始化状态与运行标志 ====================
    // 将状态机置于 INIT 状态，清空目标、里程计、重规划失败和执行冻结等
    // 标志，保证节点启动时不会继承未定义的任务状态。
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = ros::Time::now();

    // ==================== 2. 读取 FSM、地图和机身碰撞参数 ====================
    // FSM 参数决定导航模式、局部规划视距、重规划时机和失败保护策略；
    // 地图参数用于发布机器人自身的双圆柱膨胀可视化范围。
    nh.param("fsm/navi_mode", navi_mode_, -1);
    nh.param("fsm/thresh_replan", replan_thresh_, -1.0);
    nh.param("fsm/thresh_no_replan", no_replan_thresh_, -1.0);
    nh.param("fsm/planning_horizon", planning_horizon_, -1.0);
    nh.param("fsm/emergency_time_", emergency_time_, 1.0);
    nh.param("fsm/fail_safe", enable_fail_safe_, true);
    nh.param("fsm/max_replan_fail_count", max_replan_fail_count_, 1000);
    nh.param("grid_map/obstacles_inflation_z_up", self_inflation_z_up_, 0.0);
    nh.param("grid_map/obstacles_inflation_z_down", self_inflation_z_down_, 0.0);
    nh.param("grid_map/double_cylinder_radius", self_double_cylinder_radius_, 0.0);
    nh.param("grid_map/double_cylinder_offset", self_double_cylinder_offset_, 0.0);
    nh.param("grid_map/body_height", body_height_, 0.0);
    nh.param("grid_map/frame_id", self_inflation_frame_id_, std::string("world"));

    // ==================== 3. 加载预设关键点 ====================
    // 仅在多关键点导航模式下读取 tools/keypoint.yaml，并将每个关键点
    // 解析为后续逐段规划使用的三维目标坐标。
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const std::string keypoints_yaml = "\"$(rospack find scan_planner)/../../../tools/keypoint.yaml\"";
      const std::string load_keypoints_cmd =
          "rosparam load " + keypoints_yaml + " " + shellQuote(nh.getNamespace());
      if (std::system(load_keypoints_cmd.c_str()) != 0)
      {
        ROS_ERROR("[SCANReplanFSM] Failed to load keypoints_yaml: tools/keypoint.yaml");
        ros::shutdown();
        return;
      }

      nh.param("fsm/waypoint_num", waypoint_num_, -1);

      if (waypoint_num_ <= 0)
      {
        ROS_ERROR("[SCANReplanFSM] navi_mode=2 requires keypoints_yaml with fsm/waypoint_num and fsm/waypoint{i}_{x,y,z}.");
        ros::shutdown();
        return;
      }
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        nh.param("fsm/waypoint" + to_string(i) + "_x", preset_waypoints_[i](0), -1.0);
        nh.param("fsm/waypoint" + to_string(i) + "_y", preset_waypoints_[i](1), -1.0);
        nh.param("fsm/waypoint" + to_string(i) + "_z", preset_waypoints_[i](2), -1.0);
      }
    }

    // ==================== 4. 初始化规划与可视化模块 ====================
    // 创建 RViz 可视化对象和规划管理器；规划管理器内部进一步初始化
    // GridMap、B 样条优化器以及 A* 搜索器。
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    // ==================== 5. 创建规划与安全检查定时器 ====================
    // 规划状态机以 100 Hz 运行，安全检查以 20 Hz 运行。二者分离可以在
    // 轨迹执行期间持续检查新障碍，而不改变主状态机的时序结构。
    exec_timer_ = nh.createTimer(ros::Duration(0.01), &SCANReplanFSM::execFSMCallback, this);
    safety_timer_ = nh.createTimer(ros::Duration(0.05), &SCANReplanFSM::checkCollisionCallback, this);

    // ==================== 6. 注册状态输入和执行反馈订阅 ====================
    // 里程计提供规划起点、当前执行状态和航向估计；执行冻结反馈用于在
    // 闭环控制器原地调整航向时暂停局部轨迹时间推进。
    std::string body_pose_topic;
    ros::param::param<std::string>("/body_pose_topic", body_pose_topic, std::string("/quad_0/body_pose"));
    odom_sub_ = nh.subscribe(body_pose_topic, 1, &SCANReplanFSM::odometryCallback, this);
    go2_execution_frozen_sub_ = nh.subscribe("/planning/go2_execution_frozen", 10, &SCANReplanFSM::go2ExecutionFrozenCallback, this);

    // ==================== 7. 注册规划结果和调试信息发布器 ====================
    // B 样条消息发送给控制器，DataDisp 和自身膨胀标记用于调试与可视化。
    bspline_pub_ = nh.advertise<scan_planner::Bspline>("/planning/bspline", 10);
    data_disp_pub_ = nh.advertise<scan_planner::DataDisp>("/planning/data_display", 100);
    self_inflation_pub_ = nh.advertise<visualization_msgs::Marker>("self_inflation", 10, true);

    // ==================== 8. 按导航模式注册目标输入 ====================
    // （1）手动模式接收 RViz 单点目标；
    // （2）预设关键点模式等待初始里程计后启动第一段任务；
    // （3）参考路径模式接收外部路径并沿路径进行局部避障。
    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
      goal_sub_ = nh.subscribe("/move_base_simple/goal", 1, &SCANReplanFSM::rvizGoalCallback, this);
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      ros::Duration(1.0).sleep();
      while (ros::ok() && !have_odom_)
        ros::spinOnce();
      planGlobalTrajbyGivenWps();
    }
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = nh.subscribe("/initial_path", 1, &SCANReplanFSM::pathCallback, this);
    else
      cout << "Wrong navi_mode_ value! navi_mode_=" << navi_mode_ << endl;
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    // 显示预设关键点，保存当前关键点序列，并触发第一个关键点的全局参考轨迹生成。
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory to first preset waypoint!");
    }
  }

  void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::PoseStampedConstPtr &msg)
  {
    // 将 RViz 单点目标转换为统一的 Path 消息格式，再交由 waypointCallback 处理。
    if (!msg)
      return;

    // RViz 目标的 z 不作为目标高度；需先由初始机身里程计确定 rviz_goal_height_。
    // 也就是说rviz模式下，目标高度被设置为初始机身高度 rviz_goal_height_。
    if (!rviz_height_ready_)
    {
      ROS_WARN("[SCANReplanFSM] Ignore RViz goal before receiving initial body pose.");
      return;
    }

    nav_msgs::PathPtr path(new nav_msgs::Path);
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void SCANReplanFSM::waypointCallback(const nav_msgs::PathConstPtr &msg)
  {
    // ==================== 1. 校验目标消息 ====================
    // 该回调同时服务于 RViz 单点目标和统一的 Path 消息输入；当前手动目标
    // 模式只使用 poses[0]，因此先检查消息指针和路径容器是否为空。
    if (!msg || msg->poses.empty())
    {
      ROS_WARN_THROTTLE(1.0, "[waypointCallback] Empty waypoint message, ignore.");
      return;
    }

    // ==================== 2. 过滤无效的 RViz 目标 ====================
    // RViz 的 2D 目标可能以负 z 表示“高度未设置”；此类消息直接忽略，
    // 有效目标的 z 统一采用初始机身高度 rviz_goal_height_。
    if (msg->poses[0].pose.position.z < -0.1)
      return;

    // ==================== 3. 设置新任务的起点和触发标志 ====================
    // 保存收到目标时的当前位置并通知 FSM；后续局部规划仍会在执行时
    // 根据最新里程计或当前轨迹状态重新确定边界状态。
    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    // ==================== 4. 构造全局参考轨迹 ====================
    // RViz 目标只提供平面位置，因此使用初始机身高度构造三维目标，
    // 避免未定义 z 值导致参考轨迹出现不合理的垂向运动。
    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    // 若目标处于当前双圆柱膨胀地图的占据区域，则沿全局轨迹寻找可用终点。
    if (success)
      success = adjustGlobalTargetIfOccupied();

    // 发布最终采用的目标点，可能是原始目标，也可能是占据修正后的目标。
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      // ==================== 5. 可视化全局参考轨迹 ====================
      // 以固定时间间隔采样全局多项式轨迹，便于在 RViz 中检查路线是否合理。
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      // ==================== 6. 更新目标状态并切换 FSM ====================
      // 等待目标状态进入 GEN_NEW_TRAJ；执行已有任务时进入 REPLAN_TRAJ，
      // 从而保持在线重规划语义。
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else if (exec_state_ == EXEC_TRAJ)
        changeFSMExecState(REPLAN_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      ROS_ERROR("Unable to generate global trajectory!");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    // ==================== 1. 检查路径点数量并确定终点 ====================
    // 该函数位于 FSM 层，负责将外部路径点交给 Planner Manager，并在
    // 生成成功后更新当前导航目标和 FSM 任务状态。
    if (waypoints.size() < 2)
    {
      ROS_WARN("[planGlobalTrajByWaypoints] Reference path requires at least two points.");
      return false;
    }

    // 最后一个路径点是当前全局任务的终点，其余点作为中间参考点传入。
    end_pt_ = waypoints.back();
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    // ==================== 2. 可视化输入路径点 ====================
    // 在调用规划器前显示所有输入点，便于检查外部路径坐标和点序列是否正确。
    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      ros::Duration(0.001).sleep();
    }

    // ==================== 3. 请求 Planner Manager 生成全局参考轨迹 ====================
    // 以零速度和零加速度作为路径两端边界，生成经过这些路径点的连续
    // 多项式参考轨迹；该轨迹后续用于局部目标选取和局部避障引导。
    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      ROS_ERROR("Unable to generate global trajectory from waypoints!");
      return false;
    }

    // ==================== 4. 修正当前局部地图中被占据的终点 ====================
    // 若终点已经进入感知范围且被双圆柱膨胀地图占据，则沿参考轨迹回退
    // 到最近的安全点，并同步更新全局轨迹时长。
    if (!adjustGlobalTargetIfOccupied())
      return false;

    // ==================== 5. 采样并发布全局路径可视化 ====================
    // 只对全局轨迹进行采样显示，不将这些离散点直接发送给控制器。
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    // ==================== 6. 更新 FSM 的目标状态 ====================
    // 标记已有新目标和新的全局参考轨迹；后续 FSM 根据当前状态进入
    // GEN_NEW_TRAJ 或 REPLAN_TRAJ。
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    // ==================== 1. 检查当前关键点索引 ====================
    // active_waypoints_ 保存当前任务的关键点序列，current_wp_ 指向即将
    // 执行的关键点。索引越界通常意味着任务序列已经结束或状态不一致。
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      ROS_WARN("[navi_mode=%d] No active waypoint to plan.", navi_mode_);
      return false;
    }

    // ==================== 2. 设置当前关键点和规划起点状态 ====================
    // 将当前关键点设为全局参考轨迹终点，并从里程计或上一条局部轨迹中
    // 获取位置、速度和加速度边界，保证切换关键点时轨迹状态尽量连续。
    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    // ==================== 3. 生成当前关键点的全局参考轨迹 ====================
    // 全局轨迹只承担路线引导作用，不直接作为最终执行轨迹；后续局部规划器
    // 将沿该轨迹选取有限视距目标，并根据局部地图进行 B 样条避障优化。
    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      ROS_ERROR("[navi_mode=%d] Unable to generate trajectory to waypoint %d.", navi_mode_, current_wp_ + 1);
      return false;
    }

    // ==================== 4. 检查并修正被占据的目标 ====================
    // 若当前局部地图已经观测到关键点被占据，则沿全局轨迹向后寻找最近的
    // 无碰撞点，并同步截断全局轨迹；找不到安全点时当前关键点规划失败。
    if (!adjustGlobalTargetIfOccupied())
      return false;

    // ==================== 5. 采样和发布全局轨迹可视化 ====================
    // 以固定时间间隔采样全局多项式轨迹，仅用于 RViz 显示和调试，不改变
    // 后续局部 B 样条规划的数据结构。
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    // ==================== 6. 更新任务状态 ====================
    // 当前关键点已有可用全局参考轨迹，通知 FSM 可以进入 GEN_NEW_TRAJ，
    // 并让局部规划器为该关键点生成第一条可执行 B 样条轨迹。
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    ROS_INFO("[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f].",
             navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    // 判断当前导航模式是否由多个预设关键点组成。
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    // ==================== 1. 获取全局轨迹和地图状态 ====================
    // 该函数在全局参考轨迹生成后调用，用于检查终点是否落入当前地图中
    // 的机器人双圆柱膨胀占据区域。
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;

    // 地图尚未准备好或全局轨迹无有效时长时，不执行终点修正，交由后续
    // 规划流程处理当前状态。
    if (!map || duration < 1e-3)
      return true;

    // ==================== 2. 检查全局轨迹终点 ====================
    // 按固定时间间隔估计轨迹采样数量，并使用终点前一个采样点到终点
    // 的水平切线方向作为双圆柱碰撞检测的航向。
    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));

    // 终点无碰撞时保持原始全局轨迹和终点不变。
    if (final_occ <= 0)
      return true;

    // ==================== 3. 沿轨迹反向搜索可用终点 ====================
    // 终点被占据时，从终点向起点逐个检查轨迹采样点。每个采样点均使用
    // 其前一采样点到当前点的切线方向进行航向感知碰撞检查。
    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        // ==================== 4. 截断全局轨迹 ====================
        // 找到最近的无碰撞点后，将其设置为新的全局目标，并同步缩短
        // 全局轨迹时长和进度记录，保证局部目标选取不会继续越过该点。
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        ROS_WARN("[global target] Target [%.2f, %.2f, %.2f] is occupied; use backward collision-free point [%.2f, %.2f, %.2f].",
                 raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    // 整条全局轨迹均无法找到无碰撞终点，当前导航任务不能安全启动。
    ROS_ERROR("[global target] Target is occupied, and no collision-free point was found along the global trajectory.");
    return false;
  }

  void SCANReplanFSM::pathCallback(const nav_msgs::PathConstPtr &msg)
  {
    // ==================== 1. 校验外部路径输入 ====================
    // 参考路径模式由外部模块发布 nav_msgs/Path；消息为空或尚未收到
    // 里程计时无法建立可靠的全局轨迹，因此直接忽略本次输入。
    if (!msg || msg->poses.empty())
    {
      ROS_WARN_THROTTLE(1.0, "[pathCallback] Received empty /initial_path, ignore.");
      return;
    }

    if (!have_odom_)
    {
      ROS_WARN_THROTTLE(1.0, "[pathCallback] No odometry yet, cannot plan global trajectory.");
      return;
    }

    // ==================== 2. 设置任务终点和触发标志 ====================
    // 参考路径的最后一个点作为任务终点。路径高度加上 body_height_，
    // 将外部路径的地面/参考高度转换为机器人机身中心高度。
    trigger_ = true;
    end_pt_ << msg->poses.back().pose.position.x,
        msg->poses.back().pose.position.y,
        msg->poses.back().pose.position.z + body_height_;

    // ==================== 3. 转换并稀疏化路径点 ====================
    // 将每个 PoseStamped 转换为三维关键点，并删除相邻距离小于 0.5 m
    // 的冗余点，降低后续多项式生成和局部目标选取的计算负担。
    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(msg->poses.size());
    constexpr double min_dist = 0.5;
    Eigen::Vector3d last_wp;
    bool first = true;

    for (const auto &pose_stamped : msg->poses)
    {
      Eigen::Vector3d wp;
      wp(0) = pose_stamped.pose.position.x;
      wp(1) = pose_stamped.pose.position.y;
      wp(2) = pose_stamped.pose.position.z + body_height_;

      if (first || (wp - last_wp).norm() >= min_dist)
      {
        waypoints.push_back(wp);
        last_wp = wp;
        first = false;
      }
    }

    // 确保最终任务终点一定包含在关键点序列中，避免因稀疏化误删末端点。
    if ((waypoints.back() - end_pt_).norm() > 1e-6)
      waypoints.push_back(end_pt_);

    // ==================== 4. 生成全局参考轨迹 ====================
    // 将整理后的关键点交给统一接口处理；该接口还负责终点占据修正和
    // 全局路径可视化。
    bool success = planGlobalTrajByWaypoints(waypoints);

    if (success)
    {
      // ==================== 5. 根据当前 FSM 状态触发局部规划 ====================
      // 没有执行任务时生成第一条局部轨迹；已有轨迹执行时请求在线重规划。
      if (exec_state_ == WAIT_TARGET)
      {
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      }
      else if (exec_state_ == EXEC_TRAJ)
      {
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      ROS_INFO("==========================================\n");
    }
    else
    {
      ROS_ERROR("❌ Unable to generate global trajectory!");
    }
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    // 更新机器人位置、速度、姿态和初始高度状态，为规划边界和航向估计提供数据。
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      ROS_INFO("[SCANReplanFSM] Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    publishSelfInflationMarker();
  }

  void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::BoolConstPtr &msg)
  {
    // 接收控制器执行冻结状态，防止规划时间在机器人暂停时继续推进。
    go2_execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    // 根据执行冻结状态修正局部轨迹起始时间，使轨迹时间与实际执行进度保持一致。
    const ros::Time now = ros::Time::now();
    double dt = (now - last_freeze_update_time_).toSec();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.toSec() > 1e-5)
      info->start_time_ += ros::Duration(dt);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    // 从当前里程计姿态提取机器人水平航向角。
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    // 根据轨迹线段水平投影估计航向；水平位移过小时退化为里程计航向。
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    // 发布当前机器人双圆柱膨胀范围，供 RViz 检查碰撞模型和参数设置。
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = ros::Time::now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::Marker::CYLINDER;
    marker.action = visualization_msgs::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = ros::Duration(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_.publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_.publish(marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {
    // 记录状态切换来源并更新当前状态，便于诊断规划失败和重复重规划。

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    // 返回当前状态连续执行次数及状态枚举，用于区分首次规划和重复失败重试。
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    // 将状态枚举转换为可读字符串并输出当前 FSM 状态。
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback(const ros::TimerEvent &e)
  {
    // 状态机定时器的名义周期为 10 ms。每次回调处理当前状态，规划状态下
    // 同步求解，因此求解耗时会影响实际回调间隔。控制器冻结执行时先修正轨迹时间。
    updateLocalTrajTimeFreeze();

    // 每 100 次回调输出一次当前状态及输入就绪情况。
    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      // 收到里程计且任务已触发后，进入等待目标状态。
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      // 目标处理流程置位 have_target_ 后，下次回调开始生成局部轨迹。
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      // 用里程计位置确定起点。旧轨迹有效时可沿用其速度和加速度。
      setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      // 本状态始终使用多项式初值。第一次尝试采用单段五次多项式，
      // 失败后重入同一状态，改用带随机中间点的多项式初值。
      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        // 规划成功后清除连续失败计数，并允许下一次急停发布停止轨迹。
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      // 根据当前执行进度建立新轨迹边界。planFromCurrentTraj() 可在内部
      // 切换初值重试，全部尝试失败时才在这里累计一次失败。
      if (planFromCurrentTraj())
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      // 用起始时间计算局部轨迹的已执行时长，并取该时刻的参考位置。
      // 后续常规重规划的距离阈值均以这个参考位置为准。
      LocalTrajData *info = &planner_manager_->local_data_;
      ros::Time time_now = ros::Time::now();
      double t_cur = (time_now - info->start_time_).toSec();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      // 航点序列模式下，实测位置距当前目标小于 0.5 m 且还有下一个航点时，
      // 提前切换航点。全局参考生成失败时记录失败，随后仍进入 GEN_NEW_TRAJ。
      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          (end_pt_ - odom_pos_).norm() < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      /* && (end_pt_ - pos).norm() < 0.5 */
      // 当前局部轨迹进入最后 10 ms 时，若还有后续航点则切换到该航点，
      // 否则清除当前目标标志并回到 WAIT_TARGET。
      if (t_cur > info->duration_ - 1e-2)
      {
        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
            return;
          }
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // 参考位置已接近任务终点，继续执行现有轨迹。
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // 从本段轨迹起点出发的直线位移仍小于阈值，暂缓滚动重规划。
        // cout << "near start" << endl;
        return;
      }
      else
      {
        // 已达到重规划距离且距任务终点仍较远，下一轮回调更新局部轨迹。
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {

      // 停止标志置位时，在里程计位置发布静止轨迹。本轮结束后清除标志，
      // 后续回调根据实测速度和故障恢复配置决定是否退出急停。
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        // 启用故障恢复且速度低于 0.1 m/s 时，按停止原因选择恢复路径。
        // 允许续任务时重新生成轨迹，连续失败要求停留时清除目标和触发标志。
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          ROS_INFO("Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point.");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    // 执行到公共收尾时检查失败计数，达到阈值则安排急停，再发布诊断消息。
    // 分支中提前 return 时，本轮跳过这两步。
    finishProcess();

    data_disp_.header.stamp = ros::Time::now();
    data_disp_pub_.publish(data_disp_);
  }

  void SCANReplanFSM::finishProcess()
  {
    // 处理连续重规划失败：超过阈值后进入紧急停止并等待新的导航目标。
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      ROS_WARN("Replan failed %d times. Emergency stop and wait for a new target.", replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj()
  {
    // 从当前执行时刻重建规划边界。参考路径模式沿当前 B 样条续接，
    // 目标点模式则先刷新到目标的全局参考轨迹，再生成新的局部轨迹。
    // 根据旧局部轨迹的起始时间计算执行进度，并将取样时刻限制在轨迹时段内。
    LocalTrajData *info = &planner_manager_->local_data_;
    ros::Time time_now = ros::Time::now();
    double t_cur = (time_now - info->start_time_).toSec();
    t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

    //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      // 沿用已有的全局参考轨迹。从正在执行的 B 样条取出位置、速度和加速度，
      // 作为新轨迹的起始条件，使两段轨迹在切换处尽量连续。
      start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
      start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
      start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

      // 首次尝试优先用旧局部轨迹的剩余段构造初值。若有新目标，或规划器
      // 内部要求重新初始化，本次尝试也可直接使用单段五次多项式初值。
      bool success = callReboundReplan(false, false);
      if (!success)
      {
        // 规划失败后先用单段五次多项式重试，再尝试带随机中间点的 minimum-snap 初值。
        success = callReboundReplan(true, false);
        if (!success)
        {
          success = callReboundReplan(true, true);
          if (!success)
            return false;
        }
      }

      return true;
    }

    // RViz 单点目标等非参考路径模式以实测位置为起点，并沿用旧轨迹的速度
    // 和加速度作为起始边界。
    start_pt_ = odom_pos_;
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    // 水平目标方向明确时，若起始水平速度在目标方向上的投影为负，
    // 则将速度和加速度清零，以免新轨迹延续背离目标的运动趋势。
    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    // 从本次起始状态重新生成通往当前目标的多项式参考轨迹，指定全局终点
    // 速度和加速度均为零。新的参考轨迹用于选取局部目标。
    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      ROS_ERROR("[navi_mode=%d] Unable to refresh global trajectory from odom to current target.", navi_mode_);
      return false;
    }

    // 若全局终点被占据，则沿参考轨迹向前段回退，选取空闲点作为新终点。
    // 找不到空闲点时，本次重规划在局部优化前结束。
    if (!adjustGlobalTargetIfOccupied())
      return false;

    // 沿更新后的全局参考选取局部目标并执行局部规划。首次使用单段五次
    // 多项式初值，失败后沿用同一全局参考，改用随机初值重试。
    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    // ==================== 1. 使用里程计建立默认边界状态 ====================
    // 位置和速度首先采用最新里程计，起始加速度默认置零。这样即使当前
    // 没有有效的局部轨迹，新任务也能够从当前机器人状态开始规划。
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    LocalTrajData *info = &planner_manager_->local_data_;
    // ==================== 2. 检查当前局部轨迹是否可用于续接 ====================
    // start_time_ 和 duration_ 均接近零时，说明尚未发布过有效局部轨迹，
    // 保留上面的里程计边界并直接返回。
    if (info->start_time_.toSec() < 1e-5 || info->duration_ <= 1e-5)
      return;

    // ==================== 3. 计算当前轨迹执行时间 ====================
    // 根据系统时钟与局部轨迹起始时间的差值定位当前执行点。若时间明显
    // 超出轨迹生命周期，说明轨迹已经失效，不能再用其导数作为边界状态。
    const double raw_t_cur = (ros::Time::now() - info->start_time_).toSec();
    if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
      return;

    // 将轻微的数值误差裁剪到合法时间区间内。
    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);

    // ==================== 4. 从局部轨迹提取连续状态 ====================
    // 使用当前 B 样条的一阶、二阶导数作为新轨迹的速度和加速度边界，
    // 从而避免重规划时速度和加速度突然跳变。
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    // ==================== 5. 处理背离目标方向的速度 ====================
    // 若当前水平速度与机器人到目标的方向相反，则清零速度和加速度，
    // 避免将明显不利于到达目标的运动状态传给新的局部规划器。
    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::checkCollisionCallback(const ros::TimerEvent &e)
  {
    // 沿待执行轨迹采样，并使用与规划阶段一致的航向感知双圆柱模型检查
    // 新出现的障碍；根据剩余时间选择重规划或紧急停止。
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.toSec() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      if (map->getInflateOccupancy(pos, estimateYawFromSegment(pos, pos_next)))
      {
        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            ROS_WARN("Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    // 获取有限视距局部目标，调用规划管理器完成一次 rebound 规划，
    // 成功后将 B 样条控制点和节点向量封装为 ROS 消息发布。

    // 1. 调用方已设置起始位置、速度和加速度。每次尝试前重新选取
    // 局部目标，将目标位置和速度作为本次优化的终端条件。
    getLocalTarget();

    // 2. 新目标或调用方显式请求均会启用多项式初始化。规划器也可根据
    // 首次调用或内部回退条件启用该方式。进入多项式分支后，
    // flag_randomPolyTraj 决定采用单段五次多项式还是带随机中间点的 minimum-snap 初值。
    bool plan_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    // 本次尝试已消费新目标标志，无论成功与否均复位。重试时由调用方指定初始化方式。
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success)
    {

      // 3. 读取规划器保存的三次位置 B 样条，连同起始时间和轨迹编号一起发布。
      // 控制器据此恢复轨迹，并按当前执行进度求值。
      auto info = &planner_manager_->local_data_;

      /* publish traj */
      scan_planner::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      // 控制点矩阵的每一列对应一个三维控制点，按原顺序写入消息。
      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      // 保留优化后 B 样条的完整节点向量，包括各节点之间的时间间隔。
      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      // 将轨迹发送到 /planning/bspline 供控制器执行，并刷新 RViz 中的轨迹。
      bspline_pub_.publish(bspline);

      visualization_->displayOptimalTraj(info->position_traj_, 0);
    }

    // 规划失败时跳过发布，由调用方根据返回值决定是否重试。
    return plan_success;
  }

  bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {
    // 请求规划管理器生成静止轨迹，并按正常 B 样条消息格式发布给控制器。

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_.publish(bspline);

    return true;
  }

  void SCANReplanFSM::getLocalTarget()
  {
    // 本函数在全局参考轨迹上投影当前起点，并沿路线前进 planning_horizon 得到局部目标；
    // 若目标被占据，则在参考轨迹附近寻找可用替代点。
    // 选定的位置和速度分别写入 local_target_pt_ 和 local_target_vel_，
    // 作为 reboundReplan() 的终端条件。

    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    const double duration = planner_manager_->global_data_.global_duration_;
    // 按最大速度估算走完前视距离所需的时间，将其分成 20 份作为采样步长。
    // 最大速度接近零时使用 0.01 s，步长也以 0.01 s 为下限。
    double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    // 1. 搜索与本次规划起点 start_pt_ 三维距离最近的参考采样点。
    // t_proj 是该采样点在全局参考轨迹上的时间，用于确定前视搜索的起点。
    double t_proj = 0.0;
    double min_dist_to_start = 9999.0;
    for (double t = 0.0; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist_to_start = (pos_t - start_pt_).norm();
      if (dist_to_start < min_dist_to_start)
      {
        min_dist_to_start = dist_to_start;
        t_proj = t;
      }
    }

    // 2. 从 t_proj 沿参考轨迹累加相邻采样点的间距，取累计距离首次达到
    // planning_horizon_ 的采样点。若未达到前视距离，则使用全局终点及其时刻。
    double target_t = duration;
    double total_dist = 0.0;
    bool target_found = false;
    Eigen::Vector3d prev_pos = planner_manager_->global_data_.getPosition(t_proj);
    local_target_pt_ = end_pt_;

    for (double t = t_proj; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      total_dist += (pos_t - prev_pos).norm();
      if (total_dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        target_found = true;
        break;
      }
      prev_pos = pos_t;
    }
    // 记录占据检查前所选目标的参考时刻。替换目标后只更新本次使用的 target_t。
    planner_manager_->global_data_.last_progress_time_ = target_found ? target_t : duration;

    // 3. 以里程计位置指向候选点的水平朝向估计航向，水平位移过小时沿用
    // 里程计航向。按该航向检查双圆柱模型的前后两个圆柱中心。
    // 查询结果为 0 时接受候选点。占据或超出地图范围均触发替代搜索。
    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      // 按相对 target_t 的时间偏移逐步扩大搜索范围。同一偏移量先查前方，
      // 再查后方。搜索限制在 t_proj 到全局参考轨迹终点之间。
      for (double dt = 0.0; dt <= planner_manager_->global_data_.global_duration_; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= planner_manager_->global_data_.global_duration_)
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, t_proj))
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        ROS_WARN_THROTTLE(1.0, "Local target in collision, adjusted to a nearby collision-free point.");
        target_t = adjusted_t;
      }
      else
      {
        // 保留原候选点和时刻，由后续局部规划判断能否生成可行轨迹。
        ROS_WARN_THROTTLE(1.0, "Local target in collision and no nearby collision-free target was found.");
      }
    }

    // 4. 用最大速度下的估算制动距离 v_max² / (2 a_max) 判断是否给定零终速。
    // 比较量是局部目标到全局终点的直线距离。距离达到阈值时，使用所选时刻
    // 的参考速度，并在保持方向的同时将速度大小限制在 max_vel 以内。
    if ((end_pt_ - local_target_pt_).norm() < (max_vel * max_vel) / (2 * max_acc))
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }
  }

} // namespace scan_planner
