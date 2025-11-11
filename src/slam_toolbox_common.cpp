/*
 * slam_toolbox
 * Copyright Work Modifications (c) 2018, Simbe Robotics, Inc.
 * Copyright Work Modifications (c) 2019, Samsung Research America
 *
 * THE WORK (AS DEFINED BELOW) IS PROVIDED UNDER THE TERMS OF THIS CREATIVE
 * COMMONS PUBLIC LICENSE ("CCPL" OR "LICENSE"). THE WORK IS PROTECTED BY
 * COPYRIGHT AND/OR OTHER APPLICABLE LAW. ANY USE OF THE WORK OTHER THAN AS
 * AUTHORIZED UNDER THIS LICENSE OR COPYRIGHT LAW IS PROHIBITED.
 *
 * BY EXERCISING ANY RIGHTS TO THE WORK PROVIDED HERE, YOU ACCEPT AND AGREE TO
 * BE BOUND BY THE TERMS OF THIS LICENSE. THE LICENSOR GRANTS YOU THE RIGHTS
 * CONTAINED HERE IN CONSIDERATION OF YOUR ACCEPTANCE OF SUCH TERMS AND
 * CONDITIONS.
 *
 */

/* Author: Steven Macenski */
#include <memory>
#include <vector>
#include <string>
#include <chrono>
#include "slam_toolbox/slam_toolbox_common.hpp"
#include "slam_toolbox/serialization.hpp"

namespace slam_toolbox
{

/*****************************************************************************/
SlamToolbox::SlamToolbox()
: SlamToolbox(rclcpp::NodeOptions())
/*****************************************************************************/
{
}

/*****************************************************************************/
SlamToolbox::SlamToolbox(rclcpp::NodeOptions options)
: Node("slam_toolbox", "", options),
  solver_loader_("slam_toolbox", "karto::ScanSolver"),
  processor_type_(PROCESS),
  first_measurement_(true),
  process_near_pose_(nullptr),
  transform_timeout_(rclcpp::Duration::from_seconds(0.5)),
  minimum_time_interval_(std::chrono::nanoseconds(0))
/*****************************************************************************/
{
  smapper_ = std::make_unique<mapper_utils::SMapper>();
  dataset_ = std::make_unique<Dataset>();
}

/*****************************************************************************/
void SlamToolbox::configure()
/*****************************************************************************/
{
  setParams();
  setROSInterfaces();
  setSolver();

  laser_assistant_ = std::make_unique<laser_utils::LaserAssistant>(
    shared_from_this(), tf_.get(), base_frame_);
  pose_helper_ = std::make_unique<pose_utils::GetPoseHelper>(
    tf_.get(), base_frame_, odom_frame_);
  scan_holder_ = std::make_unique<laser_utils::ScanHolder>(lasers_);
  if (use_map_saver_) {
    map_saver_ = std::make_unique<map_saver::MapSaver>(shared_from_this(),
        map_name_);
  }
  closure_assistant_ =
    std::make_unique<loop_closure_assistant::LoopClosureAssistant>(
    shared_from_this(), smapper_->getMapper(), scan_holder_.get(),
    state_, processor_type_);
  reprocessing_transform_.setIdentity();

  double transform_publish_period = 0.05;
  transform_publish_period =
    this->declare_parameter("transform_publish_period",
      transform_publish_period);
  threads_.push_back(std::make_unique<boost::thread>(
      boost::bind(&SlamToolbox::publishTransformLoop,
      this, transform_publish_period)));
  threads_.push_back(std::make_unique<boost::thread>(
      boost::bind(&SlamToolbox::publishVisualizations, this)));
}

/*****************************************************************************/
SlamToolbox::~SlamToolbox()
/*****************************************************************************/
{
  for (int i = 0; i != threads_.size(); i++) {
    threads_[i]->join();
  }

  smapper_.reset();
  dataset_.reset();
  closure_assistant_.reset();
  map_saver_.reset();
  pose_helper_.reset();
  laser_assistant_.reset();
  scan_holder_.reset();
  solver_.reset();
}

/*****************************************************************************/
void SlamToolbox::setSolver()
/*****************************************************************************/
{
  // Set solver to be used in loop closure
  std::string solver_plugin = std::string("solver_plugins::CeresSolver");
  solver_plugin = this->declare_parameter("solver_plugin", solver_plugin);

  try {
    solver_ = solver_loader_.createSharedInstance(solver_plugin);
    RCLCPP_INFO(get_logger(), "Using solver plugin %s",
      solver_plugin.c_str());
    solver_->Configure(shared_from_this());
  } catch (const pluginlib::PluginlibException & ex) {
    RCLCPP_FATAL(get_logger(), "Failed to create %s, is it "
      "registered and built? Exception: %s.", solver_plugin.c_str(), ex.what());
    exit(1);
  }
  smapper_->getMapper()->SetScanSolver(solver_.get());
}

/*****************************************************************************/
void SlamToolbox::setParams()
/*****************************************************************************/
{
  map_to_odom_.setIdentity();
  odom_frame_ = std::string("odom");
  odom_frame_ = this->declare_parameter("odom_frame", odom_frame_);

  map_frame_ = std::string("map");
  map_frame_ = this->declare_parameter("map_frame", map_frame_);

  base_frame_ = std::string("base_footprint");
  base_frame_ = this->declare_parameter("base_frame", base_frame_);

  resolution_ = 0.05;
  resolution_ = this->declare_parameter("resolution", resolution_);
  if (resolution_ <= 0.0) {
    RCLCPP_WARN(this->get_logger(),
      "You've set resolution of map to be zero or negative,"
      "this isn't allowed so it will be set to default value 0.05.");
    resolution_ = 0.05;
  }
  map_name_ = std::string("/map");
  map_name_ = this->declare_parameter("map_name", map_name_);

  use_map_saver_ = true;
  use_map_saver_ = this->declare_parameter("use_map_saver", use_map_saver_);

  scan_topic_ = std::string("/scan");
  scan_topic_ = this->declare_parameter("scan_topic", scan_topic_);

  scan_queue_size_ = 1.0;
  scan_queue_size_ = this->declare_parameter("scan_queue_size", scan_queue_size_);

  throttle_scans_ = 1;
  throttle_scans_ = this->declare_parameter("throttle_scans", throttle_scans_);
  if (throttle_scans_ == 0) {
    RCLCPP_WARN(this->get_logger(),
      "You've set throttle_scans to be zero,"
      "this isn't allowed so it will be set to default value 1.");
    throttle_scans_ = 1;
  }
  position_covariance_scale_ = 1.0;
  position_covariance_scale_ = this->declare_parameter("position_covariance_scale", position_covariance_scale_);

  yaw_covariance_scale_ = 1.0;
  yaw_covariance_scale_ = this->declare_parameter("yaw_covariance_scale", yaw_covariance_scale_);

  enable_interactive_mode_ = false;
  enable_interactive_mode_ = this->declare_parameter("enable_interactive_mode",
      enable_interactive_mode_);

  restamp_tf_ = false;
  if (!this->has_parameter("restamp_tf")) {
    this->declare_parameter("restamp_tf", restamp_tf_);
  }
  restamp_tf_ = this->get_parameter("restamp_tf").as_bool();

  double tmp_val = 0.5;
  tmp_val = this->declare_parameter("transform_timeout", tmp_val);
  transform_timeout_ = rclcpp::Duration::from_seconds(tmp_val);
  tmp_val = this->declare_parameter("minimum_time_interval", tmp_val);
  minimum_time_interval_ = rclcpp::Duration::from_seconds(tmp_val);

  bool debug = false;
  debug = this->declare_parameter("debug_logging", debug);
  if (debug) {
    rcutils_ret_t rtn = rcutils_logging_set_logger_level("logger_name",
        RCUTILS_LOG_SEVERITY_DEBUG);
  }

  smapper_->configure(shared_from_this());
  this->declare_parameter("paused_new_measurements",rclcpp::ParameterType::PARAMETER_BOOL);
  this->set_parameter({"paused_new_measurements", false});
}

/*****************************************************************************/
void SlamToolbox::setROSInterfaces()
/*****************************************************************************/
{
  double tmp_val = 30.;
  tmp_val = this->declare_parameter("tf_buffer_duration", tmp_val);
  tf_ = std::make_unique<tf2_ros::Buffer>(this->get_clock(),
      tf2::durationFromSec(tmp_val));
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    get_node_base_interface(),
    get_node_timers_interface());
  tf_->setCreateTimerInterface(timer_interface);
  tfL_ = std::make_unique<tf2_ros::TransformListener>(*tf_);
  tfB_ = std::make_unique<tf2_ros::TransformBroadcaster>(shared_from_this());

  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "pose", 10);
  sst_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    map_name_, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  sstm_ = this->create_publisher<nav_msgs::msg::MapMetaData>(
    map_name_ + "_metadata",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  ssMap_ = this->create_service<nav_msgs::srv::GetMap>("slam_toolbox/dynamic_map",
      std::bind(&SlamToolbox::mapCallback, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3));
  ssPauseMeasurements_ = this->create_service<slam_toolbox::srv::Pause>(
    "slam_toolbox/pause_new_measurements",
    std::bind(&SlamToolbox::pauseNewMeasurementsCallback,
    this, std::placeholders::_1,
    std::placeholders::_2, std::placeholders::_3));
  ssSerialize_ = this->create_service<slam_toolbox::srv::SerializePoseGraph>(
    "slam_toolbox/serialize_map",
    std::bind(&SlamToolbox::serializePoseGraphCallback, this,
    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  ssDesserialize_ = this->create_service<slam_toolbox::srv::DeserializePoseGraph>(
    "slam_toolbox/deserialize_map",
    std::bind(&SlamToolbox::deserializePoseGraphCallback, this,
    std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  scan_filter_sub_ =
    std::make_unique<message_filters::Subscriber<sensor_msgs::msg::LaserScan>>(
    shared_from_this().get(), scan_topic_, rmw_qos_profile_sensor_data);
  scan_filter_ =
    std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>>(
    *scan_filter_sub_, *tf_, odom_frame_, scan_queue_size_, shared_from_this(),
    tf2::durationFromSec(transform_timeout_.seconds()));
  scan_filter_->registerCallback(
    std::bind(&SlamToolbox::laserCallback, this, std::placeholders::_1));
}

/*****************************************************************************/
void SlamToolbox::publishTransformLoop(
  const double & transform_publish_period)
/*****************************************************************************/
{
  if (transform_publish_period == 0) {
    return;
  }

  rclcpp::Rate r(1.0 / transform_publish_period);
  while (rclcpp::ok()) {
    {
      boost::mutex::scoped_lock lock(map_to_odom_mutex_);
      rclcpp::Time scan_timestamp = scan_header.stamp;
      // Avoid publishing tf with initial 0.0 scan timestamp
      if (scan_timestamp.seconds() > 0.0 && !scan_header.frame_id.empty()) {
        geometry_msgs::msg::TransformStamped msg;
        msg.transform = tf2::toMsg(map_to_odom_);
        msg.child_frame_id = odom_frame_;
        msg.header.frame_id = map_frame_;
        if (restamp_tf_) {
          msg.header.stamp = now() + transform_timeout_;
        } else {
          msg.header.stamp = scan_timestamp + transform_timeout_;
        }
        tfB_->sendTransform(msg);
      }
    }
    r.sleep();
  }
}

/*****************************************************************************/
void SlamToolbox::publishVisualizations()
/*****************************************************************************/
{
  nav_msgs::msg::OccupancyGrid & og = map_.map;
  og.info.resolution = resolution_;
  og.info.origin.position.x = 0.0;
  og.info.origin.position.y = 0.0;
  og.info.origin.position.z = 0.0;
  og.info.origin.orientation.x = 0.0;
  og.info.origin.orientation.y = 0.0;
  og.info.origin.orientation.z = 0.0;
  og.info.origin.orientation.w = 1.0;
  og.header.frame_id = map_frame_;

  double map_update_interval = 10;
  map_update_interval = this->declare_parameter("map_update_interval",
      map_update_interval);
  rclcpp::Rate r(1.0 / map_update_interval);

  while (rclcpp::ok()) {
    updateMap();
    if (!isPaused(VISUALIZING_GRAPH)) {
      boost::mutex::scoped_lock lock(smapper_mutex_);
      closure_assistant_->publishGraph();
    }
    r.sleep();
  }
}

/*****************************************************************************/
void SlamToolbox::loadPoseGraphByParams()
/*****************************************************************************/
{
  std::string filename;
  geometry_msgs::msg::Pose2D pose;
  bool dock = false;
  if (shouldStartWithPoseGraph(filename, pose, dock)) {
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req =
      std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Request>();
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp =
      std::make_shared<slam_toolbox::srv::DeserializePoseGraph::Response>();
    req->initial_pose = pose;
    req->filename = filename;
    if (dock) {
      req->match_type =
        slam_toolbox::srv::DeserializePoseGraph::Request::START_AT_FIRST_NODE;
    } else {
      req->match_type =
        slam_toolbox::srv::DeserializePoseGraph::Request::START_AT_GIVEN_POSE;
    }

    deserializePoseGraphCallback(nullptr, req, resp);
  }
}

/*****************************************************************************/
bool SlamToolbox::shouldStartWithPoseGraph(
  std::string & filename,
  geometry_msgs::msg::Pose2D & pose, bool & start_at_dock)
/*****************************************************************************/
{
  // if given a map to load at run time, do it.
  this->declare_parameter("map_file_name", std::string(""));
  auto map_start_pose = this->declare_parameter("map_start_pose",rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  auto map_start_at_dock = this->declare_parameter("map_start_at_dock",rclcpp::ParameterType::PARAMETER_BOOL);
  filename = this->get_parameter("map_file_name").as_string();
  if (!filename.empty()) {
    std::vector<double> read_pose;
    if (map_start_pose.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      read_pose = map_start_pose.get<std::vector<double>>();
      start_at_dock = false;
      if (read_pose.size() != 3) {
        RCLCPP_ERROR(get_logger(), "LocalizationSlamToolbox: Incorrect "
          "number of arguments for map starting pose. Must be in format: "
          "[x, y, theta]. Starting at the origin");
        pose.x = 0.;
        pose.y = 0.;
        pose.theta = 0.;
      } else {
        pose.x = read_pose[0];
        pose.y = read_pose[1];
        pose.theta = read_pose[2];
      }
    } else if (map_start_at_dock.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      start_at_dock = map_start_at_dock.get<bool>();
    } else {
      RCLCPP_ERROR(get_logger(), "LocalizationSlamToolbox: Map starting "
          "pose not specified. Set either map_start_pose or map_start_at_dock.");
      return false;
    }

    return true;
  }

  return false;
}

/*****************************************************************************/
LaserRangeFinder * SlamToolbox::getLaser(
  const
  sensor_msgs::msg::LaserScan::ConstSharedPtr & scan)
/*****************************************************************************/
{
  const std::string & frame = scan->header.frame_id;
  if (lasers_.find(frame) == lasers_.end()) {
    try {
      lasers_[frame] = laser_assistant_->toLaserMetadata(*scan);
      dataset_->Add(lasers_[frame].getLaser(), true);
    } catch (tf2::TransformException & e) {
      RCLCPP_ERROR(get_logger(), "Failed to compute laser pose, "
        "aborting initialization (%s)", e.what());
      return nullptr;
    }
  }

  return lasers_[frame].getLaser();
}

/*****************************************************************************/
/**
 * @brief 맵 업데이트 및 발행 함수
 * @return 성공하면 true, 실패하면 false
 *
 * ## 이 함수가 하는 일:
 * 1. 모든 스캔 데이터로부터 OccupancyGrid 맵 생성
 * 2. 생성된 맵을 ROS 토픽으로 발행
 *
 * ## OccupancyGrid란?
 * - 2D 그리드 맵 (격자 지도)
 * - 각 셀(픽셀)의 값:
 *   * 0: 빈 공간 (로봇이 지나갈 수 있음)
 *   * 100: 장애물 (벽, 물체 등)
 *   * -1: 미지의 영역 (아직 탐색 안 함)
 * - 경로 계획(Path Planning)에 사용됨
 *
 * ## 최적화:
 * - 구독자가 없으면 맵을 생성하지 않음 (CPU 절약)
 * - 백그라운드 스레드에서 주기적으로 호출됨 (map_update_interval)
 */
bool SlamToolbox::updateMap()
/*****************************************************************************/
{
  // ========== 1. 구독자 확인 (최적화) ==========
  // 아무도 맵을 구독하지 않으면 생성할 필요 없음
  if (sst_->get_subscription_count() == 0) {
    return true;  // 성공으로 처리
  }

  // ========== 2. 맵 생성 (임계 영역) ==========
  // smapper_mutex_: 맵을 생성하는 동안 새 스캔이 추가되지 않도록 보호
  boost::mutex::scoped_lock lock(smapper_mutex_);

  // 모든 처리된 스캔들로부터 OccupancyGrid 생성
  // resolution_: 맵 해상도 (예: 0.05 = 5cm/픽셀)
  OccupancyGrid * occ_grid = smapper_->getOccupancyGrid(resolution_);
  if (!occ_grid) {
    // 맵 생성 실패 (스캔이 없거나, 메모리 부족 등)
    return false;
  }

  // ========== 3. Karto 맵을 ROS 맵으로 변환 ==========
  // Karto의 내부 형식 -> ROS nav_msgs::OccupancyGrid 메시지 형식
  vis_utils::toNavMap(occ_grid, map_.map);

  // ========== 4. 맵 발행 ==========
  // 마지막 스캔의 타임스탬프를 맵에 설정
  map_.map.header.stamp = scan_header.stamp;

  // OccupancyGrid 맵 발행 - 주 토픽
  // 경로 계획, 시각화 등에 사용됨
  sst_->publish(
    std::move(std::make_unique<nav_msgs::msg::OccupancyGrid>(map_.map)));

  // MapMetaData 발행 - 맵의 메타 정보 (크기, 해상도, 원점 등)
  sstm_->publish(
    std::move(std::make_unique<nav_msgs::msg::MapMetaData>(map_.map.info)));

  // ========== 5. 메모리 정리 ==========
  delete occ_grid;
  occ_grid = nullptr;

  return true;
}

/*****************************************************************************/
tf2::Stamped<tf2::Transform> SlamToolbox::setTransformFromPoses(
  const Pose2 & corrected_pose,
  const Pose2 & odom_pose,
  const rclcpp::Time & t,
  const bool & update_reprocessing_transform)
/*****************************************************************************/
{
  // Compute the map->odom transform
  tf2::Stamped<tf2::Transform> odom_to_map;
  tf2::Quaternion q(0., 0., 0., 1.0);
  q.setRPY(0., 0., corrected_pose.GetHeading());
  tf2::Stamped<tf2::Transform> base_to_map(
    tf2::Transform(q, tf2::Vector3(corrected_pose.GetX(),
    corrected_pose.GetY(), 0.0)).inverse(), tf2_ros::fromMsg(t), base_frame_);
  try {
    geometry_msgs::msg::TransformStamped base_to_map_msg, odom_to_map_msg;

    // https://github.com/ros2/geometry2/issues/176
    // not working for some reason...
    // base_to_map_msg = tf2::toMsg(base_to_map);
    base_to_map_msg.header.stamp = tf2_ros::toMsg(base_to_map.stamp_);
    base_to_map_msg.header.frame_id = base_to_map.frame_id_;
    base_to_map_msg.transform.translation.x = base_to_map.getOrigin().getX();
    base_to_map_msg.transform.translation.y = base_to_map.getOrigin().getY();
    base_to_map_msg.transform.translation.z = base_to_map.getOrigin().getZ();
    base_to_map_msg.transform.rotation = tf2::toMsg(base_to_map.getRotation());

    odom_to_map_msg = tf_->transform(base_to_map_msg, odom_frame_);
    tf2::fromMsg(odom_to_map_msg, odom_to_map);
  } catch (tf2::TransformException & e) {
    RCLCPP_ERROR(get_logger(), "Transform from base_link to odom failed: %s",
      e.what());
    return odom_to_map;
  }

  // if we're continuing a previous session, we need to
  // estimate the homogenous transformation between the old and new
  // odometry frames and transform the new session
  // into the older session's frame
  if (update_reprocessing_transform) {
    tf2::Transform odom_to_base_serialized = base_to_map.inverse();
    tf2::Quaternion q1(0., 0., 0., 1.0);
    q1.setRPY(0., 0., tf2::getYaw(odom_to_base_serialized.getRotation()));
    odom_to_base_serialized.setRotation(q1);
    tf2::Transform odom_to_base_current = smapper_->toTfPose(odom_pose);
    reprocessing_transform_ =
      odom_to_base_serialized * odom_to_base_current.inverse();
  }

  // set map to odom for our transformation thread to publish
  boost::mutex::scoped_lock lock(map_to_odom_mutex_);
  map_to_odom_ = tf2::Transform(tf2::Quaternion(odom_to_map.getRotation() ),
      tf2::Vector3(odom_to_map.getOrigin() ) ).inverse();

  return odom_to_map;
}

/*****************************************************************************/
/**
 * @brief LocalizedRangeScan 객체 생성 함수
 * @param laser 레이저 센서 객체
 * @param scan ROS 레이저 스캔 메시지
 * @param odom_pose Odometry로부터 얻은 로봇 위치
 * @return 생성된 LocalizedRangeScan 포인터
 *
 * ## LocalizedRangeScan이란?
 * - 레이저 스캔 데이터 + 로봇 위치를 결합한 객체
 * - Karto SLAM 라이브러리가 처리할 수 있는 형식
 *
 * ## 이 함수가 하는 일:
 * 1. ROS 스캔 메시지를 Karto 형식(double 벡터)으로 변환
 * 2. 재처리 변환 적용 (이전 세션과 연결 시)
 * 3. LocalizedRangeScan 객체 생성 및 초기화
 *
 * ## OdometricPose vs CorrectedPose:
 * - OdometricPose: Odometry가 제공한 원본 위치 (오차 포함)
 * - CorrectedPose: SLAM이 보정한 위치 (처음에는 동일, 나중에 업데이트)
 */
LocalizedRangeScan * SlamToolbox::getLocalizedRangeScan(
  LaserRangeFinder * laser,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  // ========== 1. 스캔 데이터 변환 ==========
  // ROS LaserScan -> Karto가 사용하는 double 벡터로 변환
  // readings: 각 레이저 빔의 거리 측정값 배열
  // isInverted(): 레이저가 뒤집혀 있는지 (센서 장착 방향에 따라)
  std::vector<kt_double> readings = laser_utils::scanToReadings(
    *scan, lasers_[scan->header.frame_id].isInverted());

  // ========== 2. 재처리 변환 적용 ==========
  // 재처리 변환(reprocessing_transform_)이란?
  // - 이전 세션과 새 세션의 odometry 프레임이 다를 때 사용
  // - 예: 로봇을 껐다 켜면 odom이 (0, 0)으로 리셋되는데,
  //   이전 맵과 연결하려면 좌표계를 맞춰야 함
  //
  // 변환 순서:
  // 1. Karto Pose2 -> TF Transform (toTfPose)
  // 2. 재처리 변환 곱하기 (행렬 곱셈)
  // 3. TF Transform -> Karto Pose2 (toKartoPose)
  tf2::Transform pose_original = smapper_->toTfPose(odom_pose);
  tf2::Transform tf_pose_transformed = reprocessing_transform_ * pose_original;
  Pose2 transformed_pose = smapper_->toKartoPose(tf_pose_transformed);

  // ========== 3. LocalizedRangeScan 생성 ==========
  // 레이저 이름과 거리 측정값으로 객체 생성
  LocalizedRangeScan * range_scan = new LocalizedRangeScan(
    laser->GetName(), readings);

  // Odometry 위치 설정
  range_scan->SetOdometricPose(transformed_pose);

  // 보정된 위치도 처음에는 Odometry 위치와 동일
  // 나중에 스캔 매칭이 성공하면 SLAM이 이 값을 업데이트함
  range_scan->SetCorrectedPose(transformed_pose);

  // 타임스탬프 설정 (초 단위)
  range_scan->SetTime(rclcpp::Time(scan->header.stamp).nanoseconds()/1.e9);

  return range_scan;
}

/*****************************************************************************/
/**
 * @brief 스캔 처리 여부를 판단하는 필터 함수
 * @param scan 레이저 스캔 메시지
 * @param pose 현재 로봇 위치
 * @return true면 이 스캔을 처리, false면 건너뜀
 *
 * ## 왜 모든 스캔을 처리하지 않나?
 * 레이저 스캔은 초당 10~40회 정도 들어오지만, 모든 스캔을 처리하면:
 * - 연산량이 너무 많아짐 (CPU 부하)
 * - 로봇이 거의 안 움직였는데 새 노드를 추가하면 비효율적
 * - 비슷한 위치의 스캔들이 중복되어 맵 품질 저하
 *
 * ## 스캔을 처리하는 조건 (모두 만족해야 함):
 * 1. 첫 번째 스캔이거나
 * 2. 일시정지 상태가 아니고
 * 3. throttle 조건을 만족하고
 * 4. 충분한 시간이 지났고
 * 5. 로봇이 충분히 움직였을 때
 */
bool SlamToolbox::shouldProcessScan(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  const Pose2 & pose)
/*****************************************************************************/
{
  // ===== static 변수들 (함수가 끝나도 값이 유지됨) =====
  static Pose2 last_pose;  // 마지막으로 처리한 스캔의 위치
  static rclcpp::Time last_scan_time = rclcpp::Time(0.);  // 마지막 처리 시간
  // 최소 이동 거리의 제곱 (제곱근 계산을 피해 성능 향상)
  static double min_dist2 =
    smapper_->getMapper()->getParamMinimumTravelDistance() *
    smapper_->getMapper()->getParamMinimumTravelDistance();
  static int scan_ctr = 0;  // 받은 스캔 개수 카운터
  scan_ctr++;  // 스캔을 받을 때마다 증가

  // ========== 1. 첫 번째 측정 체크 ==========
  // 첫 스캔은 무조건 처리해야 SLAM이 시작됨
  if (first_measurement_) {
    last_scan_time = scan->header.stamp;
    last_pose = pose;
    first_measurement_ = false;  // 플래그 해제
    return true;  // 무조건 처리!
  }

  // ========== 2. 일시정지 상태 체크 ==========
  // 사용자가 일시정지를 요청했으면 새 스캔을 받지 않음
  // 예: 맵 저장 중, 루프 클로저 최적화 중 등
  if (isPaused(NEW_MEASUREMENTS)) {
    return false;  // 건너뜀
  }

  // ========== 3. Throttle 체크 ==========
  // throttle_scans_: N개 중 1개만 처리
  // 예: throttle_scans_=2 이면 2개 중 1개만 처리 (50%)
  //     throttle_scans_=3 이면 3개 중 1개만 처리 (33%)
  if ((scan_ctr % throttle_scans_) != 0) {
    return false;  // 건너뜀
  }

  // ========== 4. 시간 간격 체크 ==========
  // minimum_time_interval_: 최소 시간 간격
  // 너무 빠르게 스캔을 처리하면 연산 낭비
  if (rclcpp::Time(scan->header.stamp) - last_scan_time < minimum_time_interval_) {
    return false;  // 건너뜀
  }

  // ========== 5. 이동 거리 체크 (가장 중요!) ==========
  // 로봇이 충분히 움직였는지 확인
  // SquaredDistance: 두 위치 사이의 거리의 제곱
  // (제곱근 계산 없이 빠르게 비교 가능)
  const double dist2 = last_pose.SquaredDistance(pose);

  // 0.8 * min_dist2: 10% 여유를 둠 (보정 오차 고려)
  // scan_ctr < 5: 처음 5개 스캔은 거리 체크 생략
  //   (초기에는 맵이 없어서 위치 추정이 부정확할 수 있음)
  if (dist2 < 0.8 * min_dist2 || scan_ctr < 5) {
    return false;  // 충분히 움직이지 않았으면 건너뜀
  }

  // ========== 모든 조건을 통과! 이 스캔을 처리 ==========
  last_pose = pose;  // 현재 위치 저장
  last_scan_time = scan->header.stamp;  // 현재 시간 저장

  return true;  // 처리하자!
}

/*****************************************************************************/
LocalizedRangeScan * SlamToolbox::addScan(
  LaserRangeFinder * laser,
  PosedScan & scan_w_pose)
/*****************************************************************************/
{
  return addScan(laser, scan_w_pose.scan, scan_w_pose.pose);
}

/*****************************************************************************/
/**
 * @brief 스캔을 맵에 추가하는 핵심 함수 - SLAM 알고리즘의 심장부!
 * @param laser 레이저 센서 객체
 * @param scan 레이저 스캔 데이터
 * @param odom_pose Odometry로부터 얻은 로봇 위치
 * @return 처리된 LocalizedRangeScan (실패 시 nullptr)
 *
 * ## 이 함수가 하는 일:
 * 1. 스캔 + 위치를 결합한 LocalizedRangeScan 생성
 * 2. 처리 모드에 따라 SLAM 알고리즘 실행
 * 3. 성공하면 포즈 그래프에 추가 및 변환 업데이트
 *
 * ## 처리 모드 (processor_type_):
 * - PROCESS: 일반 모드 - 스캔 매칭과 루프 클로저 수행
 * - PROCESS_FIRST_NODE: 저장된 맵의 첫 노드와 매칭
 * - PROCESS_NEAR_REGION: 지정된 위치 근처 노드들과 매칭
 */
LocalizedRangeScan * SlamToolbox::addScan(
  LaserRangeFinder * laser,
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
  Pose2 & odom_pose)
/*****************************************************************************/
{
  // ========== 1. LocalizedRangeScan 생성 ==========
  // 스캔 데이터와 위치 정보를 결합한 객체 생성
  // Karto 라이브러리가 처리할 수 있는 형식으로 변환
  LocalizedRangeScan * range_scan = getLocalizedRangeScan(
    laser, scan, odom_pose);

  // ========== 2. SLAM 알고리즘 실행 (임계 영역) ==========
  // smapper_mutex_: 여러 스레드가 동시에 맵을 수정하지 못하도록 보호
  boost::mutex::scoped_lock lock(smapper_mutex_);

  bool processed = false;  // 스캔 처리 성공 여부
  bool update_reprocessing_transform = false;  // 재처리 변환 업데이트 필요 여부

  // covariance: 위치 불확실성을 나타내는 공분산 행렬
  // 스캔 매칭의 품질에 따라 SLAM 알고리즘이 계산함
  Matrix3 covariance;
  covariance.SetToIdentity();  // 단위 행렬로 초기화

  // ========== 처리 모드에 따른 분기 ==========

  if (processor_type_ == PROCESS) {
    // ===== 일반 처리 모드 =====
    // Process(): Karto의 핵심 SLAM 함수
    // - 스캔 매칭: 현재 스캔을 기존 맵과 비교하여 정확한 위치 계산
    // - 루프 클로저 감지: 이전 방문 장소를 재방문했는지 확인
    // - 포즈 그래프 최적화: 루프 클로저 발견 시 전체 경로 보정
    processed = smapper_->getMapper()->Process(range_scan, &covariance);

  } else if (processor_type_ == PROCESS_FIRST_NODE) {
    // ===== 첫 노드에서 시작 모드 =====
    // 저장된 맵의 첫 번째 노드(위치)에서 매핑을 재개할 때 사용
    // "도킹(docking)" - 저장된 맵과 현재 센서 데이터를 연결
    processed = smapper_->getMapper()->ProcessAtDock(range_scan, &covariance);
    processor_type_ = PROCESS;  // 다음부터는 일반 모드로 전환
    update_reprocessing_transform = true;  // 변환 업데이트 필요

  } else if (processor_type_ == PROCESS_NEAR_REGION) {
    // ===== 지정 위치 근처에서 시작 모드 =====
    // 사용자가 지정한 위치(process_near_pose_) 근처에서 매핑 재개
    boost::mutex::scoped_lock l(pose_mutex_);

    if (!process_near_pose_) {
      // 목표 위치가 설정되지 않았으면 에러
      RCLCPP_ERROR(get_logger(), "Process near region called without a "
        "valid region request. Ignoring scan.");
      return nullptr;
    }

    // 스캔의 위치를 지정된 위치로 설정
    range_scan->SetOdometricPose(*process_near_pose_);
    range_scan->SetCorrectedPose(range_scan->GetOdometricPose());
    process_near_pose_.reset(nullptr);  // 한 번만 사용

    // 지정된 위치 근처의 노드들과만 매칭 시도
    // false: 각 노드와 하나씩 매칭 (빠름, 정확도 낮음)
    // true: 여러 노드와 동시에 매칭 (느림, 정확도 높음)
    processed = smapper_->getMapper()->ProcessAgainstNodesNearBy(
      range_scan, false, &covariance);
    update_reprocessing_transform = true;
    processor_type_ = PROCESS;  // 다음부터는 일반 모드

  } else {
    // 유효하지 않은 처리 모드 - 프로그램 오류
    RCLCPP_FATAL(get_logger(),
      "SlamToolbox: No valid processor type set! Exiting.");
    exit(-1);
  }

  // ========== 3. 처리 성공 시 후속 작업 ==========
  if (processed) {
    // 스캔 매칭 성공! 이제 결과를 저장하고 발행

    // 인터랙티브 모드: 스캔을 저장해두었다가 나중에 수동 루프 클로저에 사용
    if (enable_interactive_mode_) {
      scan_holder_->addScan(*scan);
    }

    // ===== map->odom 변환 계산 및 업데이트 =====
    // 이것이 SLAM의 핵심 출력입니다!
    // - GetCorrectedPose(): SLAM이 계산한 보정된 위치
    // - odom_pose: Odometry가 제공한 원래 위치
    // 두 위치의 차이로 map->odom 변환을 계산
    setTransformFromPoses(range_scan->GetCorrectedPose(), odom_pose,
      scan->header.stamp, update_reprocessing_transform);

    // 스캔을 데이터셋에 추가 - 나중에 맵 생성 시 사용
    dataset_->Add(range_scan);

    // 보정된 위치를 /pose 토픽으로 발행
    // 다른 노드들이 로봇의 정확한 위치를 알 수 있도록
    publishPose(range_scan->GetCorrectedPose(), covariance, scan->header.stamp);

  } else {
    // ===== 처리 실패 =====
    // 스캔 매칭 실패 - 스캔이 맵과 잘 맞지 않음
    // 원인: 로봇이 너무 빨리 움직임, 센서 오류, 동적 장애물 등
    delete range_scan;  // 메모리 해제
    range_scan = nullptr;
  }

  return range_scan;
}

/*****************************************************************************/
void SlamToolbox::publishPose(
  const Pose2 & pose,
  const Matrix3 & cov,
  const rclcpp::Time & t)
/*****************************************************************************/
{
  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = t;
  pose_msg.header.frame_id = map_frame_;

  tf2::Quaternion q(0., 0., 0., 1.0);
  q.setRPY(0., 0., pose.GetHeading());
  tf2::Transform transform(q, tf2::Vector3(pose.GetX(), pose.GetY(), 0.0));
  tf2::toMsg(transform, pose_msg.pose.pose);

  pose_msg.pose.covariance[0] = cov(0, 0) * position_covariance_scale_;  // x
  pose_msg.pose.covariance[1] = cov(0, 1) * position_covariance_scale_;  // xy
  pose_msg.pose.covariance[6] = cov(1, 0) * position_covariance_scale_;  // xy
  pose_msg.pose.covariance[7] = cov(1, 1) * position_covariance_scale_;  // y
  pose_msg.pose.covariance[35] = cov(2, 2) * yaw_covariance_scale_;      // yaw

  pose_pub_->publish(pose_msg);
}

/*****************************************************************************/
bool SlamToolbox::mapCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<nav_msgs::srv::GetMap::Request> req,
  std::shared_ptr<nav_msgs::srv::GetMap::Response> res)
/*****************************************************************************/
{
  if (map_.map.info.width && map_.map.info.height) {
    boost::mutex::scoped_lock lock(smapper_mutex_);
    *res = map_;
    return true;
  } else {
    return false;
  }
}

/*****************************************************************************/
bool SlamToolbox::pauseNewMeasurementsCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::Pause::Request> req,
  std::shared_ptr<slam_toolbox::srv::Pause::Response> resp)
/*****************************************************************************/
{
  bool curr_state = isPaused(NEW_MEASUREMENTS);
  state_.set(NEW_MEASUREMENTS, !curr_state);

  this->set_parameter({"paused_new_measurements", !curr_state});
  RCLCPP_INFO(get_logger(), "SlamToolbox: Toggled to %s",
    !curr_state ? "pause taking new measurements." :
    "actively taking new measurements.");
  resp->status = true;
  return true;
}

/*****************************************************************************/
bool SlamToolbox::isPaused(const PausedApplication & app)
/*****************************************************************************/
{
  return state_.get(app);
}

/*****************************************************************************/
bool SlamToolbox::serializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> resp)
/*****************************************************************************/
{
  std::string filename = req->filename;

  // if we're inside the snap, we need to write to commonly accessible space
  if (snap_utils::isInSnap()) {
    filename = snap_utils::getSnapPath() + std::string("/") + filename;
  }

  boost::mutex::scoped_lock lock(smapper_mutex_);
  if (serialization::write(filename, *smapper_->getMapper(), *dataset_, shared_from_this())) {
    resp->result = resp->RESULT_SUCCESS;
  } else {
    resp->result = resp->RESULT_FAILED_TO_WRITE_FILE;
  }

  return true;
}

/*****************************************************************************/
void SlamToolbox::loadSerializedPoseGraph(
  std::unique_ptr<Mapper> & mapper,
  std::unique_ptr<Dataset> & dataset)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(smapper_mutex_);

  solver_->Reset();

  // add the nodes and constraints to the optimizer
  VerticeMap mapper_vertices = mapper->GetGraph()->GetVertices();
  VerticeMap::iterator vertex_map_it = mapper_vertices.begin();
  for (vertex_map_it; vertex_map_it != mapper_vertices.end(); ++vertex_map_it) {
    ScanMap::iterator vertex_it = vertex_map_it->second.begin();
    for (vertex_it; vertex_it != vertex_map_it->second.end(); ++vertex_it) {
      if (vertex_it->second != nullptr) {
        solver_->AddNode(vertex_it->second);
      }
    }
  }

  EdgeVector mapper_edges = mapper->GetGraph()->GetEdges();
  EdgeVector::iterator edges_it = mapper_edges.begin();
  for (edges_it; edges_it != mapper_edges.end(); ++edges_it) {
    if (*edges_it != nullptr) {
      solver_->AddConstraint(*edges_it);
    }
  }

  mapper->SetScanSolver(solver_.get());

  // move the memory to our working dataset
  smapper_->setMapper(mapper.release());
  smapper_->configure(shared_from_this());
  dataset_.reset(dataset.release());

  closure_assistant_->setMapper(smapper_->getMapper());

  if (!smapper_->getMapper()) {
    RCLCPP_FATAL(get_logger(),
      "loadSerializedPoseGraph: Could not properly load "
      "a valid mapping object. Did you modify something by hand?");
    exit(-1);
  }

  if (dataset_->GetLasers().size() < 1) {
    RCLCPP_FATAL(get_logger(), "loadSerializedPoseGraph: Cannot deserialize "
      "dataset with no laser objects.");
    exit(-1);
  }

  // create a current laser sensor
  LaserRangeFinder * laser =
    dynamic_cast<LaserRangeFinder *>(
    dataset_->GetLasers()[0]);
  Sensor * pSensor = dynamic_cast<Sensor *>(laser);
  if (pSensor) {
    SensorManager::GetInstance()->RegisterSensor(pSensor);
    lasers_.clear();
  } else {
    RCLCPP_ERROR(get_logger(), "Invalid sensor pointer in dataset."
      " Unable to register sensor.");
  }

  solver_->Compute();
}

/*****************************************************************************/
bool SlamToolbox::deserializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp)
/*****************************************************************************/
{
  if (req->match_type == slam_toolbox::srv::DeserializePoseGraph::Request::UNSET) {
    RCLCPP_ERROR(get_logger(), "Deserialization called without valid"
      " processor type set. Undefined behavior!");
    return false;
  }

  std::string filename = req->filename;

  if (filename.empty()) {
    RCLCPP_WARN(get_logger(), "No map file given!");
    return true;
  }

  // if we're inside the snap, we need to write to commonly accessible space
  if (snap_utils::isInSnap()) {
    filename = snap_utils::getSnapPath() + std::string("/") + filename;
  }

  std::unique_ptr<Dataset> dataset = std::make_unique<Dataset>();
  std::unique_ptr<Mapper> mapper = std::make_unique<Mapper>();

  if (!serialization::read(filename, *mapper, *dataset, shared_from_this())) {
    RCLCPP_ERROR(get_logger(), "DeserializePoseGraph: Failed to read "
      "file: %s.", filename.c_str());
    return true;
  }
  RCLCPP_DEBUG(get_logger(), "DeserializePoseGraph: Successfully read file.");

  loadSerializedPoseGraph(mapper, dataset);
  updateMap();

  first_measurement_ = true;
  boost::mutex::scoped_lock l(pose_mutex_);
  switch (req->match_type) {
    case procType::START_AT_FIRST_NODE:
      processor_type_ = PROCESS_FIRST_NODE;
      break;
    case procType::START_AT_GIVEN_POSE:
      processor_type_ = PROCESS_NEAR_REGION;
      process_near_pose_ = std::make_unique<Pose2>(req->initial_pose.x,
          req->initial_pose.y, req->initial_pose.theta);
      break;
    case procType::LOCALIZE_AT_POSE:
      processor_type_ = PROCESS_LOCALIZATION;
      process_near_pose_ = std::make_unique<Pose2>(req->initial_pose.x,
          req->initial_pose.y, req->initial_pose.theta);
      break;
    default:
      RCLCPP_FATAL(get_logger(),
        "Deserialization called without valid processor type set.");
  }

  return true;
}

}  // namespace slam_toolbox
