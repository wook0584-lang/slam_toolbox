/*
 * slam_toolbox
 * Copyright (c) 2008, Willow Garage, Inc.
 * Copyright Work Modifications (c) 2018, Simbe Robotics, Inc.
 * Copyright Work Modifications (c) 2019, Steve Macenski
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

#ifndef SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_
#define SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_

#include <sys/resource.h>
#include <boost/thread.hpp>
#include <string>
#include <map>
#include <vector>
#include <queue>
#include <cstdlib>
#include <memory>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "message_filters/subscriber.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include "pluginlib/class_loader.hpp"

#include "slam_toolbox/toolbox_types.hpp"
#include "slam_toolbox/slam_mapper.hpp"
#include "slam_toolbox/snap_utils.hpp"
#include "slam_toolbox/laser_utils.hpp"
#include "slam_toolbox/get_pose_helper.hpp"
#include "slam_toolbox/map_saver.hpp"
#include "slam_toolbox/loop_closure_assistant.hpp"

namespace slam_toolbox
{

// namespace 사용 (코드 간결화를 위해)
using namespace ::toolbox_types;  // NOLINT
using namespace ::karto;  // NOLINT

/**
 * @class SlamToolbox
 * @brief SLAM Toolbox의 기본 클래스 - 모든 SLAM 기능의 핵심
 *
 * 이 클래스는 SLAM의 모든 핵심 기능을 포함하는 베이스 클래스입니다.
 * AsynchronousSlamToolbox, SynchronousSlamToolbox, LocalizationSlamToolbox 등이
 * 이 클래스를 상속받아 특화된 기능을 구현합니다.
 *
 * ## SLAM이란?
 * Simultaneous Localization and Mapping
 * - 동시에 위치를 추정하고 (Localization)
 * - 주변 환경의 지도를 만드는 (Mapping) 기술
 *
 * ## 주요 책임:
 * 1. 레이저 스캔 데이터 수신 및 처리
 * 2. Odometry와 스캔을 결합하여 정확한 위치 추정
 * 3. 포즈 그래프(Pose Graph) 관리 - 로봇이 지나온 경로의 노드들
 * 4. 루프 클로저(Loop Closure) - 이전에 방문한 장소를 다시 방문했을 때 인식
 * 5. 맵 생성 및 업데이트
 * 6. TF 변환 발행 (map -> odom -> base_link 체인)
 */
class SlamToolbox : public rclcpp::Node
{
public:
  /**
   * @brief SlamToolbox 생성자
   * @param options ROS2 노드 옵션
   */
  explicit SlamToolbox(rclcpp::NodeOptions);

  /**
   * @brief 기본 생성자
   */
  SlamToolbox();

  /**
   * @brief 소멸자 - 모든 스레드와 리소스 정리
   */
  virtual ~SlamToolbox();

  /**
   * @brief SLAM 시스템 초기화 함수
   *
   * 이 함수에서 모든 초기 설정이 이루어집니다:
   * - 파라미터 로드 (setParams)
   * - ROS 인터페이스 설정 (setROSInterfaces)
   * - Solver(최적화 엔진) 설정 (setSolver)
   * - 헬퍼 클래스들 초기화
   * - 백그라운드 스레드 시작 (맵 업데이트, TF 발행)
   */
  virtual void configure();

  /**
   * @brief 파라미터로 지정된 포즈 그래프 로드
   *
   * map_file_name 파라미터가 설정되어 있으면
   * 시작 시 자동으로 해당 맵을 불러옵니다.
   */
  virtual void loadPoseGraphByParams();

protected:
  // ========== 백그라운드 스레드 함수들 ==========

  /**
   * @brief 맵과 그래프 시각화 발행 스레드
   *
   * 주기적으로 (map_update_interval 파라미터에 따라) 실행되며:
   * - OccupancyGrid 맵 업데이트 및 발행
   * - 포즈 그래프 시각화 데이터 발행
   * - MapMetaData 발행
   */
  void publishVisualizations();

  /**
   * @brief map->odom 변환 발행 스레드
   * @param transform_publish_period 변환 발행 주기 (초 단위)
   *
   * SLAM의 핵심 출력 중 하나입니다.
   * - map 프레임: 전역 좌표계 (고정, 절대 좌표)
   * - odom 프레임: Odometry 좌표계 (누적 오차 포함)
   * - base_link 프레임: 로봇 본체 좌표계
   *
   * 변환 체인: map -> odom -> base_link
   * SLAM은 map->odom 변환을 제공하여 odom의 누적 오차를 보정합니다.
   */
  void publishTransformLoop(const double & transform_publish_period);

  // ========== 초기화 함수들 ==========

  /**
   * @brief ROS2 파라미터 로드 및 설정
   *
   * 로드되는 주요 파라미터들:
   * - odom_frame, map_frame, base_frame: 좌표계 이름
   * - resolution: 맵 해상도 (미터/픽셀)
   * - minimum_travel_distance: 스캔 처리를 위한 최소 이동 거리
   * - throttle_scans: 스캔 건너뛰기 설정 (1이면 모든 스캔 처리)
   * - 그 외 많은 SLAM 알고리즘 파라미터들
   */
  void setParams();

  /**
   * @brief 최적화 엔진(Solver) 설정
   *
   * Solver는 포즈 그래프 최적화를 담당합니다.
   * 기본값: CeresSolver (Google의 Ceres Solver 라이브러리 사용)
   * - 루프 클로저가 감지되면 전체 포즈 그래프를 최적화
   * - 각 노드(로봇 위치)의 위치를 조정하여 전체 맵의 일관성 향상
   */
  void setSolver();

  /**
   * @brief ROS2 인터페이스 설정
   *
   * 설정하는 것들:
   * - Publishers: 맵, 맵 메타데이터, 로봇 위치(pose)
   * - Services: 맵 저장/불러오기, 일시정지 등
   * - Subscribers: 레이저 스캔 데이터
   * - TF: Transform Listener/Broadcaster
   */
  void setROSInterfaces();

  // ========== 콜백 함수들 ==========

  /**
   * @brief 레이저 스캔 콜백 - 순수 가상 함수
   *
   * 자식 클래스(Async, Sync 등)에서 반드시 구현해야 합니다.
   * 각 모드에 맞는 스캔 처리 방식을 정의합니다.
   */
  virtual void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) = 0;

  /**
   * @brief 맵 요청 서비스 콜백
   *
   * ROS2 서비스: /slam_toolbox/dynamic_map
   * 현재 생성된 맵을 OccupancyGrid 형태로 반환합니다.
   */
  bool mapCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<nav_msgs::srv::GetMap::Request> req,
    std::shared_ptr<nav_msgs::srv::GetMap::Response> res);

  /**
   * @brief 포즈 그래프 직렬화(저장) 서비스 콜백
   *
   * ROS2 서비스: /slam_toolbox/serialize_map
   * 현재 맵과 포즈 그래프를 파일로 저장합니다.
   * 나중에 이 파일을 불러와서 매핑을 이어갈 수 있습니다.
   */
  virtual bool serializePoseGraphCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> req,
    std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> resp);

  /**
   * @brief 포즈 그래프 역직렬화(불러오기) 서비스 콜백
   *
   * ROS2 서비스: /slam_toolbox/deserialize_map
   * 저장된 맵과 포즈 그래프를 파일에서 불러옵니다.
   */
  virtual bool deserializePoseGraphCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp);

  // ========== 로더 함수들 ==========

  /**
   * @brief 직렬화된 포즈 그래프를 메모리에 로드
   * @param mapper 매퍼 객체 (포즈 그래프 포함)
   * @param dataset 데이터셋 (레이저 센서 정보 등)
   *
   * 파일에서 읽은 데이터를 실제 SLAM 시스템에 적용합니다:
   * - 모든 노드(Vertex)를 Solver에 추가
   * - 모든 엣지(Edge, 제약조건)를 Solver에 추가
   * - 레이저 센서 정보 등록
   */
  void loadSerializedPoseGraph(std::unique_ptr<karto::Mapper> &, std::unique_ptr<karto::Dataset> &);

  // ========== 핵심 기능 함수들 ==========

  /**
   * @brief 레이저 센서 객체 획득 또는 생성
   * @param scan 레이저 스캔 메시지
   * @return LaserRangeFinder 포인터 (실패 시 nullptr)
   *
   * 스캔의 frame_id를 키로 사용하여:
   * - 이미 등록된 센서면 기존 객체 반환
   * - 새로운 센서면 TF를 이용해 센서 위치를 계산하고 새 객체 생성
   */
  karto::LaserRangeFinder * getLaser(const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan);

  /**
   * @brief 스캔을 맵에 추가 - SLAM의 핵심 함수!
   * @param laser 레이저 센서 객체
   * @param scan 레이저 스캔 데이터
   * @param karto_pose Odometry로부터 얻은 로봇 위치
   * @return 처리된 LocalizedRangeScan 객체 (실패 시 nullptr)
   *
   * ## 처리 과정:
   * 1. LocalizedRangeScan 생성 (스캔 + 위치 결합)
   * 2. 처리 모드에 따라 다른 방식으로 처리:
   *    - PROCESS: 일반 처리 (스캔 매칭 + 루프 클로저)
   *    - PROCESS_FIRST_NODE: 저장된 맵의 첫 노드에서 시작
   *    - PROCESS_NEAR_REGION: 지정된 위치 근처에서 시작
   * 3. 스캔 매칭으로 정확한 위치 보정
   * 4. 포즈 그래프에 새 노드 추가
   * 5. map->odom 변환 업데이트
   * 6. 로봇 위치(pose) 발행
   */
  virtual karto::LocalizedRangeScan * addScan(
    karto::LaserRangeFinder * laser, const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & karto_pose);

  /**
   * @brief 스캔을 맵에 추가 (PosedScan 버전)
   * @param laser 레이저 센서 객체
   * @param scanWPose 스캔과 위치가 함께 있는 구조체
   */
  karto::LocalizedRangeScan * addScan(karto::LaserRangeFinder * laser, PosedScan & scanWPose);

  /**
   * @brief 맵 업데이트 및 발행
   * @return 성공 여부
   *
   * - 모든 스캔으로부터 OccupancyGrid 생성
   * - 맵을 ROS 토픽으로 발행
   * - 구독자가 없으면 처리하지 않음 (성능 최적화)
   */
  bool updateMap();

  /**
   * @brief map->odom 변환 계산 및 설정
   * @param pose 보정된 위치 (SLAM으로 계산됨)
   * @param karto_pose Odometry 위치
   * @param t 타임스탬프
   * @param update_reprocessing_transform 재처리 변환 업데이트 여부
   * @return 계산된 odom->map 변환
   *
   * ## 변환 계산 과정:
   * 1. base_link의 map 상 위치 계산 (SLAM 결과 사용)
   * 2. TF를 통해 odom->base_link 변환 획득
   * 3. 두 변환을 결합하여 map->odom 계산
   * 4. 재처리 변환 업데이트 (필요 시)
   *    - 이전 세션과 새 세션의 odom 프레임이 다를 때 보정
   */
  tf2::Stamped<tf2::Transform> setTransformFromPoses(
    const karto::Pose2 & pose,
    const karto::Pose2 & karto_pose, const rclcpp::Time & t,
    const bool & update_reprocessing_transform);

  /**
   * @brief LocalizedRangeScan 객체 생성
   * @param laser 레이저 센서
   * @param scan 스캔 데이터
   * @param karto_pose Odometry 위치
   * @return LocalizedRangeScan 포인터
   *
   * - 스캔 데이터를 Karto 라이브러리 형식으로 변환
   * - 재처리 변환 적용 (이전 세션과 연결 시)
   * - Odometry 위치와 보정된 위치를 초기에는 동일하게 설정
   */
  karto::LocalizedRangeScan * getLocalizedRangeScan(
    karto::LaserRangeFinder * laser,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    karto::Pose2 & karto_pose);

  /**
   * @brief 시작 시 포즈 그래프 로드 여부 확인
   * @param filename 로드할 파일명 (출력)
   * @param pose 시작 위치 (출력)
   * @param start_at_dock 첫 노드에서 시작 여부 (출력)
   * @return 포즈 그래프 로드 필요 여부
   */
  bool shouldStartWithPoseGraph(
    std::string & filename, geometry_msgs::msg::Pose2D & pose,
    bool & start_at_dock);

  /**
   * @brief 스캔 처리 여부 판단
   * @param scan 레이저 스캔
   * @param pose 현재 위치
   * @return 처리해야 하면 true
   *
   * ## 체크 항목:
   * 1. 첫 번째 측정이면 무조건 처리
   * 2. 일시정지 상태면 건너뛰기
   * 3. throttle_scans 설정에 따라 건너뛰기
   * 4. minimum_time_interval보다 짧은 시간이면 건너뛰기
   * 5. minimum_travel_distance보다 짧게 이동했으면 건너뛰기
   */
  bool shouldProcessScan(
    const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan,
    const karto::Pose2 & pose);

  /**
   * @brief 로봇 위치(pose) 발행
   * @param pose 위치 (x, y, heading)
   * @param cov 공분산 행렬 (위치 불확실성)
   * @param t 타임스탬프
   *
   * PoseWithCovarianceStamped 메시지를 /pose 토픽으로 발행
   * - 위치: x, y
   * - 자세: yaw (heading)
   * - 불확실성: covariance matrix
   */
  void publishPose(
    const Pose2 & pose,
    const Matrix3 & cov,
    const rclcpp::Time & t);

  // ========== 일시정지 관련 함수들 ==========

  /**
   * @brief 특정 애플리케이션이 일시정지 상태인지 확인
   * @param app 애플리케이션 타입 (NEW_MEASUREMENTS, VISUALIZING_GRAPH 등)
   */
  bool isPaused(const PausedApplication & app);

  /**
   * @brief 새 측정 일시정지/재개 서비스 콜백
   *
   * ROS2 서비스: /slam_toolbox/pause_new_measurements
   * 스캔 처리를 일시적으로 중단하거나 재개합니다.
   */
  bool pauseNewMeasurementsCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::Pause::Request> req,
    std::shared_ptr<slam_toolbox::srv::Pause::Response> resp);

  // ========== ROS 관련 멤버 변수들 ==========

  std::unique_ptr<tf2_ros::Buffer> tf_;  // TF 버퍼 (좌표 변환 저장소)
  std::unique_ptr<tf2_ros::TransformListener> tfL_;  // TF 리스너 (변환 수신)
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfB_;  // TF 브로드캐스터 (변환 발행)
  std::unique_ptr<message_filters::Subscriber<sensor_msgs::msg::LaserScan>> scan_filter_sub_;  // 스캔 구독자
  std::unique_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>> scan_filter_;  // 스캔 필터 (TF 동기화)
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>> sst_;  // 맵 발행자
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::MapMetaData>> sstm_;  // 맵 메타데이터 발행자
  std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>> pose_pub_;  // 위치 발행자
  std::shared_ptr<rclcpp::Service<nav_msgs::srv::GetMap>> ssMap_;  // 맵 요청 서비스
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::Pause>> ssPauseMeasurements_;  // 일시정지 서비스
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::SerializePoseGraph>> ssSerialize_;  // 저장 서비스
  std::shared_ptr<rclcpp::Service<slam_toolbox::srv::DeserializePoseGraph>> ssDesserialize_;  // 불러오기 서비스

  // ========== ROS 파라미터 저장 변수들 ==========

  std::string odom_frame_, map_frame_, base_frame_;  // 좌표계 프레임 이름들
  std::string map_name_;  // 맵 토픽 이름
  std::string scan_topic_;  // 스캔 토픽 이름
  bool use_map_saver_;  // 맵 저장 기능 사용 여부
  rclcpp::Duration transform_timeout_;  // TF 조회 타임아웃
  rclcpp::Duration minimum_time_interval_;  // 스캔 처리 최소 시간 간격
  std_msgs::msg::Header scan_header;  // 마지막 스캔 헤더 (타임스탬프 등)
  int throttle_scans_;  // 스캔 건너뛰기 설정 (1이면 모두 처리, 2면 1개 건너뛰기)
  int scan_queue_size_;  // 스캔 큐 크기

  double resolution_;  // 맵 해상도 (미터/픽셀)
  double position_covariance_scale_;  // 위치 공분산 스케일
  double yaw_covariance_scale_;  // 회전 공분산 스케일
  bool first_measurement_;  // 첫 측정 여부 플래그
  bool enable_interactive_mode_;  // 인터랙티브 모드 (수동 루프 클로저 등)
  bool restamp_tf_;  // TF 타임스탬프 재설정 여부

  // ========== SLAM 핵심 객체들 ==========

  std::unique_ptr<mapper_utils::SMapper> smapper_;  // SLAM 매퍼 (Karto Mapper 래퍼)
  std::unique_ptr<karto::Dataset> dataset_;  // 데이터셋 (센서 정보 등)
  std::map<std::string, laser_utils::LaserMetadata> lasers_;  // 레이저 센서 맵 (frame_id -> 센서 정보)

  // ========== 헬퍼 클래스들 ==========

  std::unique_ptr<laser_utils::LaserAssistant> laser_assistant_;  // 레이저 처리 헬퍼
  std::unique_ptr<pose_utils::GetPoseHelper> pose_helper_;  // 위치 획득 헬퍼 (TF 사용)
  std::unique_ptr<map_saver::MapSaver> map_saver_;  // 맵 저장 헬퍼
  std::unique_ptr<loop_closure_assistant::LoopClosureAssistant> closure_assistant_;  // 루프 클로저 헬퍼
  std::unique_ptr<laser_utils::ScanHolder> scan_holder_;  // 스캔 저장소 (인터랙티브 모드용)

  // ========== 내부 상태 변수들 ==========

  std::vector<std::unique_ptr<boost::thread>> threads_;  // 백그라운드 스레드들
  tf2::Transform map_to_odom_;  // map->odom 변환 (SLAM 출력의 핵심!)
  boost::mutex map_to_odom_mutex_;  // map_to_odom_ 접근 뮤텍스
  boost::mutex smapper_mutex_;  // smapper_ 접근 뮤텍스
  boost::mutex pose_mutex_;  // pose 접근 뮤텍스
  PausedState state_;  // 일시정지 상태
  nav_msgs::srv::GetMap::Response map_;  // 현재 맵 (OccupancyGrid)
  ProcessType processor_type_;  // 처리 모드 (PROCESS, PROCESS_FIRST_NODE 등)
  std::unique_ptr<karto::Pose2> process_near_pose_;  // PROCESS_NEAR_REGION 모드의 목표 위치
  tf2::Transform reprocessing_transform_;  // 재처리 변환 (이전 세션과 연결 시 사용)

  // ========== Pluginlib 관련 ==========

  pluginlib::ClassLoader<karto::ScanSolver> solver_loader_;  // Solver 플러그인 로더
  std::shared_ptr<karto::ScanSolver> solver_;  // 포즈 그래프 최적화 Solver (Ceres 등)
};

}  // namespace slam_toolbox

#endif   // SLAM_TOOLBOX__SLAM_TOOLBOX_COMMON_HPP_
