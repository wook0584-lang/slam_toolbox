/*
 * slam_toolbox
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

/* Author: Steven Macenski */

#include <memory>
#include "slam_toolbox/slam_toolbox_async.hpp"

namespace slam_toolbox
{

/*****************************************************************************/
/**
 * @brief AsynchronousSlamToolbox 생성자
 * @param options ROS2 노드 옵션
 *
 * 부모 클래스인 SlamToolbox의 생성자를 호출합니다.
 * 실제 초기화는 SlamToolbox::configure() 함수에서 이루어집니다.
 */
AsynchronousSlamToolbox::AsynchronousSlamToolbox(rclcpp::NodeOptions options)
: SlamToolbox(options)  // 부모 클래스 생성자 호출 - 모든 기본 SLAM 기능 초기화
/*****************************************************************************/
{
  // 생성자 본문은 비어있음 - 모든 초기화는 부모 클래스에서 처리
}

/*****************************************************************************/
/**
 * @brief 레이저 스캔 콜백 함수 - 비동기 매핑의 핵심!
 * @param scan 레이저 스캔 메시지 (LaserScan 타입)
 *
 * 이 함수가 호출되는 시점: 레이저 센서에서 새로운 스캔 데이터가 도착할 때마다
 *
 * ## 전체 매핑 플로우:
 * 1. [이 함수] 레이저 스캔 수신 및 전처리
 * 2. [shouldProcessScan] 스캔 처리 여부 판단
 * 3. [addScan] 스캔을 맵에 추가하고 SLAM 알고리즘 실행
 * 4. [updateMap] 맵 업데이트 (별도 스레드에서 주기적으로)
 * 5. [publishTransformLoop] map->odom 변환 발행 (별도 스레드에서 주기적으로)
 */
void AsynchronousSlamToolbox::laserCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
/*****************************************************************************/
{
  // ========== 1. 스캔 헤더 저장 ==========
  // scan_header는 부모 클래스의 멤버 변수
  // 헤더에는 타임스탬프와 프레임 ID가 포함됨
  // 이후 map 발행 시 이 타임스탬프를 사용
  scan_header = scan->header;

  // ========== 2. Odometry 위치 정보 획득 ==========
  // Pose2는 2D 위치 정보 (x, y, heading(각도))
  Pose2 pose;

  // pose_helper_는 TF(Transform)를 통해 odom 프레임에서의 로봇 위치를 가져옴
  // TF란? 로봇의 각 부품(센서, 바퀴 등) 간의 상대적 위치 관계를 나타내는 시스템
  // odom 프레임: 로봇이 시작한 위치를 기준으로 한 좌표계 (누적 오차 포함)
  if (!pose_helper_->getOdomPose(pose, scan->header.stamp)) {
    // 위치 정보를 가져오지 못하면 (TF가 없거나, 시간이 맞지 않는 등)
    RCLCPP_WARN(get_logger(), "Failed to compute odom pose");
    return;  // 이 스캔은 처리하지 않고 종료
  }

  // ========== 3. 레이저 센서 객체 획득 ==========
  // getLaser는 스캔의 frame_id를 기반으로 LaserRangeFinder 객체를 가져옴
  // 처음 보는 센서라면 새로 생성하고, 이미 있으면 기존 것 반환
  // LaserRangeFinder: Karto SLAM 라이브러리의 레이저 센서 표현 객체
  LaserRangeFinder * laser = getLaser(scan);

  if (!laser) {
    // 레이저 객체 생성 실패 (TF 변환 실패 등)
    RCLCPP_WARN(get_logger(), "Failed to create laser device for"
      " %s; discarding scan", scan->header.frame_id.c_str());
    return;
  }

  // ========== 4. 스캔 처리 여부 판단 및 맵에 추가 ==========
  // shouldProcessScan: 다음을 확인
  // - 일시정지 상태가 아닌지
  // - 로봇이 충분히 이동했는지 (minimum_travel_distance)
  // - 충분한 시간이 지났는지 (minimum_time_interval)
  // - throttle 설정에 따라 스캔을 건너뛸지
  if (shouldProcessScan(scan, pose)) {
    // addScan: 실제 SLAM 알고리즘이 실행되는 함수
    // - 스캔 매칭(scan matching)을 통해 정확한 위치 보정
    // - 루프 클로저(loop closure) 감지 및 처리
    // - 포즈 그래프(pose graph)에 새 노드 추가
    // - map->odom 변환 업데이트
    // slam_toolbox_common.cpp:570에 구현되어 있음
    addScan(laser, scan, pose);
  }
  // 스캔 처리를 건너뛰는 경우에도 다음 스캔을 위해 대기
}

/*****************************************************************************/
/**
 * @brief 저장된 포즈 그래프 역직렬화(불러오기) 콜백
 * @param request_header ROS2 서비스 요청 헤더 (사용 안 함)
 * @param req 요청 - 파일명, 초기 위치, 매칭 타입 포함
 * @param resp 응답 - 성공/실패 여부 반환
 * @return true: 서비스 처리 성공, false: 실패
 *
 * 이 함수는 ROS2 서비스로 호출됩니다.
 * 서비스란? ROS에서 요청-응답 방식의 통신을 위한 메커니즘
 *
 * ## 사용 시나리오:
 * 1. 이전에 저장한 맵을 불러와서 계속 매핑하고 싶을 때
 * 2. 저장된 맵에서 시작해서 새로운 영역을 탐색할 때
 *
 * ## 역직렬화(Deserialization)란?
 * - 저장된 파일(직렬화된 데이터)을 다시 메모리의 객체로 복원하는 과정
 * - 반대: 직렬화(Serialization) - 메모리의 객체를 파일로 저장
 */
bool AsynchronousSlamToolbox::deserializePoseGraphCallback(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
  std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp)
/*****************************************************************************/
{
  // ========== 비동기 모드 제약사항 체크 ==========
  // LOCALIZE_AT_POSE: 맵이 고정되어 있고, 로봇의 위치만 추정하는 모드
  // 이 모드는 localization 전용 노드에서만 지원
  // 비동기(async) 모드는 매핑(mapping) 전용이므로 불가
  if (req->match_type == procType::LOCALIZE_AT_POSE) {
    RCLCPP_WARN(get_logger(), "Requested a localization deserialization "
      "in non-localization mode.");
    return false;
  }

  // ========== 부모 클래스의 역직렬화 함수 호출 ==========
  // SlamToolbox::deserializePoseGraphCallback()에서 실제 처리
  // 처리 내용:
  // - 파일에서 포즈 그래프 읽기
  // - 맵 데이터 로드
  // - solver(최적화 엔진)에 노드와 제약조건 추가
  // - processor_type_ 설정 (PROCESS_FIRST_NODE 또는 PROCESS_NEAR_REGION)
  // slam_toolbox_common.cpp:792에 구현되어 있음
  return SlamToolbox::deserializePoseGraphCallback(request_header, req, resp);
}

}  // namespace slam_toolbox

#include "rclcpp_components/register_node_macro.hpp"

// ========== ROS2 컴포넌트 등록 ==========
// 이 매크로는 이 클래스를 ROS2 컴포넌트로 등록합니다.
// 컴포넌트란? 동적으로 로드/언로드 가능한 ROS2 노드
// 이를 통해:
// - 같은 프로세스 내에서 여러 노드 실행 가능 (효율적)
// - launch 파일에서 ComposableNode로 사용 가능
// - 노드를 라이브러리로 빌드하여 재사용 가능
RCLCPP_COMPONENTS_REGISTER_NODE(slam_toolbox::AsynchronousSlamToolbox)
