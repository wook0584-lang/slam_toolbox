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

#ifndef SLAM_TOOLBOX__SLAM_TOOLBOX_ASYNC_HPP_
#define SLAM_TOOLBOX__SLAM_TOOLBOX_ASYNC_HPP_

#include <memory>
#include "slam_toolbox/slam_toolbox_common.hpp"

namespace slam_toolbox
{

/**
 * @class AsynchronousSlamToolbox
 * @brief 비동기(Asynchronous) 방식의 SLAM 툴박스 클래스
 *
 * 이 클래스는 SlamToolbox의 비동기 버전입니다.
 *
 * ## 주요 특징:
 * - 레이저 스캔 데이터가 들어올 때마다 즉시 처리 (동기화 기다림 없음)
 * - 로봇이 실시간으로 이동하면서 맵을 생성하는 온라인 매핑에 적합
 * - SlamToolbox 기본 클래스를 상속받아 핵심 매핑 기능을 사용
 *
 * ## 동기(Sync) vs 비동기(Async) 차이:
 * - 동기: 스캔이 들어오면 처리가 완료될 때까지 대기
 * - 비동기: 스캔이 들어오면 바로 다음 작업으로 넘어가고, 백그라운드에서 처리
 *
 * ## 데이터 플로우:
 * 1. 레이저 스캔 수신 (laserCallback)
 * 2. Odometry 위치 정보 획득
 * 3. 스캔과 위치를 결합하여 맵에 추가 (addScan)
 * 4. 맵 업데이트 및 변환(transform) 발행
 */
class AsynchronousSlamToolbox : public SlamToolbox
{
public:
  /**
   * @brief AsynchronousSlamToolbox 생성자
   * @param options ROS2 노드 옵션 (QoS, 네임스페이스 등 설정)
   *
   * SlamToolbox 부모 클래스의 생성자를 호출하여 기본 SLAM 기능을 초기화합니다.
   */
  explicit AsynchronousSlamToolbox(rclcpp::NodeOptions options);

  /**
   * @brief 소멸자
   *
   * 리소스 정리는 부모 클래스(SlamToolbox)에서 처리됩니다.
   */
  ~AsynchronousSlamToolbox() {}

protected:
  /**
   * @brief 레이저 스캔 데이터 수신 콜백 함수 (핵심 함수!)
   * @param scan 레이저 스캔 데이터 (거리 측정값들의 배열)
   *
   * 이 함수가 매핑의 시작점입니다. 레이저 센서에서 새로운 스캔이 올 때마다 호출됩니다.
   *
   * ## 처리 과정:
   * 1. 스캔 헤더 저장 (타임스탬프, 프레임 ID 등)
   * 2. Odometry로부터 현재 로봇 위치(pose) 획득
   *    - 실패하면 경고 메시지 출력 후 리턴
   * 3. 레이저 센서 객체 획득 (getLaser)
   *    - 처음 보는 센서면 새로 생성, 이미 있으면 기존 것 사용
   * 4. 스캔 처리 여부 판단 (shouldProcessScan)
   *    - 로봇이 충분히 움직였는지, 일시정지 상태인지 등 확인
   * 5. 스캔을 맵에 추가 (addScan)
   *    - 이 함수가 slam_toolbox_common.cpp에 정의되어 있음
   *    - 여기서 실제 맵 업데이트가 일어남
   *
   * @note 이 함수를 오버라이드하여 비동기 방식으로 동작하도록 구현
   * @see SlamToolbox::addScan() (slam_toolbox_common.cpp:570)
   * @see SlamToolbox::shouldProcessScan() (slam_toolbox_common.cpp:512)
   */
  void laserCallback(
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override;

  /**
   * @brief 저장된 포즈 그래프를 불러오는 콜백 함수
   * @param request_header ROS2 서비스 요청 헤더
   * @param req 요청 데이터 (파일명, 초기 위치, 매칭 타입 등)
   * @param resp 응답 데이터 (성공/실패 여부)
   * @return 서비스 처리 성공 여부
   *
   * 이전에 저장한 맵을 불러와서 계속 매핑을 이어갈 때 사용합니다.
   *
   * ## 처리 과정:
   * 1. 요청된 match_type 확인
   * 2. LOCALIZE_AT_POSE 타입이면 에러 (비동기 모드에서는 불가)
   *    - 위치 추정(localization) 모드는 별도의 localization 노드에서 처리
   * 3. 그 외의 경우 부모 클래스의 함수 호출하여 처리
   *
   * ## match_type 종류:
   * - START_AT_FIRST_NODE: 저장된 맵의 첫 번째 노드에서 시작
   * - START_AT_GIVEN_POSE: 지정된 위치에서 시작
   * - LOCALIZE_AT_POSE: 위치 추정 모드 (async에서는 사용 불가)
   *
   * @note 비동기 모드는 매핑 전용, 위치 추정은 별도 노드 사용
   * @see SlamToolbox::deserializePoseGraphCallback() (slam_toolbox_common.cpp:792)
   */
  bool deserializePoseGraphCallback(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> req,
    std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> resp) override;
};

}  // namespace slam_toolbox

#endif  // SLAM_TOOLBOX__SLAM_TOOLBOX_ASYNC_HPP_
