/*
 * Author
 * Copyright (c) 2019 Samsung Research America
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

#ifndef SLAM_TOOLBOX__SLAM_MAPPER_HPP_
#define SLAM_TOOLBOX__SLAM_MAPPER_HPP_

#include <memory>
#include "geometry_msgs/msg/quaternion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "slam_toolbox/toolbox_types.hpp"

namespace mapper_utils
{

using namespace ::karto;  // NOLINT

/**
 * @class SMapper
 * @brief Karto Mapper의 래퍼(Wrapper) 클래스
 *
 * 이 클래스는 Karto SLAM 라이브러리의 Mapper 객체를 감싸서
 * ROS2 환경에서 사용하기 편리하게 만든 유틸리티 클래스입니다.
 *
 * ## Karto Mapper란?
 * - Karto는 오픈소스 SLAM 라이브러리
 * - 그래프 기반 SLAM (Graph-based SLAM)
 * - 스캔 매칭(Scan Matching)과 루프 클로저(Loop Closure) 지원
 *
 * ## 이 클래스의 역할:
 * 1. Karto Mapper 객체 생성 및 관리
 * 2. ROS2 파라미터로 Mapper 설정
 * 3. 좌표 변환 (Karto ↔ TF)
 * 4. OccupancyGrid 맵 생성
 */
class SMapper
{
public:
  /**
   * @brief 생성자 - Karto Mapper 객체 생성
   */
  SMapper();

  /**
   * @brief 소멸자 - 리소스 정리
   */
  ~SMapper();

  /**
   * @brief 모든 스캔으로부터 OccupancyGrid 맵 생성
   * @param resolution 맵 해상도 (미터/픽셀)
   * @return OccupancyGrid 포인터 (호출자가 delete 해야 함)
   *
   * 처리된 모든 스캔을 사용하여 2D 그리드 맵을 생성합니다.
   * - 각 셀은 점유 확률을 나타냄
   * - 0: 빈 공간, 100: 장애물, -1: 미지
   */
  karto::OccupancyGrid * getOccupancyGrid(const double & resolution);

  /**
   * @brief Karto Pose2를 TF Transform으로 변환
   * @param pose Karto의 2D 위치 (x, y, heading)
   * @return TF Transform 객체
   *
   * ## Karto Pose2:
   * - x, y: 미터 단위 위치
   * - heading: 라디안 단위 방향각 (yaw)
   *
   * ## TF Transform:
   * - translation: 3D 벡터 (x, y, z) - z는 0
   * - rotation: 쿼터니언 (x, y, z, w) - x, y는 0 (2D)
   */
  tf2::Transform toTfPose(const karto::Pose2 & pose) const;

  /**
   * @brief TF Transform을 Karto Pose2로 변환
   * @param pose TF Transform 객체
   * @return Karto의 2D 위치
   *
   * TF의 3D 변환에서 2D 정보만 추출:
   * - x, y: translation의 x, y
   * - heading: rotation의 yaw 각도
   */
  karto::Pose2 toKartoPose(const tf2::Transform & pose) const;

  /**
   * @brief ROS2 파라미터로 Mapper 설정
   * @param node ROS2 노드 (파라미터 읽기용)
   *
   * 다음과 같은 파라미터들을 읽어서 Mapper에 설정:
   * - 스캔 매칭 파라미터 (탐색 공간, 해상도 등)
   * - 루프 클로저 파라미터 (탐색 거리, 최소 체인 크기 등)
   * - 최소 이동 거리/각도
   * - 스캔 버퍼 크기
   * - 등등... (약 30개 이상의 파라미터)
   *
   * 자세한 내용은 slam_mapper.cpp의 configure() 함수 참조
   */
  void configure(const rclcpp::Node::SharedPtr & node);

  /**
   * @brief Mapper 리셋 - 모든 데이터 삭제
   *
   * 포즈 그래프, 스캔 데이터 등을 모두 삭제하고
   * 처음부터 다시 시작합니다.
   */
  void Reset();

  // 아래 주석 처리된 함수들은 현재 사용되지 않지만 남겨둠
  // // processors
  // kt_bool ProcessAtDock(LocalizedRangeScan* pScan);
  // kt_bool ProcessAgainstNode(LocalizedRangeScan* pScan,  const int& nodeId);
  // kt_bool ProcessAgainstNodesNearBy(LocalizedRangeScan* pScan);
  // kt_bool ProcessLocalization(LocalizedRangeScan* pScan);

  /**
   * @brief Mapper 객체 설정 (외부에서 생성한 Mapper 사용 시)
   * @param mapper Karto Mapper 포인터
   *
   * 주로 저장된 맵을 불러올 때 사용:
   * - 파일에서 역직렬화한 Mapper를 설정
   * - 기존 Mapper를 대체
   */
  void setMapper(karto::Mapper * mapper);

  /**
   * @brief Mapper 객체 포인터 반환
   * @return Karto Mapper 포인터
   *
   * 실제 SLAM 연산을 수행할 때 이 Mapper를 사용:
   * - Process(): 스캔 매칭 및 루프 클로저
   * - GetGraph(): 포즈 그래프 접근
   * - GetAllProcessedScans(): 모든 스캔 접근
   */
  karto::Mapper * getMapper();

  /**
   * @brief 로컬라이제이션 버퍼 클리어
   *
   * 로컬라이제이션 모드에서 사용하는 내부 버퍼를 비웁니다.
   * (온라인 매핑 모드에서는 거의 사용 안 함)
   */
  void clearLocalizationBuffer();

protected:
  /**
   * @brief Karto Mapper 객체 (실제 SLAM 엔진)
   *
   * unique_ptr 사용:
   * - 자동 메모리 관리 (소멸 시 자동 delete)
   * - 복사 불가 (포인터 이동만 가능)
   */
  std::unique_ptr<karto::Mapper> mapper_;
};

}  // namespace mapper_utils

#endif   // SLAM_TOOLBOX__SLAM_MAPPER_HPP_
