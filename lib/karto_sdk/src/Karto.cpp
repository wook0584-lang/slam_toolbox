/*
 * Copyright 2010 SRI International
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// Karto SLAM SDK 구현 파일
//
// Karto는 SRI International에서 개발한 SLAM 라이브러리입니다
// 이 파일은 레이저 센서 데이터 처리, 스캔 매칭, 그래프 기반 SLAM의
// 핵심 클래스들을 구현합니다

#include <boost/serialization/export.hpp>
#include <math.h>
#include <assert.h>
#include <float.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <string>
#include "karto_sdk/Karto.h"

BOOST_CLASS_EXPORT_IMPLEMENT(karto::NonCopyable);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Object);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Sensor);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::SensorData);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Name);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::LaserRangeScan);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::LocalizedRangeScan);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::CustomData);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Module);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::LaserRangeFinder);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Dataset);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::LookupArray);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::SensorManager);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::AbstractParameter);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::ParameterEnum);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameters);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::ParameterManager);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<kt_double>);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<karto::Pose2>);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<kt_bool>);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<kt_int32u>);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<kt_int32s>);
BOOST_CLASS_EXPORT_IMPLEMENT(karto::Parameter<std::string>);
namespace karto
{

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

SensorManager * SensorManager::GetInstance()
{
  static Singleton<SensorManager> sInstance;
  return sInstance.Get();
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

Object::Object()
: m_pParameterManager(new ParameterManager())
{
}

Object::Object(const Name & rName)
: m_Name(rName),
  m_pParameterManager(new ParameterManager())
{
}

Object::~Object()
{
  delete m_pParameterManager;
  m_pParameterManager = NULL;
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

Module::Module(const std::string & rName)
: Object(rName)
{
}

Module::~Module()
{
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

Sensor::Sensor(const Name & rName)
: Object(rName)
{
  m_pOffsetPose = new Parameter<Pose2>("OffsetPose", Pose2(), GetParameterManager());
}

Sensor::~Sensor()
{
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

SensorData::SensorData(const Name & rSensorName)
: Object(),
  m_StateId(-1),
  m_UniqueId(-1),
  m_SensorName(rSensorName),
  m_Time(0.0)
{
}

SensorData::~SensorData()
{
  forEach(CustomDataVector, &m_CustomData)
  {
    delete *iter;
  }

  m_CustomData.clear();
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

void CellUpdater::operator()(kt_int32u index)
{
  kt_int8u * pDataPtr = m_pOccupancyGrid->GetDataPointer();
  kt_int32u * pCellPassCntPtr = m_pOccupancyGrid->m_pCellPassCnt->GetDataPointer();
  kt_int32u * pCellHitCntPtr = m_pOccupancyGrid->m_pCellHitsCnt->GetDataPointer();

  m_pOccupancyGrid->UpdateCell(&pDataPtr[index], pCellPassCntPtr[index], pCellHitCntPtr[index]);
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

std::ostream & operator<<(std::ostream & rStream, Exception & rException)
{
  rStream << "Error detect: " << std::endl;
  rStream << " ==> error code: " << rException.GetErrorCode() << std::endl;
  rStream << " ==> error message: " << rException.GetErrorMessage() << std::endl;

  return rStream;
}

////////////////////////////////////////////////////////////////////////////////////////
// LaserRangeFinder::GetPointReadings 함수
//
// 레이저 거리 스캔 데이터를 2D 포인트 클라우드로 변환합니다
// 이 함수는 레이저 센서의 거리 측정값을 실제 월드 좌표의 점들로 변환합니다
//
// 매개변수:
// - pLocalizedRangeScan: 위치가 확정된 레이저 스캔 데이터
// - pCoordinateConverter: 월드 좌표를 그리드 좌표로 변환하는 변환기 (옵션)
// - ignoreThresholdPoints: 임계값을 벗어난 점들을 무시할지 여부
// - flipY: Y축을 반전할지 여부
//
// 반환값: 2D 포인트들의 벡터
////////////////////////////////////////////////////////////////////////////////////////
const PointVectorDouble LaserRangeFinder::GetPointReadings(
  LocalizedRangeScan * pLocalizedRangeScan,
  CoordinateConverter * pCoordinateConverter,
  kt_bool ignoreThresholdPoints,
  kt_bool flipY) const
{
  PointVectorDouble pointReadings;

  // 스캔이 수행된 센서의 포즈 (위치와 방향)
  Pose2 scanPose = pLocalizedRangeScan->GetSensorPose();

  // === 포인트 리딩 계산 ===
  kt_int32u beamNum = 0;
  kt_double * pRangeReadings = pLocalizedRangeScan->GetRangeReadings();

  // 각 레이저 빔에 대해
  for (kt_int32u i = 0; i < m_NumberOfRangeReadings; i++, beamNum++) {
    kt_double rangeReading = pRangeReadings[i];

    // 임계값 처리
    if (ignoreThresholdPoints) {
      // 임계값을 벗어난 점은 건너뜀
      if (!math::InRange(rangeReading, GetMinimumRange(), GetRangeThreshold())) {
        continue;
      }
    } else {
      // 거리 값을 최소/최대 범위로 클리핑
      rangeReading = math::Clip(rangeReading, GetMinimumRange(), GetRangeThreshold());
    }

    // 이 빔의 각도 계산
    // 센서 방향 + 최소 각도 + (빔 번호 × 각도 해상도)
    kt_double angle = scanPose.GetHeading() + GetMinimumAngle() + beamNum * GetAngularResolution();

    // 극좌표(거리, 각도)를 직교 좌표(x, y)로 변환
    Vector2<kt_double> point;
    point.SetX(scanPose.GetX() + (rangeReading * cos(angle)));
    point.SetY(scanPose.GetY() + (rangeReading * sin(angle)));

    // 월드 좌표를 그리드 좌표로 변환 (옵션)
    if (pCoordinateConverter != NULL) {
      Vector2<kt_int32s> gridPoint = pCoordinateConverter->WorldToGrid(point, flipY);
      point.SetX(gridPoint.GetX());
      point.SetY(gridPoint.GetY());
    }

    pointReadings.push_back(point);
  }

  return pointReadings;
}

kt_bool LaserRangeFinder::Validate(SensorData * pSensorData)
{
  LaserRangeScan * pLaserRangeScan = dynamic_cast<LaserRangeScan *>(pSensorData);

  // verify number of range readings in LaserRangeScan matches the number of expected range readings
  if (pLaserRangeScan->GetNumberOfRangeReadings() != GetNumberOfRangeReadings()) {
    std::cout << "LaserRangeScan contains " << pLaserRangeScan->GetNumberOfRangeReadings() <<
      " range readings, expected " << GetNumberOfRangeReadings() << std::endl;
    return false;
  }

  return true;
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

void ParameterManager::Clear()
{
  forEach(karto::ParameterVector, &m_Parameters)
  {
    delete *iter;
  }

  m_Parameters.clear();

  m_ParameterLookup.clear();
}

void ParameterManager::Add(AbstractParameter * pParameter)
{
  if (pParameter != NULL && pParameter->GetName() != "") {
    if (m_ParameterLookup.find(pParameter->GetName()) == m_ParameterLookup.end()) {
      m_Parameters.push_back(pParameter);

      m_ParameterLookup[pParameter->GetName()] = pParameter;
    } else {
      m_ParameterLookup[pParameter->GetName()]->SetValueFromString(pParameter->GetValueAsString());

      assert(false);
    }
  }
}

////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////

/*
std::string LaserRangeFinder::LaserRangeFinderTypeNames[6] =
{
  "Custom",

  "Sick_LMS100",
  "Sick_LMS200",
  "Sick_LMS291",

  "Hokuyo_UTM_30LX",
  "Hokuyo_URG_04LX"
};
 */
}  // namespace karto
