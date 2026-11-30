#pragma once

/** @file geo_types.h
 * @brief 地理与航线基础类型（GeoPoint/Route）。
 */

#include <string>
#include <vector>

namespace plane::model {

/// 地理点。
struct GeoPoint {
    double latitude = 0.0;   ///< WGS84 纬度
    double longitude = 0.0;  ///< WGS84 经度
    float height = 0.0;      ///< 相对起飞点高度（米）
    float altitude = 0.0;    ///< 海拔高度（米）
};

/// 航线。
struct Route {
    std::string routeId;              ///< 航线唯一标识
    std::vector<GeoPoint> pointList;  ///< 航点列表，按飞行顺序排列
};

}  // namespace plane::model
