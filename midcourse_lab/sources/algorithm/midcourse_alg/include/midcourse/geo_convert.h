// 坐标转换工具（WGS84 <-> 本地 NED，参考点 = 起飞点），供契约适配层
//（插件实现）与 pybind 绑定使用。转换需要契约类型 plane::model::GeoPoint，
// planner/estimator 算法子域保持零契约依赖、不包含本头。
//
// 数学实现与 midcourse 的契约包装层同源（纯 inline，无链接依赖）。
#pragma once

#include <cmath>

#include "geo_types.h"  // onboard_api 契约类型

namespace midcourse {

inline constexpr double kWgsA = 6378137.0;            // 长半轴 (m)
inline constexpr double kWgsF = 1.0 / 298.257223563;  // 扁率
inline constexpr double kWgsE2 = kWgsF * (2.0 - kWgsF);

inline void geodetic_to_ecef(double lat_deg, double lon_deg, double alt_m,
                             double& x, double& y, double& z) {
    const double lat = lat_deg * M_PI / 180.0, lon = lon_deg * M_PI / 180.0;
    const double s_lat = std::sin(lat), c_lat = std::cos(lat);
    const double n = kWgsA / std::sqrt(1.0 - kWgsE2 * s_lat * s_lat);
    x = (n + alt_m) * c_lat * std::cos(lon);
    y = (n + alt_m) * c_lat * std::sin(lon);
    z = (n * (1.0 - kWgsE2) + alt_m) * s_lat;
}

inline void ecef_to_geodetic(double x, double y, double z, double& lat_deg,
                             double& lon_deg, double& alt_m) {
    // Bowring 迭代法，5 次迭代收敛到亚毫米
    lon_deg = std::atan2(y, x);
    const double p = std::hypot(x, y);
    double lat = std::atan2(z, p * (1.0 - kWgsE2));
    double n = 0.0, alt = 0.0;
    for (int i = 0; i < 5; ++i) {
        n = kWgsA / std::sqrt(1.0 - kWgsE2 * std::sin(lat) * std::sin(lat));
        alt = p / std::cos(lat) - n;
        lat = std::atan2(z, p * (1.0 - kWgsE2 * n / (n + alt)));
    }
    n = kWgsA / std::sqrt(1.0 - kWgsE2 * std::sin(lat) * std::sin(lat));
    alt = p / std::cos(lat) - n;
    lat_deg = lat * 180.0 / M_PI;
    lon_deg = lon_deg * 180.0 / M_PI;
    alt_m = alt;
}

// WGS84 点 -> 以 ref 为原点的本地 NED 矢量 (m)
inline void geo_to_ned(const plane::model::GeoPoint& geo,
                       const plane::model::GeoPoint& ref, double out[3]) {
    double px, py, pz, rx, ry, rz;
    geodetic_to_ecef(geo.latitude, geo.longitude, geo.altitude, px, py, pz);
    geodetic_to_ecef(ref.latitude, ref.longitude, ref.altitude, rx, ry, rz);
    const double dx = px - rx, dy = py - ry, dz = pz - rz;
    const double lat = ref.latitude * M_PI / 180.0,
                 lon = ref.longitude * M_PI / 180.0;
    const double s_lat = std::sin(lat), c_lat = std::cos(lat),
                 s_lon = std::sin(lon), c_lon = std::cos(lon);
    out[0] = -s_lat * c_lon * dx - s_lat * s_lon * dy + c_lat * dz;
    out[1] = -s_lon * dx + c_lon * dy;
    out[2] = -c_lat * c_lon * dx - c_lat * s_lon * dy - s_lat * dz;
}

// 本地 NED 矢量 (m) -> WGS84 点（geo_to_ned 的逆变换）
inline plane::model::GeoPoint ned_to_geo(const double ned[3],
                                         const plane::model::GeoPoint& ref) {
    const double n = ned[0], e = ned[1], d = ned[2];
    const double lat = ref.latitude * M_PI / 180.0,
                 lon = ref.longitude * M_PI / 180.0;
    const double s_lat = std::sin(lat), c_lat = std::cos(lat),
                 s_lon = std::sin(lon), c_lon = std::cos(lon);
    const double dx = -s_lat * c_lon * n - s_lon * e - c_lat * c_lon * d;
    const double dy = -s_lat * s_lon * n + c_lon * e - c_lat * s_lon * d;
    const double dz = c_lat * n - s_lat * d;
    double rx, ry, rz;
    geodetic_to_ecef(ref.latitude, ref.longitude, ref.altitude, rx, ry, rz);
    plane::model::GeoPoint g;
    double alt = 0.0;
    ecef_to_geodetic(rx + dx, ry + dy, rz + dz, g.latitude, g.longitude, alt);
    g.altitude = alt;
    g.height = ref.height - d;
    return g;
}

}  // namespace midcourse
