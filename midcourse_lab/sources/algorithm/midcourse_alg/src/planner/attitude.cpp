// 姿态反解 + 雷达 LOS 位置修正实现。
//
// 已实现：AttitudeResolver::resolve（推力反解、饱和、最小滚转组装四元数）。
// 待写：  Corrector::offset（本版不接入 Guidance）。
#include "midcourse/planner/attitude.h"

#include <cmath>

namespace midcourse::planner {
namespace {

constexpr double kEps = 1e-9;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

double dot(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}

double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

Vec3 sub(const Vec3& a, const Vec3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec3 scaled(const Vec3& a, double k) {
    return {a[0] * k, a[1] * k, a[2] * k};
}

// 由机体系三轴在 NED 下的表示组装单位四元数（机体 -> NED）。
// x / y / z 为列向量，R = [x y z]。
Quat quatFromBasis(const Vec3& x, const Vec3& y, const Vec3& z) {
    const double r00 = x[0], r01 = y[0], r02 = z[0];
    const double r10 = x[1], r11 = y[1], r12 = z[1];
    const double r20 = x[2], r21 = y[2], r22 = z[2];
    const double tr = r00 + r11 + r22;

    Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (r21 - r12) / s;
        q.y = (r02 - r20) / s;
        q.z = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
        q.w = (r21 - r12) / s;
        q.x = 0.25 * s;
        q.y = (r01 + r10) / s;
        q.z = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
        q.w = (r02 - r20) / s;
        q.x = (r01 + r10) / s;
        q.y = 0.25 * s;
        q.z = (r12 + r21) / s;
    } else {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
        q.w = (r10 - r01) / s;
        q.x = (r02 + r20) / s;
        q.y = (r12 + r21) / s;
        q.z = 0.25 * s;
    }

    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    q.w /= n;
    q.x /= n;
    q.y /= n;
    q.z /= n;
    return q;
}

}  // namespace

ThrustSolution AttitudeResolver::solveThrust(const Vec3& v_ref,
                                             const Vec3& a_ref) const {
    ThrustSolution sol;
    const VehicleConfig& cfg = cfg_;

    // 推力矢量 = m(a − g) + k|v|v：NED 下 g = (0, 0, g0)，z 轴向下为正，
    // 阻力 −k|v|v 移到等式左边后变正号。
    const double speed = norm(v_ref);
    const double drag = cfg.drag_k * speed;
    const Vec3 t{cfg.mass * a_ref[0] + drag * v_ref[0],
                 cfg.mass * a_ref[1] + drag * v_ref[1],
                 cfg.mass * (a_ref[2] - cfg.g0) + drag * v_ref[2]};
    const double mag = norm(t);

    // 自由落体：推力方向无定义，退回竖直向上、推力零。
    if (mag < kEps) {
        sol.axis = {0.0, 0.0, -1.0};
        sol.thrust = 0.0;
        return sol;
    }

    Vec3 n{t[0] / mag, t[1] / mag, t[2] / mag};

    // 倾角饱和：把推力方向绕竖直方向旋回，使其与竖直向上（0,0,-1）
    // 的夹角不超过 max_tilt；模长不变。
    const double tilt_max = cfg.max_tilt_deg * kDeg2Rad;
    if (dot(n, Vec3{0.0, 0.0, -1.0}) < std::cos(tilt_max)) {
        Vec3 h{n[0], n[1], 0.0};
        double hn = norm(h);
        if (hn < kEps) {
            // 推力正朝下：水平方向无定义，任取一个水平方向。
            h = {1.0, 0.0, 0.0};
            hn = 1.0;
        }
        const double s = std::sin(tilt_max);
        n = {s * h[0] / hn, s * h[1] / hn, -std::cos(tilt_max)};
        sol.tilt_clipped = true;
    }

    sol.axis = n;
    sol.thrust = mag;

    // max_thrust = 0 视为未标定，不做截断。
    if (cfg.max_thrust > 0.0 && mag > cfg.max_thrust) {
        sol.thrust = cfg.max_thrust;
        sol.thrust_clipped = true;
    }
    return sol;
}

// solveThrust 的逆。动力学 T = m(a − g) + k|v|v 沿 axis 时，|a| 最小的
// 解满足 a·axis = 0：a = G − (G·axis)axis，G = g − 阻力/m。
Vec3 AttitudeResolver::accelForAxis(const Vec3& axis,
                                    const Vec3& v_ref) const {
    const VehicleConfig& cfg = cfg_;
    const double speed = norm(v_ref);
    const Vec3 g{0.0, 0.0, cfg.g0};
    const Vec3 drag = scaled(v_ref, cfg.drag_k * speed);
    const Vec3 G = sub(g, scaled(drag, 1.0 / cfg.mass));
    return sub(G, scaled(axis, dot(G, axis)));
}

AttitudeResolver::AttitudeResolver(Config cfg) : cfg_(cfg) {}
AttitudeCmd AttitudeResolver::resolve(const Vec3& v_ref,
                                      const Vec3& a_ref) const {
    // 先反解推力矢量（方向 + 大小 + 饱和标志）
    const ThrustSolution sol = solveThrust(v_ref, a_ref);

    AttitudeCmd cmd;
    cmd.thrust = sol.thrust;

    // 机体 z 轴 = 推力方向的反向（FRD：推力沿机体 −z）。
    const Vec3 zb{-sol.axis[0], -sol.axis[1], -sol.axis[2]};

    // 水平参考：速度的水平分量。判据落在投影长度上而非速度大小——
    // 纯垂直运动时速度不为零，但水平分量为零，方向不可信。
    Vec3 ref{v_ref[0], v_ref[1], 0.0};
    if (norm(ref) < kEps) ref = {1.0, 0.0, 0.0};

    // 机体 x 轴：参考方向投影到垂直于机体 z 的平面 → 机臂尽量保持水平。
    Vec3 x = sub(ref, scaled(zb, dot(ref, zb)));
    if (norm(x) < kEps) {
        // 参考与机体 z 平行（只在极限倾角出现），换竖直方向再投影。
        const Vec3 alt{0.0, 0.0, -1.0};
        x = sub(alt, scaled(zb, dot(alt, zb)));
        if (norm(x) < kEps) {
            const Vec3 alt2{0.0, 1.0, 0.0};
            x = sub(alt2, scaled(zb, dot(alt2, zb)));
        }
    }
    const double xn = norm(x);
    if (xn < kEps) x = {1.0, 0.0, 0.0};
    else x = scaled(x, 1.0 / xn);

    // 机体 y 轴：右手系补齐（x × y = zb）。
    const Vec3 y = cross(zb, x);

    cmd.q = quatFromBasis(x, y, zb);
    if (cmd.q.w < 0.0) {  // 符号规范到 w ≥ 0
        cmd.q.w = -cmd.q.w;
        cmd.q.x = -cmd.q.x;
        cmd.q.y = -cmd.q.y;
        cmd.q.z = -cmd.q.z;
    }
    return cmd;
}

Corrector::Corrector(Config cfg) : cfg_(cfg) {}

Vec3 Corrector::offset(const Vec3& los_meas, const Vec3& los_expect,
                       double t, double T) const {
    (void)los_meas; (void)los_expect; (void)t; (void)T;
    return {};  // TODO: LOS 误差 → 位置偏移
}

}  // namespace midcourse::planner
