// 共享车体模型：平台物理参数的唯一来源。
//
// 三个读者：姿态反解（质量/重力算推力，阻力/最大拉力/倾角判饱和）、
// 轨迹规划（限速与加速度限幅）、交班区（速度包线、倾角、加速度判可行）。
// 参数只存这一份，模块各自引用，避免同义字段漂移。
#pragma once

namespace midcourse::planner {

struct VehicleConfig {
    double mass = 5.0;          // 平台质量 kg【值待实测】
    double g0 = 9.80665;         // 重力加速度 m/s²
    double drag_k = 0.0577;      // 阻力系数 k，阻力 = k|v|v【按真机标定：
                                 // 80° 倾角下极速 = max_speed(69.4 m/s)
                                 // 反解 k = m·g·tan80°/v²】
    double max_thrust = 300.0;     // 最大总拉力 N【80° 倾角平衡 69.4 m/s 阻力
                                 // 需 √(（k·v²)²+(mg)²) ≈ 282 N，取 300】
    double max_tilt_deg = 80.0;  // 最大倾角：推力方向可达域。45° 时阻力限速
                                 // 仅 ~46 m/s（尾追 33 m/s 目标物理不可达）；
                                 // 80°（标定档【值待实测】）阻力限速 = max_speed
                                 // (69.4 m/s)，与 drag_k 标定口径一致
    double max_speed = 69.4;     // 水平限速 m/s（标定档）
    double max_climb = 20.0;      // 爬升限速 m/s【标定档】
    double max_descent = 5.0;    // 下降限速 m/s
    double max_accel = 20.0;     // 指令加速度上限 m/s²【值待标定】
};

}  // namespace midcourse::planner
