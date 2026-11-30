// IMM 交互多模型目标状态估计器（midcourse::estimator 估计栈内核，
// 独立演进，不再与外部仓库同步）。
//
// 纪律：矩阵维度固定
//（状态 9 维 [x,y,z,vx,vy,vz,ax,ay,az]，量测 3 维位置），零依赖——
// 3588 上 g++ 直接编译。声明与实现分离：本头文件只含声明与
// 固定维度小矩阵工具（imm_detail，inline），实现见 src/estimator/imm.cpp。
// 共享矩阵/向量类型（Vec9/Mat9/Vec3i/Mat3）见 midcourse/types.h。
//
// 已知舍入差异：Python 侧 3x3 求逆走 LAPACK LU，本实现用伴随矩阵闭式
// 解——数学等价，末位舍入不同，对拍容差放宽到 1e-9（相对）。
#pragma once

#include <string>
#include <vector>

#include "midcourse/types.h"

namespace midcourse::estimator {

namespace imm_detail {

inline Mat9 mat_mul(const Mat9& A, const Mat9& B) {
    Mat9 C{};
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) {
            double s = 0.0;
            for (int k = 0; k < 9; ++k) s += A[i * 9 + k] * B[k * 9 + j];
            C[i * 9 + j] = s;
        }
    return C;
}

inline Vec9 mat_vec(const Mat9& A, const Vec9& x) {
    Vec9 y{};
    for (int i = 0; i < 9; ++i) {
        double s = 0.0;
        for (int k = 0; k < 9; ++k) s += A[i * 9 + k] * x[k];
        y[i] = s;
    }
    return y;
}

inline Mat9 transpose(const Mat9& A) {
    Mat9 T;
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) T[i * 9 + j] = A[j * 9 + i];
    return T;
}

inline Mat3 inv3(const Mat3& S) {
    const double a = S[0], b = S[1], c = S[2],
                 d = S[3], e = S[4], f = S[5],
                 g = S[6], h = S[7], i = S[8];
    const double A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
    double det = a * A + b * B + c * C;
    if (std::abs(det) < 1e-12) det = (det < 0 ? -1e-12 : 1e-12);
    Mat3 inv;
    inv[0] = A / det;
    inv[1] = -(b * i - c * h) / det;
    inv[2] = (b * f - c * e) / det;
    inv[3] = B / det;
    inv[4] = (a * i - c * g) / det;
    inv[5] = -(a * f - c * d) / det;
    inv[6] = C / det;
    inv[7] = -(a * h - b * g) / det;
    inv[8] = (a * e - b * d) / det;
    return inv;
}

inline double det3(const Mat3& S) {
    return S[0] * (S[4] * S[8] - S[5] * S[7])
         - S[1] * (S[3] * S[8] - S[5] * S[6])
         + S[2] * (S[3] * S[7] - S[4] * S[6]);
}

}  // namespace imm_detail

// 动力学模型类型（对应 Python 的 _build_cv / _build_ca）
enum class DynModel { CV, CA };

struct ImmModelSpec {
    std::string name;
    DynModel dyn;
    double q;   // 过程噪声强度
};

// 带时间戳的历史位置量测（批量初始化输入）。
// 时间戳为调用层契约 TargetEstimate::timestamp_ms 原样传入；GeoPoint→NED
// 转换与新旧帧去重（timestamp 比对）在调用层（Guidance/插件）完成，
// 本库保持零依赖、只吃 NED。
struct TimedMeas {
    double t_ms = 0.0;   // 量测时间戳 ms
    Vec3i pos{};         // NED 位置 m
};

class IMMFilter {
public:
    struct Config {
        double dt = 0.1;
        double meas_sigma = 30.0;
        std::vector<ImmModelSpec> models;          // 空 = 默认三模型
        std::array<double, 9> trans_prob{};        // 3x3 行主序；全零 = 默认
        double fuse_prob_floor = 0.1;  // 融合概率截尾：低于该概率的模型
                                       // 不进融合输出（重归一），防低概率
                                       // 高噪声模型持续污染；0=不截尾
                                       //（纯概率加权）。仅影响融合输出，
                                       // 模型概率内部传播不受限（机动检测
                                       // 能力不变）
    };

    explicit IMMFilter(const Config& cfg);

    // 按量测时间戳间隔重建 F/Q（对应 Python set_dt）
    void set_dt(double dt);

    void initialize(const Vec3i& z0, double pos_sigma = 100.0,
                    double vel_sigma = 100.0);

    // 批量初始化：一次喂入带时间戳的历史量测（典型场景：雷达 1 Hz ×
    // 20 帧 ≈ 20 s）。对每轴做二次多项式（常加速度）最小二乘，在最新
    // 量测时刻估计位置/速度/加速度；量测间隔中位数设定 dt。
    // 初始化后 step 照常在最新量测时间基准上推进（与单点 initialize 兼容）。
    // hist 少于 3 个时退化为单点 initialize（取最新帧位置，速度=0）。
    void initializeHistory(const std::vector<TimedMeas>& hist,
                           double pos_sigma = 100.0,
                           double vel_sigma = 100.0,
                           double accel_sigma = 50.0);

    // 一个滤波周期；has_z=false 表示丢包（纯预测外推）
    void step(const Vec3i& z, bool has_z);

    // ---- 便捷访问（对应 Python 属性） ----
    Vec3i pos() const { return {fused_[0], fused_[1], fused_[2]}; }
    Vec3i vel() const { return {fused_[3], fused_[4], fused_[5]}; }
    Vec3i accel() const { return {fused_[6], fused_[7], fused_[8]}; }
    const std::vector<double>& mode_probs() const { return mode_probs_; }
    Mat9 fused_cov() const { return pcov_; }
    std::string dominant_model() const;

private:
    void rebuild_mats(double dt);
    // 单模型 KF；返回似然（has_z=false 时纯预测、似然取 1）
    double kf(int j, const Vec9& x, const Mat9& P, const Vec3i& z,
              bool has_z);

    Config cfg_;
    double dt_;
    std::vector<ImmModelSpec> specs_;
    int n_;
    std::vector<Mat9> f_, q_;
    double r_;                    // meas_sigma^2
    std::array<double, 9> pi_;    // 模型转移概率 3x3 行主序
    std::vector<double> mode_probs_;
    std::vector<Vec9> x_;
    std::vector<Mat9> p_;
    Vec9 fused_;
    Mat9 pcov_{};
};

}  // namespace midcourse::estimator
