// IMM 交互多模型目标状态估计器 C++ 孪生：逐拍镜像
// interceptor_sim/estimation/imm.py（Python 黄金参考）。
//
// 纪律：变量名、运算顺序、分支结构与 Python 版一致；矩阵维度固定
// （状态 9 维 [x,y,z,vx,vy,vz,ax,ay,az]，量测 3 维位置），零依赖——
// 3588 上 g++ 直接编译。
//
// 已知舍入差异：Python 侧 3x3 求逆走 LAPACK LU，本文件用伴随矩阵闭式
// 解——数学等价，末位舍入不同，对拍容差放宽到 1e-9（相对）。
#include "midcourse/estimator/imm.h"

#include <algorithm>
#include <cmath>

namespace midcourse::estimator {

IMMFilter::IMMFilter(const Config& cfg) : cfg_(cfg), dt_(cfg.dt) {
    specs_ = cfg.models.empty()
                 ? std::vector<ImmModelSpec>{{"CV", DynModel::CV, 1.0},
                                             {"CA", DynModel::CA, 50.0},
                                             {"MA", DynModel::CA, 1000.0}}
                 : cfg.models;
    n_ = static_cast<int>(specs_.size());
    rebuild_mats(dt_);
    r_ = cfg.meas_sigma * cfg.meas_sigma;      // H=[I,0,0] → R 标量化

    bool zero = true;
    for (double p : cfg.trans_prob) zero &= (p == 0.0);
    // 默认转移矩阵：泄漏率较经典值（0.06/0.04...）降 4 倍——经典值面向
    // 10~20 Hz 雷达，2 Hz 数据链下等于每 12.5 s 假跳一次机动模型，
    // 高 q 机动模型的微分噪声以 ~20% 常驻概率污染融合输出（实测融合
    // σ_v 9 m/s vs 单 CV 2 m/s）；模型切换交给似然驱动，先验泄漏宁小
    pi_ = zero ? std::array<double, 9>{0.975, 0.015, 0.010,
                                       0.0125, 0.975, 0.0125,
                                       0.0125, 0.0375, 0.950}
               : cfg.trans_prob;

    mode_probs_.assign(n_, 1.0 / n_);
    x_.assign(n_, Vec9{});
    p_.assign(n_, Mat9{});
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < 9; ++i) p_[j][i * 9 + i] = 1e4;
    fused_ = Vec9{};
}

void IMMFilter::set_dt(double dt) {
    if (std::abs(dt - dt_) < 1e-12) return;
    dt_ = dt;
    rebuild_mats(dt);
}

void IMMFilter::initialize(const Vec3i& z0, double pos_sigma,
                           double vel_sigma) {
    for (int j = 0; j < n_; ++j) {
        x_[j] = Vec9{};
        x_[j][0] = z0[0]; x_[j][1] = z0[1]; x_[j][2] = z0[2];
        p_[j] = Mat9{};
        for (int i = 0; i < 3; ++i) {
            p_[j][i * 9 + i] = pos_sigma * pos_sigma;
            p_[j][(i + 3) * 9 + (i + 3)] = vel_sigma * vel_sigma;
            p_[j][(i + 6) * 9 + (i + 6)] = 50.0 * 50.0;
        }
    }
    for (int i = 0; i < 3; ++i) fused_[i] = z0[i];
    for (int i = 3; i < 9; ++i) fused_[i] = 0.0;
    pcov_ = Mat9{};
    const double d0[3] = {pos_sigma * pos_sigma, vel_sigma * vel_sigma,
                          50.0 * 50.0};
    for (int b = 0; b < 3; ++b)
        for (int i = 0; i < 3; ++i)
            pcov_[(b * 3 + i) * 9 + (b * 3 + i)] = d0[b];
}

void IMMFilter::initializeHistory(const std::vector<TimedMeas>& hist,
                                  double pos_sigma, double vel_sigma,
                                  double accel_sigma) {
    using namespace imm_detail;
    if (hist.empty()) return;

    std::vector<TimedMeas> h = hist;
    std::sort(h.begin(), h.end(),
              [](const TimedMeas& a, const TimedMeas& b) {
                  return a.t_ms < b.t_ms;
              });
    const Vec3i z_last = h.back().pos;

    if (h.size() < 3) {          // 历史不足：退化为单点初始化
        initialize(z_last, pos_sigma, vel_sigma);
        return;
    }

    // 量测间隔中位数（秒）设定 dt；无效间隔则保持构造默认
    std::vector<double> dts;
    for (size_t i = 1; i < h.size(); ++i)
        dts.push_back((h[i].t_ms - h[i - 1].t_ms) / 1000.0);
    std::sort(dts.begin(), dts.end());
    const double dt_med = dts[dts.size() / 2];
    if (dt_med > 1e-9) set_dt(dt_med);

    // 每轴二次多项式拟合 x(τ) = c0 + c1·τ + ½·c2·τ²，
    // τ = t − t_last（秒，≤ 0）；正规方程 3x3 闭式求解。
    // 最新量测时刻即初始时刻：c0/c1/c2 直接作为初始位置/速度/加速度。
    const double t0 = h.back().t_ms;
    double c[3][3] = {};         // [轴][0=pos 1=vel 2=accel]
    for (int a = 0; a < 3; ++a) {
        Mat3 G{};                // G = Σ r rᵀ，r = [1, τ, τ²/2]
        Vec3i bvec{};
        for (const auto& m : h) {
            const double ts = (m.t_ms - t0) / 1000.0;
            const double r[3] = {1.0, ts, 0.5 * ts * ts};
            for (int i = 0; i < 3; ++i) {
                bvec[i] += r[i] * m.pos[a];
                for (int j = 0; j < 3; ++j)
                    G[i * 3 + j] += r[i] * r[j];
            }
        }
        const Mat3 G_inv = inv3(G);
        for (int i = 0; i < 3; ++i) {
            double s = 0.0;
            for (int j = 0; j < 3; ++j) s += G_inv[i * 3 + j] * bvec[j];
            c[a][i] = s;
        }
    }

    // 初始状态写入所有模型；协方差按给定不确定度对角置位（与单点
    // 初始化同一模式）；模型概率保持构造时的均匀分布
    for (int j = 0; j < n_; ++j) {
        x_[j] = Vec9{};
        for (int a = 0; a < 3; ++a) {
            x_[j][a]     = c[a][0];
            x_[j][a + 3] = c[a][1];
            x_[j][a + 6] = c[a][2];
        }
        p_[j] = Mat9{};
        for (int i = 0; i < 3; ++i) {
            p_[j][i * 9 + i] = pos_sigma * pos_sigma;
            p_[j][(i + 3) * 9 + (i + 3)] = vel_sigma * vel_sigma;
            p_[j][(i + 6) * 9 + (i + 6)] = accel_sigma * accel_sigma;
        }
    }
    for (int a = 0; a < 3; ++a) {
        fused_[a]     = c[a][0];
        fused_[a + 3] = c[a][1];
        fused_[a + 6] = c[a][2];
    }
    pcov_ = Mat9{};
    const double d0[3] = {pos_sigma * pos_sigma, vel_sigma * vel_sigma,
                          accel_sigma * accel_sigma};
    for (int b = 0; b < 3; ++b)
        for (int i = 0; i < 3; ++i)
            pcov_[(b * 3 + i) * 9 + (b * 3 + i)] = d0[b];
}

void IMMFilter::step(const Vec3i& z, bool has_z) {
    // 1. 混合概率与混合状态
    std::vector<double> c_bar(n_, 0.0);
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i)
            c_bar[j] += pi_[i * 3 + j] * mode_probs_[i];
    for (int j = 0; j < n_; ++j)
        c_bar[j] = std::max(c_bar[j], 1e-12);

    std::vector<Vec9> x_mix(n_);
    std::vector<Mat9> p_mix(n_);
    for (int j = 0; j < n_; ++j) {
        Vec9 xm{};
        Mat9 pm{};
        for (int i = 0; i < n_; ++i) {
            const double mu = pi_[i * 3 + j] * mode_probs_[i] / c_bar[j];
            for (int k = 0; k < 9; ++k) xm[k] += mu * x_[i][k];
        }
        for (int i = 0; i < n_; ++i) {
            const double mu = pi_[i * 3 + j] * mode_probs_[i] / c_bar[j];
            Vec9 dx;
            for (int k = 0; k < 9; ++k) dx[k] = x_[i][k] - xm[k];
            for (int r = 0; r < 9; ++r)
                for (int c = 0; c < 9; ++c)
                    pm[r * 9 + c] +=
                        mu * (p_[i][r * 9 + c] + dx[r] * dx[c]);
        }
        x_mix[j] = xm;
        p_mix[j] = pm;
    }

    // 2. 各模型滤波 + 似然
    std::vector<double> likes(n_);
    for (int j = 0; j < n_; ++j)
        likes[j] = kf(j, x_mix[j], p_mix[j], z, has_z);

    // 3. 模型概率更新
    double total = 0.0;
    for (int j = 0; j < n_; ++j) {
        mode_probs_[j] = likes[j] * c_bar[j];
        total += mode_probs_[j];
    }
    if (total > 1e-300) {
        for (int j = 0; j < n_; ++j) mode_probs_[j] /= total;
    } else {
        double cs = 0.0;
        for (int j = 0; j < n_; ++j) cs += c_bar[j];
        for (int j = 0; j < n_; ++j) mode_probs_[j] = c_bar[j] / cs;
    }

    // 4. 融合输出（可选概率截尾：见 Config.fuse_prob_floor）
    std::vector<double> w(mode_probs_);
    if (cfg_.fuse_prob_floor > 0.0) {
        double wsum = 0.0;
        for (int j = 0; j < n_; ++j) {
            if (w[j] < cfg_.fuse_prob_floor) w[j] = 0.0;
            wsum += w[j];
        }
        if (wsum < 1e-12) {          // 全被截（数值保底）：退回原概率
            w = mode_probs_;
        } else {
            for (int j = 0; j < n_; ++j) w[j] /= wsum;
        }
    }
    Vec9 xf{};
    Mat9 pf{};
    for (int j = 0; j < n_; ++j)
        for (int k = 0; k < 9; ++k) xf[k] += w[j] * x_[j][k];
    for (int j = 0; j < n_; ++j) {
        Vec9 dx;
        for (int k = 0; k < 9; ++k) dx[k] = x_[j][k] - xf[k];
        for (int r = 0; r < 9; ++r)
            for (int c = 0; c < 9; ++c)
                pf[r * 9 + c] +=
                    w[j] * (p_[j][r * 9 + c] + dx[r] * dx[c]);
    }
    fused_ = xf;
    pcov_ = pf;   // 融合协方差（NEES 等一致性检验用）
}

std::string IMMFilter::dominant_model() const {
    return specs_[static_cast<int>(std::distance(
               mode_probs_.begin(),
               std::max_element(mode_probs_.begin(), mode_probs_.end())))]
        .name;
}

void IMMFilter::rebuild_mats(double dt) {
    f_.assign(n_, Mat9{});
    q_.assign(n_, Mat9{});
    // 轴索引 [0,3,6] [1,4,7] [2,5,8]（与 Python _axis_indices 一致）
    static const int idx[3][3] = {{0, 3, 6}, {1, 4, 7}, {2, 5, 8}};
    for (int m = 0; m < n_; ++m) {
        const bool cv = specs_[m].dyn == DynModel::CV;
        const double q = specs_[m].q;
        // Fa: CV 加速度阻尼回零；CA 加速度保持
        const double fa[9] = {1.0, dt, 0.5 * dt * dt,
                              0.0, 1.0, dt,
                              0.0, 0.0, cv ? 0.0 : 1.0};
        double qa[9];
        if (cv) {
            // 对应 Python：Qa = q*[[dt³/3, dt²/2, 0],[dt²/2, dt, 0],[0,0,0.01]]
            qa[0] = q * dt * dt * dt / 3; qa[1] = q * dt * dt / 2;
            qa[2] = 0.0;
            qa[3] = q * dt * dt / 2;      qa[4] = q * dt;
            qa[5] = 0.0;
            qa[6] = 0.0; qa[7] = 0.0; qa[8] = 0.01 * q;
        } else {
            const double d2 = dt * dt, d3 = d2 * dt, d4 = d3 * dt,
                         d5 = d4 * dt;
            qa[0] = q * d5 / 20; qa[1] = q * d4 / 8;  qa[2] = q * d3 / 6;
            qa[3] = q * d4 / 8;  qa[4] = q * d3 / 3;  qa[5] = q * d2 / 2;
            qa[6] = q * d3 / 6;  qa[7] = q * d2 / 2;  qa[8] = q * dt;
        }
        for (const auto& ax : idx)
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) {
                    f_[m][ax[r] * 9 + ax[c]] = fa[r * 3 + c];
                    q_[m][ax[r] * 9 + ax[c]] = qa[r * 3 + c];
                }
    }
}

double IMMFilter::kf(int j, const Vec9& x, const Mat9& P, const Vec3i& z,
                     bool has_z) {
    using namespace imm_detail;
    const Vec9 x_p = mat_vec(f_[j], x);
    Mat9 P_p = mat_mul(mat_mul(f_[j], P), transpose(f_[j]));
    for (int k = 0; k < 81; ++k) P_p[k] += q_[j][k];
    if (!has_z) {
        x_[j] = x_p;
        p_[j] = P_p;
        return 1.0;
    }
    // H=[I,0,0]：nu = z - x_p[0:3]，S = P_p 左上 3x3 + R（标量化）
    Vec3i nu{z[0] - x_p[0], z[1] - x_p[1], z[2] - x_p[2]};
    Mat3 S;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
            S[r * 3 + c] = P_p[r * 9 + c];
            if (r == c) S[r * 3 + c] += r_;
        }
    const Mat3 S_inv = inv3(S);
    // K = P_p[:, 0:3] @ S_inv（9x3）
    std::array<double, 27> K{};
    for (int r = 0; r < 9; ++r)
        for (int c = 0; c < 3; ++c) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k)
                s += P_p[r * 9 + k] * S_inv[k * 3 + c];
            K[r * 3 + c] = s;
        }
    Vec9 x_u;
    for (int r = 0; r < 9; ++r) {
        x_u[r] = x_p[r];
        for (int c = 0; c < 3; ++c) x_u[r] += K[r * 3 + c] * nu[c];
    }
    // P_u = (I - K@H) @ P_p = P_p - K @ P_p[0:3, :]
    Mat9 P_u = P_p;
    for (int r = 0; r < 9; ++r)
        for (int c = 0; c < 9; ++c) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k)
                s += K[r * 3 + k] * P_p[k * 9 + c];
            P_u[r * 9 + c] -= s;
        }
    x_[j] = x_u;
    p_[j] = P_u;
    // 高斯似然
    double quad = 0.0;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) quad += nu[r] * S_inv[r * 3 + c] * nu[c];
    const double det_S = std::max(det3(S), 1e-12);
    const double like =
        std::exp(-0.5 * quad) /
        std::sqrt(std::pow(2.0 * M_PI, 3) * det_S);
    return std::max(like, 1e-300);
}

}  // namespace midcourse::estimator
