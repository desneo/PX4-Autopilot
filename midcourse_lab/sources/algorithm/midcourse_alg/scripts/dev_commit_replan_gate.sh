#!/usr/bin/env bash
# 提交并同步 midcourse_alg 本次重规划门限修改
set -e
cd /mnt/d/myProject/lanjiedan/midcourse_alg
git add include/midcourse/planner/basket.h src/planner/basket.cpp src/planner/guidance.cpp
git commit -m "$(cat <<'EOF'
needReplan 触发阈值语义解耦：max 三混改与门双门限

- 删 α·|v_t|·t 项：其估计质量语义已由 Guidance 估计改善触发
  （replan_improve_ratio + plan_sigma_）覆盖，不丢功能
- 触发 = δ>噪声门 σ_pred(t_remain) 且 δ>任务门
  max(replan_shift_min_m, R_eff·tan(半视场))；任务门由捕获几何
  导出、量纲米、与剩余时间无关，解决 150m 常数门限在中远距
  抑制机动重规划的问题
- σ_pred 收拢为 basket.h 单一函数，Basket 与 Guidance 同一口径
- replan_shift_ratio 字段保留兼容旧配置，标记停用

l4_full 50 发回归：结局分布与基线逐格一致（hit 11/timeout 18/
ground 21），墙钟 15.1s vs 14.6s——α 项在这些场景本非生效门限，
timeout 病根在别处（stitch 冻结/τ 选择），另行立项
EOF
)"
git pull --rebase
git push origin main
git log --oneline -3
