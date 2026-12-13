"""
Early Brake（低速提早收油／煞車）— humanlike 2026-12

問題：塞車跟車時前車開始減速，到本車真的減速約 1.2 s，其中車端約 0.35 s，
其餘大半是 MPC 為了平順（加速度變化成本）慢慢才轉向，結果前段太晚、後段補重煞。

做法（40 km/h 以下完全生效，50 km/h 以上不介入，只會更早收、不會增加加速）：
1. 前車減速時降低 MPC 的 jerk factor（0.75 → 0.15）
2. 前車減速時，目標加速度先跟到 0.6 ×（前車加速度 + 0.1），最重 -1.0；
   車距越寬鬆作用越小，超過期望車距 2 倍不介入。真正的重煞仍由 MPC 決定

車機真 MPC 閉環模擬（104 次前車減速）：前車減速到本車減速中位 1.15 → 0.90 s。
"""

import numpy as np

V_BP = [40.0 / 3.6, 50.0 / 3.6]   # m/s，淡出區間
MAX_D = 40.0                      # m

JERK_FACTOR = 0.15
JERK_A_LEAD_BP = [-0.8, -0.2]     # m/s²，前車減速到 -0.8 完全放寬

FOLLOW_GAIN = 0.6
FOLLOW_DEADZONE = 0.1             # m/s²
FOLLOW_A_LEAD_BP = [-0.5, -0.1]   # m/s²，-0.1 開始漸進、-0.5 完全生效（避免目標瞬間跳下去）
FOLLOW_MIN = -1.0                 # m/s²
MIN_V_EGO = 0.5                   # m/s，停穩前後交給停車邏輯
GAP_T, GAP_D0 = 0.8, 3.5          # 期望車距 = 0.8 s · v + 3.5 m
GAP_RATIO_BP = [1.2, 2.0]


def _usable(lead):
  # 純影像前車的加速度雜訊大，也沒有在模擬中驗證過 → 不介入
  return lead is not None and lead.status and lead.radar


def _speed_weight(v_ego):
  return float(np.interp(v_ego, V_BP, [1.0, 0.0]))


def brake_jerk_factor(jerk_factor, v_ego, lead):
  """前車減速時降低 jerk factor；永遠 <= 原值。"""
  if not _usable(lead) or lead.dRel > MAX_D:
    return jerk_factor
  w = _speed_weight(v_ego) * float(np.interp(lead.aLeadK, JERK_A_LEAD_BP, [1.0, 0.0]))
  return jerk_factor + w * (min(JERK_FACTOR, jerk_factor) - jerk_factor)


def early_brake(a_target, v_ego, lead):
  """前車減速時先跟著收；永遠 <= 原本的 a_target。"""
  if not _usable(lead) or v_ego < MIN_V_EGO or lead.aLeadK > -FOLLOW_DEADZONE:
    return a_target
  gap_ratio = lead.dRel / (GAP_T * v_ego + GAP_D0)
  w = (_speed_weight(v_ego) * float(np.interp(gap_ratio, GAP_RATIO_BP, [1.0, 0.0])) *
       float(np.interp(lead.aLeadK, FOLLOW_A_LEAD_BP, [1.0, 0.0])))
  follow = max(FOLLOW_GAIN * (lead.aLeadK + FOLLOW_DEADZONE), FOLLOW_MIN)
  return min(a_target, a_target + w * (follow - a_target))
