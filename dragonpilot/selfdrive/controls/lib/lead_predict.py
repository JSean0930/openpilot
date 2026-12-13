"""
Lead Predict（前車軌跡預測）— humanlike 2026-12

問題：MPC 用雷達「現在的」前車加速度往後外推。前車起步／補油後常常馬上又收油，外推會一路加速上去：
13 小時 rlog（前車 0.5 m/s 以上、90 m 內），前車正在加速但接著轉慢時，4 秒後車速平均高估 4.0 m/s。

做法：把模型預測的前車「速度變化量」和雷達外推混合（只借形狀，起點永遠是雷達的距離與車速）。
前車正在煞車時取兩者較低的速度：單純混合會在前車煞車時變樂觀（2 秒高估 +0.93 → +1.26 m/s），不可以用。

離線結果（前車車速預測 RMSE，現況 → 本模組）：1 s 0.63 → 0.52、2 s 1.25 → 1.00、4 s 2.19 → 1.74；
高估超過 2 m/s 的比例 2 s 5% → 2%、4 s 17% → 11%。70 km/h 以上沒有改善 → 淡出。

車機真 MPC 閉環（一般模式）：前車煞車 150 段最重煞平均輕 0.08、走走停停 58 段輕 0.13 m/s²；起步不受影響。
實驗模式下差異很小（e2e 已先壓住）。
"""

import math
import numpy as np

ENABLED = True

RADAR_TO_CAMERA = 1.52                # m，模型距離以相機為原點
MODEL_T = np.array([0., 2., 4., 6., 8., 10.])

MIN_PROB = 0.5
MAX_DV = 4.0                          # m/s，模型與雷達的前車速度差超過此值 → 看的不是同一台車
MAX_DX, MAX_DX_RATIO = 5.0, 0.2       # m、比例，距離差

W_BP = [8.0, 13.0]                    # m/s
W_RADAR = [0.30, 0.50]
W_MODEL = [0.57, 0.50]
FADE_BP = [19.4, 22.2]                # m/s，70 → 80 km/h 淡出回雷達外推
PROB_BP = [0.5, 0.8]
SAFE_A_LEAD_BP = [-0.5, -0.1]         # m/s²，前車減速到 -0.5 完全取較低值


def _finite(x):
  return all(math.isfinite(q) for q in x)


def model_lead_dv(model_lead, d_rel, v_lead, t_idxs):
  """模型預測的前車速度變化量（對應 t_idxs）；和雷達前車對不上或資料不完整時回傳 None。"""
  if model_lead is None:
    return None
  # capnp list 不能切片，一律先轉成 list
  x, v = list(model_lead.x), list(model_lead.v)
  if len(v) != len(MODEL_T) or len(x) != len(MODEL_T) or not _finite(x) or not _finite(v) or model_lead.prob < MIN_PROB:
    return None
  if abs(v[0] - v_lead) > MAX_DV or abs(x[0] - RADAR_TO_CAMERA - d_rel) > max(MAX_DX, MAX_DX_RATIO * d_rel):
    return None
  return np.interp(t_idxs, MODEL_T, np.array(v) - v[0])


def blend_lead_speed(v_traj, v_ego, lead, model_lead, t_idxs):
  """v_traj：雷達外推的前車車速軌跡。回傳混合後的軌跡。"""
  if not ENABLED or not lead.radar:
    return v_traj
  dv_model = model_lead_dv(model_lead, lead.dRel, lead.vLead, t_idxs)
  if dv_model is None:
    return v_traj
  v0 = max(float(lead.vLead), 0.0)
  mix = v0 + float(np.interp(v_ego, W_BP, W_RADAR)) * (v_traj - v0) + float(np.interp(v_ego, W_BP, W_MODEL)) * dv_model
  mix = np.maximum(mix, 0.0)
  safe = float(np.interp(lead.aLeadK, SAFE_A_LEAD_BP, [1.0, 0.0]))
  mix = safe * np.minimum(mix, v_traj) + (1.0 - safe) * mix
  w = float(np.interp(v_ego, FADE_BP, [1.0, 0.0])) * float(np.interp(model_lead.prob, PROB_BP, [0.0, 1.0]))
  return v_traj + w * (mix - v_traj)
