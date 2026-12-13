#!/usr/bin/env python3
import math
import numpy as np
from collections import deque
from typing import Any

import capnp
from cereal import messaging, log, car
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL, Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.common.simple_kalman import KF1D


# ====================== 可調參數區（TUNING PARAMS） ======================

LEAD_ACCEL_TAU_V_EGO_BP = [0.0, 5.0, 10.0, 30.0]
LEAD_ACCEL_TAU_V_EGO_V  = [0.3, 0.45, 1.50, 2.00]

LEAD_ACCEL_CONST_ACCEL_THRESH = 0.25 

# 🌟 優化 1：將原本寫死的視覺門檻，改為基於速度動態生成 (不再使用固定的 VISION_PROB_MIN)
RADAR_OVERRIDE_PROB = 0.60

SENSOR_FUSION_ENABLE = True

VISION_V_REL_TAU = 0.10 
VISION_A_LEAD_TAU = 0.15 

VISION_PROB_LOCK = 0.40   
VISION_PROB_UNLOCK = 0.20 

# 雷達 dRel 互補濾波：|vRel| (m/s) -> 時間常數 τ (s)
DREL_FILTER_VREL_BP = [0.0, 2.0, 5.0]
DREL_FILTER_TAU_V   = [0.25, 0.12, 0.05]
DREL_SNAP_CLOSER = 1.0   # m，量測比預測近超過此值 → 直接採用量測
DREL_SNAP_ANY = 4.0      # m，任一方向差距超過此值 → 直接採用量測（換反射點/新目標）
# =======================================================================

_LEAD_ACCEL_TAU = 0.8 

# humanlike 1211：低速自適應前車加速度估計
# 原本固定增益的 KF 估前車加速度平均晚 0.45 s；低速時又改用影像模型的加速度，實測（rlog 69-7a，40 km/h 以下
# 151 次前車煞車 >0.8 m/s²）兩秒內漏抓 109 次。改成：平常用原增益（雜訊小），一旦雷達速度偏離估計
# （殘差平滑後超過門檻）就漸進切到 12 倍 β 的高增益。radard 回放（223 段）前車 >4 km/h 開始的煞車：
# 漏抓 32/75 → 2/75；停等抖動 0.57 → 0.51、平穩誤報 1.5% → 1.0%。
# 只在低速生效，15 m/s 以上用原本 KF 公式。
LEAD_KF_ADAPT_V_EGO_BP = [10.0, 15.0]   # m/s
LEAD_KF_ADAPT_V = [1.0, 0.0]
LEAD_KF_ADAPT_GAIN_SCALE = 12.0         # 高增益時 β 為原本的倍數（α 依 α-β 最佳關係）
LEAD_KF_ADAPT_RESID_TH = 0.10           # m/s，殘差平滑值超過此值開始提高增益，兩倍時全開
LEAD_KF_ADAPT_RESID_TAU = 0.30          # s，殘差平滑時間常數（0.15 時停等抖動 0.76，高於原本）
# 前車停住時的加速度都是雷達雜訊（車速跳動可達 ±0.45 m/s）→ 歸零。49.5 分鐘停等回放：假加速 >0.3 由 201 次降到 1 次
LEAD_KF_STOPPED_V = 0.3                 # m/s，估計車速
LEAD_KF_STOPPED_V_RAW = 0.5             # m/s，雷達原始車速
# 低速時影像加速度的融合權重（原本 0/10/15 m/s → 1.0/0.7/0.0）。影像模型低速煞車漏抓 114/151，改為全用雷達。
VISION_A_WEIGHT_V_EGO_BP = [0.0, 10.0, 15.0]
VISION_A_WEIGHT_V = [0.0, 0.0, 0.0]

SPEED, ACCEL = 0, 1

V_EGO_STATIONARY = 4.

RADAR_TO_CENTER = 2.7
RADAR_TO_CAMERA = 1.52
Y_MATCH_TOL = 2.0    # m，雷達與視覺前車左右位置差上限（約半條車道多一點）
Y_MATCH_V_TOL = 3.0  # m/s（約 11 km/h），左右差超過上限時，車速差也超過這個才拒絕配對
Y_MATCH_MIN_V_EGO = 15.0  # m/s（54 km/h），低於此車速不做旁車道檢查


class KalmanParams:
  def __init__(self, dt: float):
    assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
    self.A = [[1.0, dt], [0.0, 1.0]]
    self.C = [1.0, 0.0]

    dts = [i * 0.01 for i in range(1, 21)]
    K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
          0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
          0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
          0.35353899, 0.36200124]
    K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
          0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
          0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
          0.26393339, 0.26278425]
    self.K = [[np.interp(dt, dts, K0)], [np.interp(dt, dts, K1)]]
    self.dt = dt
    beta_hi = self.K[1][0] * dt * LEAD_KF_ADAPT_GAIN_SCALE
    self.K_hi = [(math.sqrt(beta_hi * beta_hi + 8.0 * beta_hi) - beta_hi) / 2.0, beta_hi / dt]


class Track:
  def __init__(self, identifier: int, v_lead: float, kalman_params: KalmanParams):
    self.identifier = identifier
    self.cnt = 0

    self.aLeadTau = FirstOrderFilter(_LEAD_ACCEL_TAU, 0.45, DT_MDL)

    self.K_A = kalman_params.A
    self.K_C = kalman_params.C
    self.K_K = kalman_params.K
    self.kf = KF1D([[v_lead], [0.0]], self.K_A, self.K_C, self.K_K)
    self.kf_dt = kalman_params.dt
    self.kf_K_hi = kalman_params.K_hi
    self.kf_resid = 0.0

    self.filtered_dRel = 0.0
    self.dRel_initialized = False

  def update(self, d_rel: float, y_rel: float, v_rel: float,
             v_lead: float, measured: float, v_ego: float):
             
    if not self.dRel_initialized:
      self.filtered_dRel = d_rel
      self.dRel_initialized = True
    else:
      # 互補濾波：以 vRel 積分做預測（高頻），以雷達量測修正（低頻）。
      # 時間常數依 |vRel| 調整：相對速度大（切入/急煞/快速接近）時幾乎直接信任雷達，
      # 穩定跟車時只濾掉雜訊。原本固定 95%/85% 的運動學信任 ≈ τ 1.0 s，vRel 有偏差時距離會漂移。
      predicted_dRel = self.filtered_dRel + (v_rel * DT_MDL)
      innovation = d_rel - predicted_dRel
      tau = float(np.interp(abs(v_rel), DREL_FILTER_VREL_BP, DREL_FILTER_TAU_V))
      if innovation < -DREL_SNAP_CLOSER or abs(innovation) > DREL_SNAP_ANY:
        # 量測顯示「比預測更近」超過門檻（安全方向），或差距大到像換了反射點/目標：直接採用量測
        self.filtered_dRel = d_rel
      else:
        alpha = DT_MDL / (tau + DT_MDL)
        self.filtered_dRel = predicted_dRel + alpha * innovation

    self.dRel = self.filtered_dRel
    self.yRel = y_rel
    self.vRel = v_rel
    self.vLead = v_lead
    self.measured = measured

    gate = 0.0
    if self.cnt > 0:
      x0, x1 = self.kf.x0_0, self.kf.x1_0
      resid = self.vLead - x0   # 與 KF1D 相同的殘差定義（未預測），w=0 時結果與原本 KF1D 完全一致
      self.kf_resid += DT_MDL / (LEAD_KF_ADAPT_RESID_TAU + DT_MDL) * (abs(resid) - self.kf_resid)
      gate = float(np.interp(v_ego, LEAD_KF_ADAPT_V_EGO_BP, LEAD_KF_ADAPT_V))
      w = gate * min(max((self.kf_resid - LEAD_KF_ADAPT_RESID_TH) / LEAD_KF_ADAPT_RESID_TH, 0.0), 1.0)
      if w > 0.0:
        k0 = self.K_K[0][0] + w * (self.kf_K_hi[0] - self.K_K[0][0])
        k1 = self.K_K[1][0] + w * (self.kf_K_hi[1] - self.K_K[1][0])
        self.kf.set_x([[x0 + self.kf_dt * x1 + k0 * resid], [x1 + k1 * resid]])
      else:
        self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[SPEED][0])
    self.aLeadK = float(self.kf.x[ACCEL][0])
    if gate > 0.0 and self.vLeadK < LEAD_KF_STOPPED_V and self.vLead < LEAD_KF_STOPPED_V_RAW:
      # 連 KF 內部的加速度一起清掉，否則負向雜訊之後會反彈成假加速（12/12 12:46 因此放開煞車往前滑）
      self.kf.set_x([[max(self.vLeadK, 0.0)], [0.0]])
      self.aLeadK = 0.0

    base_tau = float(np.interp(v_ego, LEAD_ACCEL_TAU_V_EGO_BP, LEAD_ACCEL_TAU_V_EGO_V))

    if abs(self.aLeadK) < LEAD_ACCEL_CONST_ACCEL_THRESH:
      self.aLeadTau.x = base_tau
    else:
      self.aLeadTau.update(0.0)

    self.cnt += 1

  def get_RadarState(self, model_prob: float = 0.0):
    return {
      "dRel": float(self.dRel),
      "yRel": float(self.yRel),
      "vRel": float(self.vRel),
      "vLead": float(self.vLead),
      "vLeadK": float(self.vLeadK),
      "aLeadK": float(self.aLeadK),
      "aLeadTau": float(self.aLeadTau.x),
      "status": True,
      "fcw": self.is_potential_fcw(model_prob),
      "modelProb": model_prob,
      "radar": True,
      "radarTrackId": self.identifier,
    }

  def potential_low_speed_lead(self, v_ego: float):
    return abs(self.yRel) < 1.0 and (v_ego < V_EGO_STATIONARY) and (0.75 < self.dRel < 25)

  def is_potential_fcw(self, model_prob: float):
    return model_prob > .9

  def __str__(self):
    return f"x: {self.dRel:4.1f}  y: {self.yRel:4.1f}  v: {self.vRel:4.1f}  a: {self.aLeadK:4.1f}"


class VisionLeadState:
  def __init__(self):
    self.active = False
    self.v_rel_filter = FirstOrderFilter(0.0, VISION_V_REL_TAU, DT_MDL)
    self.a_lead_filter = FirstOrderFilter(0.0, VISION_A_LEAD_TAU, DT_MDL)

  def update(self, prob: float, v_rel_raw: float, a_lead_raw: float) -> bool:
    if self.active:
      if prob < VISION_PROB_UNLOCK:
        self.active = False
    else:
      if prob > VISION_PROB_LOCK:
        self.active = True
        self.v_rel_filter.x = v_rel_raw
        self.a_lead_filter.x = a_lead_raw

    if self.active:
      self.v_rel_filter.update(v_rel_raw)
      self.a_lead_filter.update(a_lead_raw)

    return self.active


def laplacian_pdf(x: float, mu: float, b: float):
  b = max(b, 1e-4)
  return math.exp(-abs(x-mu)/b)


def match_vision_to_track(v_ego: float, lead: capnp._DynamicStructReader, tracks: dict[int, Track]):
  offset_vision_dist = lead.x[0] - RADAR_TO_CAMERA

  def prob(c):
    prob_d = laplacian_pdf(c.dRel, offset_vision_dist, lead.xStd[0])
    prob_y = laplacian_pdf(c.yRel, -lead.y[0], lead.yStd[0])
    prob_v = laplacian_pdf(c.vRel + v_ego, lead.v[0], lead.vStd[0])
    return prob_d * prob_y * prob_v

  track = max(tracks.values(), key=prob)

  dist_tolerance = float(np.interp(v_ego, [0.0, 25.0], [8.0, 4.0]))
  dist_sane = abs(track.dRel - offset_vision_dist) < max([(offset_vision_dist) * 0.25, dist_tolerance])
  vel_sane = (abs(track.vRel + v_ego - lead.v[0]) < 10.0) or (v_ego + track.vRel > 3.0)
  # 旁車道檢查：雷達目標和視覺前車「左右差 > 2 m 且車速差 > 11 km/h」→ 是旁邊車道的另一台車，不配對
  # （2026-12-11：00000070、0000007a 同一地點把旁車道 67–72 km/h 慢車誤配成前車而減速）
  # 只看左右會誤擋彎道中的真前車，所以兩個條件同時成立才拒絕；全部紀錄高信心配對中只佔 0.06%
  # 只在 54 km/h 以上生效：低速走走停停維持原本行為
  y_sane = (v_ego < Y_MATCH_MIN_V_EGO) or (abs(track.yRel - (-lead.y[0])) < Y_MATCH_TOL) or \
           (abs(track.vRel + v_ego - lead.v[0]) < Y_MATCH_V_TOL)

  if dist_sane and vel_sane and y_sane:
    return track
  return None


def get_lead(v_ego: float, ready: bool, tracks: dict[int, Track], lead_msg: capnp._DynamicStructReader,
             model_v_ego: float, vision_state: VisionLeadState, low_speed_override: bool = True) -> dict[str, Any]:

  lead_v_rel_pred_raw = lead_msg.v[0] - model_v_ego
  a_lead_raw = float(lead_msg.a[0])

  vision_active = False
  if ready:
    vision_active = vision_state.update(lead_msg.prob, lead_v_rel_pred_raw, a_lead_raw)

  vision_dict: dict[str, Any] = {"status": False}
  if vision_active:
    base_tau = float(np.interp(v_ego, LEAD_ACCEL_TAU_V_EGO_BP, LEAD_ACCEL_TAU_V_EGO_V))
    if abs(vision_state.a_lead_filter.x) < LEAD_ACCEL_CONST_ACCEL_THRESH:
      vision_tau = base_tau
    else:
      vision_tau = 0.0

    is_standstill = (v_ego < 0.4) and (abs(v_ego + vision_state.v_rel_filter.x) < 0.5)
    
    if is_standstill:
      final_v_rel = -v_ego  
      final_v_lead = 0.0
      final_a_lead = 0.0
      vision_tau = 4.0      
    else:
      final_v_rel = float(vision_state.v_rel_filter.x)
      final_v_lead = float(v_ego + vision_state.v_rel_filter.x)
      final_a_lead = float(vision_state.a_lead_filter.x)

    vision_dict = {
      "dRel": float(lead_msg.x[0] - RADAR_TO_CAMERA),
      "yRel": float(-lead_msg.y[0]),
      "vRel": final_v_rel,
      "vLead": final_v_lead,
      "vLeadK": final_v_lead,
      "aLeadK": final_a_lead,
      "aLeadTau": float(vision_tau),
      "fcw": False,
      "modelProb": float(lead_msg.prob),
      "status": True,
      "radar": False,
      "radarTrackId": -1,
    }

  lead_dict: dict[str, Any] = {"status": False}
  
  if SENSOR_FUSION_ENABLE:
    track = None
    # 🌟 優化 2：動態視覺機率門檻 (Dynamic Vision Probability Threshold)
    # 在 0 km/h 塞車時，前車太大台導致 AI 信心度下降，我們把門檻放寬到 20% (0.20)。
    # 高速巡航時，要求較高的 40% (0.40) 信心度以防誤判。
    dynamic_vision_prob_min = float(np.interp(v_ego, [0.0, 20.0], [0.20, 0.40]))

    if len(tracks) > 0 and ready and lead_msg.prob > dynamic_vision_prob_min:
      track = match_vision_to_track(v_ego, lead_msg, tracks)

    if track is not None:
      radar_dict = track.get_RadarState(lead_msg.prob)
      
      if vision_active:
        fused_dict = radar_dict.copy()
        fused_dict["yRel"] = vision_dict["yRel"]
        fused_dict["modelProb"] = vision_dict["modelProb"]

        # 加速度融合：權重見 VISION_A_WEIGHT_V（humanlike 1211 起全用雷達；低速改由自適應 KF 處理雜訊）。
        vision_a_weight = float(np.interp(v_ego, VISION_A_WEIGHT_V_EGO_BP, VISION_A_WEIGHT_V))
        fused_a = (1.0 - vision_a_weight) * radar_dict["aLeadK"] + vision_a_weight * vision_dict["aLeadK"]
        fused_dict["aLeadK"] = fused_a

        lead_dict = fused_dict
      else:
        lead_dict = radar_dict
    else:
      if vision_active:
        lead_dict = vision_dict

  if low_speed_override:
    low_speed_tracks = [c for c in tracks.values() if c.potential_low_speed_lead(v_ego)]
    if len(low_speed_tracks) > 0:
      closest_track = min(low_speed_tracks, key=lambda c: c.dRel)
      
      if (not lead_dict.get("status", False)) or ((closest_track.dRel < lead_dict.get("dRel", float('inf'))) and closest_track.dRel < 10.0):
        lead_dict = closest_track.get_RadarState()

  return lead_dict


class RadarD:
  def __init__(self, delay: float = 0.0):
    self.current_time = 0.0

    self.tracks: dict[int, Track] = {}
    self.kalman_params = KalmanParams(DT_MDL)

    self.vision_state_lead_one = VisionLeadState()
    self.vision_state_lead_two = VisionLeadState()

    self.v_ego = 0.0
    self.v_ego_hist = deque([0.0], maxlen=int(round(delay / DT_MDL)) + 1)
    self.last_v_ego_frame = -1

    self.radar_state: capnp._DynamicStructBuilder | None = None
    self.radar_state_valid = False

    self.ready = False

  def update(self, sm: messaging.SubMaster, rr: car.RadarData):
    self.ready = sm.seen["modelV2"]
    self.current_time = 1e-9 * max(sm.logMonoTime.values())

    if sm.recv_frame["carState"] != self.last_v_ego_frame:
      self.v_ego = sm["carState"].vEgo
      self.v_ego_hist.append(self.v_ego)
      self.last_v_ego_frame = sm.recv_frame["carState"]

    ar_pts = {pt.trackId: [pt.dRel, pt.yRel, pt.vRel, pt.measured] for pt in rr.points}

    for ids in list(self.tracks.keys()):
      if ids not in ar_pts:
        self.tracks.pop(ids, None)

    for ids in ar_pts:
      rpt = ar_pts[ids]
      v_lead = rpt[2] + self.v_ego_hist[0]

      if ids not in self.tracks:
        self.tracks[ids] = Track(ids, v_lead, self.kalman_params)

      self.tracks[ids].update(rpt[0], rpt[1], rpt[2], v_lead, rpt[3], self.v_ego_hist[0])

    self.radar_state_valid = sm.all_checks()
    self.radar_state = log.RadarState.new_message()
    self.radar_state.mdMonoTime = sm.logMonoTime["modelV2"]
    self.radar_state.radarErrors = rr.errors
    self.radar_state.carStateMonoTime = sm.logMonoTime["carState"]

    if len(sm["modelV2"].velocity.x):
      model_v_ego = sm["modelV2"].velocity.x[0]
    else:
      model_v_ego = self.v_ego

    leads_v3 = sm["modelV2"].leadsV3
    if len(leads_v3) > 1:
      self.radar_state.leadOne = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[0], model_v_ego,
                                          self.vision_state_lead_one, low_speed_override=True)
      self.radar_state.leadTwo = get_lead(self.v_ego, self.ready, self.tracks, leads_v3[1], model_v_ego,
                                          self.vision_state_lead_two, low_speed_override=False)

  def publish(self, pm: messaging.PubMaster):
    assert self.radar_state is not None
    radar_msg = messaging.new_message("radarState")
    radar_msg.valid = self.radar_state_valid
    radar_msg.radarState = self.radar_state
    pm.send("radarState", radar_msg)


def main() -> None:
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("radard is waiting for CarParams")
  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  cloudlog.info("radard got CarParams")

  sm = messaging.SubMaster(["modelV2", "carState", "liveTracks"], poll="modelV2")
  pm = messaging.PubMaster(["radarState"])

  RD = RadarD(CP.radarDelay)

  while 1:
    sm.update()
    RD.update(sm, sm["liveTracks"])
    RD.publish(pm)


if __name__ == "__main__":
  main()
