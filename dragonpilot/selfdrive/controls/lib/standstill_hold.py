"""
Standstill Hold（停等保持）— humanlike 2026-12

問題（12/12 12:46:37，0000007e）：前車沒動，雷達車速在 ±1.5 km/h 間跳動，MPC 目標加速度短暫超過 +0.1，
shouldStop 變成 False 一瞬間，longcontrol 就離開 stopping，煞車由 -2.0 直接放到 0 附近，車子往前滑 0.33 m。

做法：停穩後，前車「真的離開」之前維持 shouldStop、目標加速度不超過 0。只會延長停車，不會增加加速。
放行（任一成立）：
- 雷達車速連續 3 幀 > 0.25 m/s、目前 > 0.35 m/s，且距離比停住時多 0.1 m
- 雷達車速 > 0.8 m/s，連續 2 幀
- 距離比剛停穩時多 1 m（前車慢慢挪走，或換成更遠的前車）；變近（機車插入）絕不放行
- 前車消失超過 0.5 s，或距離超過 6 m（停得遠，讓 MPC 自己決定要不要靠近）

預鬆煞車（pre-release）：停等煞車會加深到 -2.0，放開後車子約 1.1 s 才動；68 次 OP 起步回歸，
煞車每深 1 m/s² 多等約 0.2 s。前車一有動靜（> 0.2 m/s 連續 2 幀，比確認離開早約 0.2 s）先把煞車鬆到
仍停得住的程度（平路 -0.7，坡道依坡度加深；行車紀錄 -0.5~-0.65 停 46 s 從未移動），確認離開再起步。
沒有真的離開就恢復停等，煞車重新慢慢加深，車子不會動。
"""

import math

STOPPED_V_EGO = 0.1      # m/s
MOVING_V_EGO = 0.3       # m/s，超過視為已起步，重新等下一次停車
ARM_TIME = 0.3           # s，停穩多久後開始保持
MAX_GAP = 6.0            # m
DEPART_V = 0.35          # m/s
DEPART_V_MIN = 0.25      # m/s，連續 DEPART_V_FRAMES 幀都要高於此值
DEPART_V_FRAMES = 3
DEPART_GROW = 0.1        # m
DEPART_V_FAST = 0.8      # m/s
FAST_FRAMES = 2
CREEP_GROW = 1.0         # m
LOST_TIME = 0.5          # s
REF_V_LEAD = 0.15        # m/s，前車低於此速度才更新停車距離
PRE_V = 0.2              # m/s，預鬆煞車門檻
PRE_FRAMES = 2
PRE_TIME = 1.0           # s，這麼久沒再有動靜就恢復停等
PRE_ACCEL = -0.7         # m/s²，平路預鬆後的煞車
PRE_ACCEL_MIN = -2.0     # m/s²，等於原本的停等煞車（陡坡等於不預鬆）
REARM_TIME = 1.0         # s，放行後前車又停住這麼久、本車仍沒動 → 重新保持


class StandstillHold:
  def __init__(self, dt=0.05):
    self.dt = dt
    self.reset()

  def reset(self):
    self.holding = False
    self.released = False
    self.t_stop = 0.0
    self._clear_ref()

  def _clear_ref(self):
    self.d_init = None
    self.d_ref = None
    self.n_depart = 0
    self.n_fast = 0
    self.t_lost = 0.0
    self.n_pre = 0
    self.t_pre = 0.0

  def _departed(self, lead):
    if lead is None or not lead.status:
      self.t_lost += self.dt
      return self.t_lost > LOST_TIME
    self.t_lost = 0.0
    d, v = float(lead.dRel), float(lead.vLead)
    if d > MAX_GAP or d > self.d_init + CREEP_GROW:
      return True
    self.n_depart = self.n_depart + 1 if v > DEPART_V_MIN else 0
    self.n_fast = self.n_fast + 1 if v > DEPART_V_FAST else 0
    leaving = self.n_depart >= DEPART_V_FRAMES and v > DEPART_V and d > self.d_ref + DEPART_GROW
    if abs(v) < REF_V_LEAD:
      self.d_ref += 0.1 * (d - self.d_ref)
    return leaving or self.n_fast >= FAST_FRAMES

  def update(self, v_ego, lead, a_target, should_stop):
    """回傳 (a_target, should_stop)。保持中：a_target <= 0、should_stop = True。"""
    if v_ego > MOVING_V_EGO:
      self.reset()
      return a_target, should_stop

    if not self.holding:
      ready = (v_ego < STOPPED_V_EGO and should_stop and lead is not None and lead.status and
               lead.dRel < MAX_GAP and abs(lead.vLead) < DEPART_V)
      self.t_stop = self.t_stop + self.dt if ready else 0.0
      if self.t_stop >= (REARM_TIME if self.released else ARM_TIME):
        self._clear_ref()
        self.d_init = self.d_ref = float(lead.dRel)
        self.holding = True
      return a_target, should_stop

    if lead is not None and lead.status:
      self.n_pre = self.n_pre + 1 if lead.vLead > PRE_V else 0
    self.t_pre = PRE_TIME if self.n_pre >= PRE_FRAMES else max(self.t_pre - self.dt, 0.0)

    if self._departed(lead):
      self.holding = False
      self.released = True
      self.t_stop = 0.0
      return a_target, should_stop
    return min(a_target, 0.0), True

  def pre_release(self, a_target, should_stop, pitch=0.0):
    """接在 LaunchFollow 之後：預鬆期間改成固定輕煞（longcontrol 走 pid，煞車立刻降到此值而不是維持 -2.0）。"""
    if not self.holding or self.t_pre <= 0.0 or a_target < PRE_ACCEL:
      return a_target, should_stop
    hold = PRE_ACCEL - 9.81 * abs(math.sin(pitch))
    if hold <= PRE_ACCEL_MIN:
      return a_target, should_stop
    return hold, False
