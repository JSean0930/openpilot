from cereal import log

Personality = log.LongitudinalPersonality

# =========================================================
# APM（Adaptive Personality Mode）— humanlike 2026-12-10
# 依「使用者選的駕駛模式」與車速區間，決定實際給 MPC 的 personality：
#
#   使用者模式      低速        中速         高速
#   aggressive  →  standard    aggressive   relaxed
#   standard    →  standard    standard     standard（全程不變）
#   relaxed     →  relaxed     aggressive   standard
#
# T_FOLLOW 在 long_mpc 有變化率限制（T_FOLLOW_MAX_RATE），換區間時車距是慢慢變，不會跳。
# =========================================================

# 區間門檻 (km/h -> m/s)，含遲滯避免在邊界來回切換
LOW_ENTER_SPEED = 30 * 1000 / 3600    # 低於 40 km/h 進入低速區
LOW_EXIT_SPEED = 40 * 1000 / 3600     # 高於 50 km/h 離開低速區
HIGH_ENTER_SPEED = 90 * 1000 / 3600   # 高於 90 km/h 進入高速區
HIGH_EXIT_SPEED = 80 * 1000 / 3600    # 低於 85 km/h 離開高速區

LOW, MID, HIGH = 0, 1, 2

PERSONALITY_MAP = {
  Personality.aggressive: {LOW: Personality.standard, MID: Personality.aggressive, HIGH: Personality.relaxed},
  Personality.standard:   {LOW: Personality.standard, MID: Personality.standard,   HIGH: Personality.standard},
  Personality.relaxed:    {LOW: Personality.relaxed,  MID: Personality.aggressive, HIGH: Personality.standard},
}


class APM:
  def __init__(self):
    self.band = None

  def update_band(self, v_ego):
    if self.band is None:
      self.band = LOW if v_ego < LOW_EXIT_SPEED else (HIGH if v_ego > HIGH_ENTER_SPEED else MID)
    elif self.band == LOW:
      if v_ego > HIGH_ENTER_SPEED:
        self.band = HIGH
      elif v_ego > LOW_EXIT_SPEED:
        self.band = MID
    elif self.band == HIGH:
      if v_ego < LOW_ENTER_SPEED:
        self.band = LOW
      elif v_ego < HIGH_EXIT_SPEED:
        self.band = MID
    else:
      if v_ego < LOW_ENTER_SPEED:
        self.band = LOW
      elif v_ego > HIGH_ENTER_SPEED:
        self.band = HIGH
    return self.band

  def get_personality(self, v_ego, personality):
    band = self.update_band(v_ego)
    return PERSONALITY_MAP.get(personality, {}).get(band, personality)
