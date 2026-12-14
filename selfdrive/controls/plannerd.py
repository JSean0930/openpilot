#!/usr/bin/env python3
import os
import time

from cereal import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, DPFlags
import cereal.messaging as messaging

# radard 和 plannerd 都由 modelV2 喚醒。不等的話約 78% 的規劃會用到上一拍（約 50 ms 前）的前車資料。
RADAR_WAIT_MS = 10
REPLAY = "REPLAY" in os.environ


def radar_is_stale(sm) -> bool:
  return sm['radarState'].mdMonoTime < sm.logMonoTime['modelV2']


def wait_for_radar(sm, poller, timeout_ms: int = RADAR_WAIT_MS) -> bool:
  """等 radard 算完這一拍的前車資料。逾時或 radard 沒在跑時，照舊用手上最新的一筆。"""
  if radar_is_stale(sm) and sm.alive['radarState'] and poller.poll(timeout_ms):
    # 只補讀 radarState。若整個 sm.update(0)，carState 等會被多收一次，頻率檢查會誤判（commIssue）
    msg = messaging.recv_one_or_none(sm.sock['radarState'])
    frame, updated = sm.frame, sm.updated
    sm.update_msgs(time.monotonic(), [msg])
    sm.frame = frame
    sm.updated = {**updated, 'radarState': updated['radarState'] or msg is not None}
  return not radar_is_stale(sm)


def main():
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'liveParameters', 'radarState', 'modelV2', 'selfdriveState'],
                           poll='modelV2')
  radar_poller = messaging.Poller()
  radar_poller.registerSocket(sm.sock['radarState'])

  dp_flags = 0

  if params.get_bool("dp_lon_acm"):
    dp_flags |= DPFlags.ACM
  if params.get_bool("dp_lon_apm"):
    dp_flags |= DPFlags.APM

  while True:
    sm.update()
    if sm.updated['modelV2']:
      if not REPLAY:
        wait_for_radar(sm, radar_poller)
      longitudinal_planner.update(sm, dp_flags)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks(['carState', 'carControl', 'modelV2', 'liveParameters'])
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
