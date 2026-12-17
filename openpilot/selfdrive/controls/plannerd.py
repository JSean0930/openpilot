#!/usr/bin/env python3
import os
import time

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging

# humanlike (B 51f0edc): radard and plannerd are both woken by modelV2 and share core 6 at the same priority, so
# without waiting most plans use the previous cycle's (~50 ms old) lead. Wait for this cycle's radarState, at most 10 ms.
RADAR_WAIT_MS = 10
REPLAY = "REPLAY" in os.environ


def radar_is_stale(sm) -> bool:
  return sm['radarState'].mdMonoTime < sm.logMonoTime['modelV2']


def wait_for_radar(sm, poller, timeout_ms: int = RADAR_WAIT_MS) -> bool:
  """Wait for radard to finish this cycle. On timeout, or if radard is not alive, keep the latest one we have."""
  if radar_is_stale(sm) and sm.alive['radarState'] and poller.poll(timeout_ms):
    # only read radarState: a full sm.update(0) would receive carState etc. twice and trip the frequency checks
    msg = messaging.recv_one_or_none(sm.sock['radarState'])
    frame, updated = sm.frame, sm.updated
    sm.update_msgs(time.monotonic(), [msg])
    sm.frame = frame  # LDW times on sm.frame
    sm.updated = {**updated, 'radarState': updated['radarState'] or msg is not None}
  return not radar_is_stale(sm)


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters'],
                           poll='modelV2')
  radar_poller = messaging.Poller()
  radar_poller.registerSocket(sm.sock['radarState'])

  while True:
    sm.update()
    if sm.updated['modelV2']:
      if not REPLAY:
        wait_for_radar(sm, radar_poller)
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
