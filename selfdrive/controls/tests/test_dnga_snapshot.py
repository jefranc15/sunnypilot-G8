import unittest

from cereal import car, custom, log
from opendbc.car.dnga.dnga_motion import MotionResolver
from openpilot.selfdrive.controls.lib.dnga_snapshot import attach_plan, capture_context


class Messages(dict):
  def all_checks(self, service_list):
    return all(name in self.logMonoTime for name in service_list)


class TestDngaSnapshot(unittest.TestCase):
  def setUp(self):
    self.sm = Messages(radarState=log.RadarState.new_message())
    self.sm.logMonoTime = {"modelV2": 970_000_000, "radarState": 980_000_000, "longitudinalPlan": 990_000_000}
    radar = self.sm["radarState"]
    radar.mdMonoTime = self.sm.logMonoTime["modelV2"]
    radar.leadOne.status, radar.leadOne.dRel = True, 40.
    radar.leadTwo.status, radar.leadTwo.dRel = True, 12.
    self.cs = car.CarState.new_message()
    self.cs.canValid = True
    self.cs.cruiseState.speed = 20.
    self.cs.vEgo = self.cs.vEgoRaw = 10.
    self.resolver = MotionResolver()

  def make_packet(self, mpc, sp, e2e=False, mismatch=False):
    event = log.Event.new_message(logMonoTime=self.sm.logMonoTime["longitudinalPlan"])
    plan = event.init("longitudinalPlan")
    plan.longitudinalPlanSource = "e2e" if e2e else mpc
    plan.modelMonoTime = self.sm.logMonoTime["modelV2"]
    plan.speeds = [10.] * 17
    plan.accels = [0.2] * 17
    plan.allowBrake = plan.allowThrottle = True
    plan.aTarget = -0.3 if e2e else 0.2
    capture_context(plan, self.sm, mpc, sp, 9.)
    controls = log.ControlsState.new_message()
    controls.longitudinalPlanMonoTime = event.logMonoTime - int(mismatch)
    controls.upAccelCmd = 0.1
    packet = log.Event.new_message(logMonoTime=1_000_000_000)
    cc = packet.init("carControl")
    cc.actuators.accel = 0.1
    with log.Event.from_bytes(event.to_bytes()) as received:
      self.sm["longitudinalPlan"] = received.longitudinalPlan
      attach_plan(cc, self.sm, controls, packet.logMonoTime)
    return packet.to_bytes()

  def test_plan_and_controls_round_trip(self):
    for mpc, index, distance in ((0, 0, 40.), (1, 0, 40.), (2, 1, 12.)):
      for sp in custom.LongitudinalPlanSP.LongitudinalPlanSource.schema.enumerants.values():
        for e2e in (False, True, False):
          with self.subTest(mpc=mpc, sp=sp, e2e=e2e):
            packet = self.make_packet(mpc, sp, e2e)
            with log.Event.from_bytes(packet) as msg:
              cc = msg.carControl
              m = self.resolver.resolve(self.cs, cc.actuators.accel, msg.logMonoTime, cc.dngaPlan)
              self.assertIsNotNone(m)
              self.assertEqual((m.lead_index, m.distance), (index, distance))
              self.assertEqual(m.inhibit_drive, e2e)
              self.assertEqual(len(m.pid_terms), 3)
              if e2e:
                self.assertEqual(m.planner_source, "e2e")
                self.assertLessEqual(m.accel, 0.)

  def test_mismatch_rejected(self):
    with log.Event.from_bytes(self.make_packet(2, 1, mismatch=True)) as msg:
      cc = msg.carControl
      self.assertIsNone(self.resolver.resolve(self.cs, cc.actuators.accel, msg.logMonoTime, cc.dngaPlan))
