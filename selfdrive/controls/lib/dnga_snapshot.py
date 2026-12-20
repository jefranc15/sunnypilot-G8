"""Keep the planner's selected obstacle and LongControl's request in the same carControl event."""
from cereal import custom, log

_MPC_NAMES = {v: k for k, v in log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants.items()}
_SP_NAMES = {v: k for k, v in custom.LongitudinalPlanSP.LongitudinalPlanSource.schema.enumerants.items()}


def capture_context(plan, sm, mpc_source, speed_source, target):
  # Use the same radar sample that produced the MPC solution, even when E2E wins.
  if not sm.all_checks(service_list=["modelV2", "radarState"]):
    return
  radar = sm["radarState"]
  ctx = plan.init("dngaContext")
  ctx.mpcSource = _MPC_NAMES.get(mpc_source, "")
  ctx.speedSource = _SP_NAMES.get(speed_source, "")
  ctx.turnSpeed = float(target) if ctx.speedSource == "sccVision" else 0.0
  ctx.radarMonoTime = sm.logMonoTime["radarState"]
  ctx.radarModelMonoTime = radar.mdMonoTime
  lead = radar.leadTwo if ctx.mpcSource == "lead1" else radar.leadOne
  ctx.leadValid = lead.status
  if lead.status:
    ctx.dRel = lead.dRel
    ctx.vRel = lead.vRel


def attach_plan(cc, sm, controls, now_ns):
  if not sm.all_checks(service_list=["longitudinalPlan", "radarState", "modelV2"]):
    return
  plan = sm["longitudinalPlan"]
  if not plan.allowBrake or controls.longitudinalPlanMonoTime != sm.logMonoTime["longitudinalPlan"]:
    return
  snap = cc.init("dngaPlan")
  snap.context = plan.dngaContext
  snap.planMonoTime = controls.longitudinalPlanMonoTime
  snap.controlMonoTime = now_ns
  snap.modelMonoTime = plan.modelMonoTime
  snap.source = str(plan.longitudinalPlanSource)
  snap.speeds = list(plan.speeds)
  snap.accels = list(plan.accels)
  snap.aTarget = plan.aTarget
  snap.shouldStop = plan.shouldStop
  snap.allowThrottle = plan.allowThrottle
  snap.forceDecel = controls.forceDecel
  snap.pidTerms = [controls.upAccelCmd, controls.uiAccelCmd, controls.ufAccelCmd]
  snap.requested = cc.actuators.accel
