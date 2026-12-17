#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.cereal import custom  # local change (v4.5)
from openpilot.common.params import Params  # local change: planner toggles
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
SCCV_DECEL_MIN = -1.0  # local change (v4.7): the most SCC-Vision may brake for a curve ahead (its own ENTERING table ends at -1.0)
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# Local change (hold set speed on the highway, v4 "speed nudge"), see LongitudinalPlanner.speed_nudge()
# Like Blendful for steering (trust x (lane center - model's path)): the model stays in charge of speed, and a push of
# trust x (gentle target accel - model's accel) is added to its acceleration, rate-limited. The target is
# NUDGE_TARGET_ACCEL for how far below the set speed we are, so the push only fills in what the model is short of.
# Cruise and lead following still cap the result, so it can't pass the set speed or close in on a car ahead.
NUDGE_FADE_MPH = [20., 30.]  # trust fades in over this range; none below (stock city driving)
NUDGE_TARGET_GAP_MPH = [0., 0.5, 1., 2., 5., 10., 20.]       # mph below the set speed...
NUDGE_TARGET_ACCEL = [0., 0.15, 0.25, 0.4, 0.5, 0.55, 1.0]  # ...and the target accel (m/s^2): firm until the last mph
NUDGE_MAX = 0.5              # m/s^2: the most the push may add to the model's accel
NUDGE_BUILD = 0.25           # m/s^3: how fast the push may grow
NUDGE_RELEASE = 1.5          # m/s^3: how fast it lets go
TRUST_BUILD_S = 2.0          # s for trust to rise 0 -> 1 on open road
TRUST_RELEASE_S = 0.3        # s for trust to fall 1 -> 0
LEAD_TIME_GAP_S = [1.5, 3.0] # time gap to a lead car: no push below the first, full push beyond the second
PLAN_SLOWDOWN_MS = [-2.0, -0.8]  # m/s the model's plan (avg speed over its horizon) runs below the current speed:
                                 # no push below the first, full push above the second
PLAN_FILTER_S = 0.3          # s: smooths 1-3 frame blips in the plan (as AccelBoost does)
# Local change (v4.8): the model easing off (asking to slow a little) usually comes before a curve or a slowdown. While
# its request, smoothed over EASE_FILTER_S, stays below EASE_HOLD_ACCEL, the push may still keep the car from slowing
# (it lifts the model's accel up to 0, holding speed), but it no longer accelerates past what the model wants.
EASE_HOLD_ACCEL = -0.05      # m/s^2
EASE_FILTER_S = 0.5          # s

# Local change (v4.6): braking for curves is left to the model and Smart Cruise Control - Vision (SCC-V), which runs
# exactly as stock (v4.5's SCC-V tuning was removed: its extra braking slowed curves more than wanted).
E2E_BRAKE_ENTER = -0.30      # m/s^2: the model, even with the push added, still slows the car: it is slowing for
E2E_BRAKE_EXIT = -0.05       # something (no push) until model + push eases past E2E_BRAKE_EXIT...
E2E_BRAKE_HARD = -0.40       # m/s^2: ...and the model braking this hard always counts, whatever the push
CURVE_LAT_ACCEL = 1.0        # m/s^2 lateral accel predicted within CURVE_LOOKAHEAD_S: in a curve (no push)
CURVE_LOOKAHEAD_S = 4.0
CRUISE_CAP_MPH = 35.0        # above this, cruise acceleration is capped as below
HW_GAP_MPH = [0.5, 1., 2., 5., 10., 20.]          # mph below the set speed...
HW_ACCEL_MAX = [0.15, 0.25, 0.4, 0.55, 0.8, 1.1]  # ...and the most cruise may accelerate for it (m/s^2)
CURVE_ACCEL_MAX = 0.2        # m/s^2: the most cruise may accelerate in a curve
SMOOTH_HANDOVER_MPH = 30.0   # above this, cruise takes over from a lead's accel (jerk-limited), not a jump


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


# Local change (v4.7): SCC-Vision plans its curve slowdown with its own deceleration (-0.2 for a mild curve ahead down
# to -1.0 for a sharp one), but the cruise law capped every cruise slowdown at A_CRUISE_MIN (-0.5), so for sharp curves
# it got only half of what it asked for. While SCC-V is in control of a curve, let the cruise law brake at SCC-V's own
# target, never past SCCV_DECEL_MIN. When SCC-V triggers is unchanged, and mild curves (target above -0.5) are untouched.
def scc_vision_cruise_min(a_cruise_min, scc_vision_active, scc_a_target):
  if scc_vision_active and scc_a_target < a_cruise_min:
    return max(float(scc_a_target), min(SCCV_DECEL_MIN, a_cruise_min))
  return a_cruise_min


# Local change (v4.6), see the follow handover in LongitudinalPlanner.update()
def follow_handover_cruise_start(a_cruise, output_accel):
  """Cruise's starting point while a lead car is in control: no higher than the current accel (so cruise doesn't jump
  up when it takes over), but never below zero, so it never adds braking of its own."""
  return min(a_cruise, max(output_accel, 0.0))


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self._e2e_braking = False  # local change: see speed_nudge()
    self._trust = 0.0
    self._plan_ahead = None  # local change: filtered plan slowdown signal, see speed_nudge()
    self.nudge = 0.0
    # Local change: toggles for the planner changes. With both off the planner behaves exactly as stock.
    self._toggle_params = Params()
    self._toggle_frame = 0
    self.read_toggles()

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)
    if self._toggle_frame % int(PARAMS_UPDATE_PERIOD / self.dt) == 0:  # local change: re-read the planner toggles
      self.read_toggles()
    self._toggle_frame += 1

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      self._trust = self.nudge = 0.0  # local change: speed nudge starts over
      self._plan_ahead = None
      self._model_f = None

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    # Local change (v4.5): SCC-V is shaping speed for a curve (our in-curve cap below then stays out of its way)
    scc_vision_active = bool(self.scc.vision.is_active) and self.source == custom.LongitudinalPlanSP.LongitudinalPlanSource.sccVision
    # Local change (v4.7): let SCC-V brake for a sharp curve ahead at its own target (see scc_vision_cruise_min)
    a_cruise_min = scc_vision_cruise_min(a_cruise_min, scc_vision_active and self.sccv_full_braking_on, self.scc.vision.output_a_target)
    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    # Local change (hold set speed, v4): from CRUISE_CAP_MPH up cap cruise acceleration by how far below the set speed
    # we are (almost nothing in a curve). The speed nudge for the model is added further down.
    md_action = sm['modelV2'].action
    in_curve = self.predicted_lat_accel(sm['modelV2'], v_ego) > CURVE_LAT_ACCEL
    if self.speed_nudge_on and v_ego * CV.MS_TO_MPH > CRUISE_CAP_MPH:
      a_max = float(np.interp((v_cruise - v_ego) * CV.MS_TO_MPH, HW_GAP_MPH, HW_ACCEL_MAX))
      if in_curve and not scc_vision_active:  # local change (v4.5): SCC-V shapes speed in its curves, incl. regaining it
        a_max = min(a_max, CURVE_ACCEL_MAX)
      self.a_cruise = min(self.a_cruise, a_max)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    # Local change (hold set speed on the highway, v4): add the speed nudge to the model's acceleration. It's measured
    # against the accel after AccelBoost and the curve offset, so it fills in only what's still missing instead of
    # stacking on the boost. Cruise and the MPC are still candidates, so they cap it.
    lead = sm['radarState'].leadOne
    lead_gap_s = lead.dRel / max(v_ego, 1.0) if lead.present else float('inf')
    pos = sm['modelV2'].position
    plan_ahead = pos.x[-1] / pos.t[-1] - max(v_ego, 1.0) if len(pos.x) and len(pos.t) and pos.t[-1] > 0 else 0.0
    if self.speed_nudge_on:
      output_a_target_e2e += self.speed_nudge(v_ego, v_cruise, output_a_target_e2e, md_action.desiredAcceleration,
                                              md_action.shouldStop, in_curve, lead_gap_s, plan_ahead,
                                              allowed=not sm['controlsState'].forceDecel)
    else:  # toggle off: no push, and it starts over when turned back on
      self._e2e_braking = False
      self._trust = self.nudge = 0.0
      self._plan_ahead = self._model_f = None
    candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    # Local change: while following a lead (MPC in control), keep cruise from starting above the current accel, so when
    # cruise takes over it ramps up at its jerk limit instead of jumping. v4.6: never below zero, so this can't add
    # braking (it used to pull cruise down to the lead's hard braking and hold it there after the lead eased off).
    if self.speed_nudge_on and v_ego * CV.MS_TO_MPH > SMOOTH_HANDOVER_MPH and self.mpc.source not in (LongitudinalPlanSource.cruise,
                                                                               LongitudinalPlanSource.e2e):
      self.a_cruise = follow_handover_cruise_start(self.a_cruise, float(self.output_a_target))

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def read_toggles(self):
    """Local change: SpeedNudge (Settings > Models) turns on the speed nudge, the cruise caps and the follow handover;
    SmartCruiseControlVisionFullBraking (Settings > Cruise) lets SCC-V brake at its own target for sharp curves."""
    self.speed_nudge_on = self._toggle_params.get_bool("SpeedNudge")
    self.sccv_full_braking_on = self._toggle_params.get_bool("SmartCruiseControlVisionFullBraking")

  def predicted_lat_accel(self, model, v_ego):
    """Local change: largest lateral acceleration the model's path predicts within CURVE_LOOKAHEAD_S."""
    yaw, t = model.orientationRate.z, model.orientationRate.t
    if len(yaw) == 0 or len(t) != len(yaw):
      return 0.0
    return v_ego * max((abs(y) for y, tt in zip(yaw, t, strict=True) if tt <= CURVE_LOOKAHEAD_S), default=0.0)

  def speed_nudge(self, v_ego, v_cruise, e2e_accel, model_accel, model_should_stop, in_curve, lead_gap_s, plan_ahead=0.0,
                  allowed=True):
    """Local change: the driving model otherwise settles below the set speed even with nothing ahead (it simply
    doesn't accelerate). Returns a push (m/s^2) to add to its acceleration: trust x (target - e2e_accel), clipped to
    0..NUDGE_MAX and rate-limited, where target comes from NUDGE_TARGET_ACCEL and e2e_accel is the model's
    accel after AccelBoost and the curve offset (model_accel is the raw model output). Trust fades in over
    NUDGE_FADE_MPH, with the time gap to a lead car and as the model's plan shows a slowdown ahead (plan_ahead: the
    plan's average speed minus the current speed, m/s; PLAN_SLOWDOWN_MS), and drops to 0 while the model signals a
    stop, slows for something (judged with the push added, or braking harder than E2E_BRAKE_HARD) or the road curves.
    Trust builds over TRUST_BUILD_S and drops within TRUST_RELEASE_S. v4.8: while the smoothed model request is below
    EASE_HOLD_ACCEL the push is capped at holding speed (model accel + push <= 0)."""
    mph = v_ego * CV.MS_TO_MPH
    gap_mph = (v_cruise - v_ego) * CV.MS_TO_MPH
    # Judge braking on the model's accel after the push, so a model merely resisting the push isn't taken for braking
    net = e2e_accel + self.nudge
    if model_should_stop or net < E2E_BRAKE_ENTER or model_accel < E2E_BRAKE_HARD:
      self._e2e_braking = True
    elif net > E2E_BRAKE_EXIT:
      self._e2e_braking = False
    trust_target = float(np.interp(mph, NUDGE_FADE_MPH, [0.0, 1.0])) * float(np.interp(lead_gap_s, LEAD_TIME_GAP_S, [0.0, 1.0]))
    pa_prev = getattr(self, "_plan_ahead", None)
    self._plan_ahead = plan_ahead if pa_prev is None else pa_prev + (plan_ahead - pa_prev) * self.dt / (PLAN_FILTER_S + self.dt)
    trust_target *= float(np.interp(self._plan_ahead, PLAN_SLOWDOWN_MS, [0.0, 1.0]))
    if self._e2e_braking or in_curve or not allowed:  # allowed=False: openpilot is slowing for an unresponsive driver
      trust_target = 0.0
    if trust_target > self._trust:
      self._trust = min(trust_target, self._trust + self.dt / TRUST_BUILD_S)
    else:
      self._trust = max(trust_target, self._trust - self.dt / TRUST_RELEASE_S)
    target_accel = float(np.interp(gap_mph, NUDGE_TARGET_GAP_MPH, NUDGE_TARGET_ACCEL))
    target = self._trust * float(np.clip(target_accel - e2e_accel, 0.0, NUDGE_MAX))
    # v4.8: the model easing off -> the push may hold speed, not accelerate past what the model wants
    mf = getattr(self, "_model_f", None)
    self._model_f = model_accel if mf is None else mf + (model_accel - mf) * self.dt / (EASE_FILTER_S + self.dt)
    if self._model_f < EASE_HOLD_ACCEL:
      target = min(target, max(0.0, -e2e_accel))
    if target > self.nudge:
      self.nudge = min(target, self.nudge + NUDGE_BUILD * self.dt)
    else:
      self.nudge = max(target, self.nudge - NUDGE_RELEASE * self.dt)
    return self.nudge

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
