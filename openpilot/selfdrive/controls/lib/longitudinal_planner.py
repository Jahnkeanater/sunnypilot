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
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# Local change (hold set speed on the highway, v3), see LongitudinalPlanner.hold_speed_weight()
BLEND_START_MPH = 35.0       # below this the model sets the speed (stock behavior)...
BLEND_END_MPH = 45.0         # ...and from here up cruise holds the set speed; in between the two are blended
E2E_BRAKE_ENTER = -0.30      # m/s^2: the model is slowing for something...
E2E_BRAKE_EXIT = -0.05       # m/s^2: ...until it eases past this
E2E_RELEASE_S = 2.5          # s to hand back to cruise after the model stops slowing or a curve ends
CURVE_LAT_ACCEL = 1.0        # m/s^2 lateral accel predicted within CURVE_LOOKAHEAD_S: in a curve
CURVE_LOOKAHEAD_S = 4.0
HW_GAP_MPH = [1., 5., 10., 20.]      # mph below the set speed...
HW_ACCEL_MAX = [0.2, 0.5, 0.8, 1.1]  # ...and the most cruise may accelerate for it above BLEND_START_MPH (m/s^2)
CURVE_ACCEL_MAX = 0.2        # m/s^2: the most cruise may accelerate in a curve
SMOOTH_HANDOVER_MPH = 30.0   # above this, cruise takes over from the current accel (jerk-limited), not a jump


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt):
  target_accel = smooth_value(v_cruise - v_ego, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, A_CRUISE_MIN, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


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
    self._e2e_braking = False  # local change: see hold_speed_weight()
    self._release = 1.0

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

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

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, prev_output_a_target, self.dt)
    # Local change (hold set speed, v3): how much the model's speed choice is set aside (0 = stock, 1 = cruise holds
    # the set speed), and from BLEND_START_MPH up a cap on cruise acceleration: scaled by how far below the set speed
    # we are, and almost nothing in a curve.
    md_action = sm['modelV2'].action
    in_curve = self.predicted_lat_accel(sm['modelV2'], v_ego) > CURVE_LAT_ACCEL
    hold_w, speed_w = self.hold_speed_weight(v_ego, md_action.desiredAcceleration, md_action.shouldStop, in_curve)
    if v_ego * CV.MS_TO_MPH > BLEND_START_MPH:
      a_max = float(np.interp((v_cruise - v_ego) * CV.MS_TO_MPH, HW_GAP_MPH, HW_ACCEL_MAX))
      if in_curve:
        a_max = min(a_max, CURVE_ACCEL_MAX)
      self.a_cruise = min(self.a_cruise, a_max)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    # Local change (hold set speed on the highway): the model's limit is relaxed toward cruise by hold_w, so it fades
    # out between BLEND_START_MPH and BLEND_END_MPH instead of switching off.
    output_a_target_e2e += hold_w * max(self.a_cruise - output_a_target_e2e, 0.0)
    candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)
    # Local change: while following a lead (MPC in control), keep cruise's starting point at the current accel, so
    # when cruise takes over it ramps up at its jerk limit instead of jumping. (Not for the model: its handover is
    # already gradual via hold_w, and clamping here would pull the blend back to the model's value.)
    if v_ego * CV.MS_TO_MPH > SMOOTH_HANDOVER_MPH and self.mpc.source not in (LongitudinalPlanSource.cruise,
                                                                               LongitudinalPlanSource.e2e):
      self.a_cruise = min(self.a_cruise, float(self.output_a_target))

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def predicted_lat_accel(self, model, v_ego):
    """Local change: largest lateral acceleration the model's path predicts within CURVE_LOOKAHEAD_S."""
    yaw, t = model.orientationRate.z, model.orientationRate.t
    if len(yaw) == 0 or len(t) != len(yaw):
      return 0.0
    return v_ego * max((abs(y) for y, tt in zip(yaw, t) if tt <= CURVE_LOOKAHEAD_S), default=0.0)

  def hold_speed_weight(self, v_ego, model_accel, model_should_stop, in_curve):
    """Local change: the driving model otherwise caps highway speed below the set speed even with nothing ahead.
    Returns (hold_w, speed_w). speed_w rises from 0 at BLEND_START_MPH to 1 at BLEND_END_MPH. hold_w is speed_w,
    except it drops to 0 while the model signals a stop, slows for something (below E2E_BRAKE_ENTER until it eases
    past E2E_BRAKE_EXIT) or the road curves, and then climbs back over E2E_RELEASE_S. Stops, lights and slower
    driving are unchanged."""
    speed_w = float(np.clip((v_ego * CV.MS_TO_MPH - BLEND_START_MPH) / (BLEND_END_MPH - BLEND_START_MPH), 0.0, 1.0))
    if model_should_stop or model_accel < E2E_BRAKE_ENTER:
      self._e2e_braking = True
    elif model_accel > E2E_BRAKE_EXIT:
      self._e2e_braking = False
    if self._e2e_braking or in_curve:
      self._release = 0.0
    else:
      self._release = min(self._release + self.dt / E2E_RELEASE_S, 1.0)
    return speed_w * self._release, speed_w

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

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
