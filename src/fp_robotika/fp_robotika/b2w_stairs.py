"""Stage the simulated B2-W at the stairs, climb, and park on the mezzanine."""

from enum import Enum
import math

import numpy as np


# In the warehouse SDF the treads run east from x=-5.70 to x=0 at y=4.0,
# and the upper deck spans x=0 to x=8.0 with a surface height of 2.40 m.
STAIR_CENTER_Y = 4.0
STAGING_X = -7.70
PARK_BRAKE_X = 1.40
DECK_BASE_HEIGHT = 2.75
CLIMB_SPEED = 0.90
CLIMB_LEG_STIFFNESS = 260.0
CLIMB_LEG_DAMPING = 8.0
CLIMB_WHEEL_DAMPING = 6.0


class Stage(Enum):
    """Control phase of the stair maneuver."""

    WAITING = 'waiting'
    STAGING = 'staging'
    ALIGNING = 'aligning'
    SETTLING = 'settling'
    CLIMBING = 'climbing'
    BRAKING = 'braking'
    COMPLETE = 'complete'
    FAILED = 'failed'


class StairClimb:
    """Use measured body motion to guide the actor over the stair collisions."""

    def __init__(self, actor, runner, report):
        """Store the policy and a callback for publishing phase changes."""
        self.actor = actor
        self.runner = runner
        self.report = report
        self.stage = Stage.WAITING
        self.entered = 0.0
        self.started = 0.0
        self.stopped_since = None

    def _enter(self, stage, state, detail=''):
        self.stage = stage
        self.entered = state.time
        x, y, z = state.position
        self.report(
            f'{stage.value} | sim_time={state.time:.1f}s | x={x:.2f} y={y:.2f} z={z:.2f} '
            f'| forward={state.forward_velocity:.2f} m/s' + (f' | {detail}' if detail else '')
        )

    def start(self, state, reached):
        """Accept the mission handoff when the robot reaches the ground-floor waypoint."""
        if self.stage != Stage.WAITING:
            return
        x, y, z = state.position
        if reached and -8.25 < x < -6.15 and abs(y - STAIR_CENTER_Y) < 0.85 and z < 1.0:
            self.started = state.time
            self._enter(Stage.STAGING, state)
        else:
            self._enter(Stage.FAILED, state, 'Stair Foot waypoint was not reached')

    def ground_commands(self, state):
        """Return speed and yaw commands for staging, or None for direct joint control."""
        if self.stage not in (Stage.STAGING, Stage.ALIGNING, Stage.SETTLING):
            return None
        if state.time - self.started > 60.0:
            self._enter(Stage.FAILED, state, 'could not line up at the stairs')
            return None
        x, y, _ = state.position
        dx, dy = STAGING_X - x, STAIR_CENTER_Y - y
        distance = math.hypot(dx, dy)
        if self.stage == Stage.STAGING:
            if distance > 0.10:
                # Back away from the first step while keeping the chassis facing the stairs.
                direction = -1.0 if dx < 0.0 else 1.0
                bearing = math.atan2(direction * dy, direction * dx)
                error = math.remainder(bearing - state.yaw, math.tau)
                if abs(error) > 0.22:
                    return 0.0, self._turn_command(error)
                linear = direction * max(0.07, min(0.20, 0.60 * distance))
                return linear, float(np.clip(1.4 * error, -0.40, 0.40))
            self._enter(Stage.ALIGNING, state)
        heading_error = math.remainder(-state.yaw, math.tau)
        if self.stage == Stage.ALIGNING:
            if abs(heading_error) > 0.06:
                return 0.0, self._turn_command(heading_error)
            self._enter(Stage.SETTLING, state)
            self.actor.last_action.fill(0.0)
        if self.stage == Stage.SETTLING:
            if abs(heading_error) > 0.10 or abs(dy) > 0.13:
                self._enter(Stage.STAGING if abs(dy) > 0.13 else Stage.ALIGNING, state)
                return 0.0, 0.0
            if (state.time - self.entered >= 1.5 and abs(state.forward_velocity) < 0.06
                    and abs(state.angular_velocity[2]) < 0.08):
                self._enter(Stage.CLIMBING, state)
            return None
        return None

    @staticmethod
    def _turn_command(error):
        return math.copysign(max(0.12, min(1.4 * abs(error), 0.40)), error)

    def actions(self, state):
        """Return direct leg and wheel targets during ascent and parking."""
        if self.stage in (Stage.SETTLING, Stage.COMPLETE, Stage.FAILED):
            return np.zeros(self.runner.N_JOINTS, dtype=np.float32)

        x, y, z = state.position
        lateral_error = STAIR_CENTER_Y - y
        if self.stage == Stage.CLIMBING:
            if (-state.gravity[2] < 0.57 or abs(lateral_error) > 0.55
                    or state.time - self.entered > 30.0):
                self._enter(Stage.FAILED, state, 'lost alignment or timed out on the stairs')
                return np.zeros(self.runner.N_JOINTS, dtype=np.float32)
            if x >= PARK_BRAKE_X and z >= DECK_BASE_HEIGHT:
                self._enter(Stage.BRAKING, state)
        if self.stage == Stage.BRAKING:
            if x < 0.9 or z < DECK_BASE_HEIGHT or state.time - self.entered > 8.0:
                self._enter(Stage.FAILED, state, 'could not park on the upper deck')
                return np.zeros(self.runner.N_JOINTS, dtype=np.float32)
            if abs(state.forward_velocity) < 0.08 and abs(state.angular_velocity[2]) < 0.10:
                if self.stopped_since is None:
                    self.stopped_since = state.time
                elif state.time - self.stopped_since >= 1.0:
                    self._enter(Stage.COMPLETE, state, 'parked on the mezzanine')
            else:
                self.stopped_since = None
            wheels = 0.0
            speed = 0.0
        else:
            speed = CLIMB_SPEED
            target = min(speed, 0.60 * (state.time - self.entered))
            forward = np.clip(
                target + 0.5 * (target - state.forward_velocity), 0.0, max(0.18, 1.3 * target),
            )
            heading = math.atan2(lateral_error, 0.55)
            yaw = np.clip(
                2.5 * math.remainder(heading - state.yaw, math.tau)
                - 0.7 * state.angular_velocity[2], -0.45, 0.45,
            )
            wheel_units = self.runner.WHEEL_TREAD_RADIUS * self.actor.wheel_scale
            wheels = (forward + self.runner.RIGHT_SIGN * (0.36 * yaw)) / wheel_units

        relative = self.runner.State.from_buffer_copy(state)
        relative.yaw = math.remainder(state.yaw - math.atan2(lateral_error, 0.8), math.tau)
        action = self.actor.observe(relative, speed_target=speed)
        wheel_actions = action[self.runner.N_LEGS:]
        residual = (0.35 * (wheel_actions - wheel_actions.mean())).clip(-0.5, 0.5)
        wheel_actions[:] = wheels + residual if speed else 0.0
        self.actor.last_action = action
        return action
