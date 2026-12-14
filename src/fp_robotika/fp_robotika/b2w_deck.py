"""Drive a short survey loop on the warehouse mezzanine."""

import math

from .b2w_stairs import DECK_BASE_HEIGHT, Stage


# Use the open aisle between the south shelves and the north inspection equipment.
DECK_ROUTE = ((5.6, 3.35), (5.6, 4.65), (2.1, 4.65), (2.1, 4.0))


class DeckSurvey:
    """Wait at the landing for the upper mapper or localizer, then survey and park."""

    def __init__(self, report):
        """Initialize the survey at ground level."""
        self.report = report
        self.phase = 'ground'
        self.ready = False
        self.target = 0
        self.started = 0.0
        self.stopped_since = None

    def _report(self, phase):
        self.phase = phase
        self.report(phase)

    def update(self, state, stair_stage):
        """Return a deck velocity command when the survey is driving."""
        if stair_stage == Stage.FAILED:
            if self.phase != 'failed':
                self._report('failed')
            return None
        if self.phase == 'ground' and stair_stage != Stage.WAITING:
            self._report('stairs')
        if stair_stage != Stage.COMPLETE or self.phase in ('parked', 'failed'):
            return None
        if self.phase == 'stairs':
            self._report('landing')
        x, y, z = state.position
        if not (0.95 <= x <= 6.9 and 1.9 <= y <= 6.1 and z >= DECK_BASE_HEIGHT):
            self._report('failed')
            return None
        if self.phase == 'landing':
            if not self.ready:
                return None
            self.started = state.time
            self._report('survey')
        if self.phase == 'survey':
            if state.time - self.started > 120.0:
                self._report('failed')
                return None
            tx, ty = DECK_ROUTE[self.target]
            distance = math.hypot(tx - x, ty - y)
            if distance <= 0.28:
                self.target += 1
                if self.target == len(DECK_ROUTE):
                    self._report('parking')
                return 0.0, 0.0
            error = math.remainder(math.atan2(ty - y, tx - x) - state.yaw, math.tau)
            angular = math.copysign(min(0.38, 1.4 * abs(error)), error)
            if abs(error) > 0.25:
                return 0.0, angular
            speed = max(0.22, min(0.28, 0.55 * distance))
            return speed * math.cos(error), angular
        if self.phase == 'parking':
            if abs(state.forward_velocity) >= 0.06 or abs(state.angular_velocity[2]) >= 0.08:
                self.stopped_since = None
            elif self.stopped_since is None:
                self.stopped_since = state.time
            elif state.time - self.stopped_since >= 1.0:
                self._report('parked')
        return None
