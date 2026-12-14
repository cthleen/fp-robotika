"""Exercise the mezzanine handoff and bounded survey route."""

from types import SimpleNamespace

from fp_robotika.b2w_deck import DECK_ROUTE, DeckSurvey
from fp_robotika.b2w_stairs import Stage


def _state(x=1.55, y=4.0, z=2.95, time=0.0):
    return SimpleNamespace(
        position=(x, y, z), yaw=0.0, time=time,
        forward_velocity=0.0, angular_velocity=(0.0, 0.0, 0.0),
    )


def test_survey_waits_until_ready_and_parks_after_covering_the_loop():
    phases = []
    survey = DeckSurvey(phases.append)
    assert survey.update(_state(z=1.0), Stage.CLIMBING) is None
    assert survey.update(_state(), Stage.COMPLETE) is None
    assert phases == ['stairs', 'landing']

    survey.ready = True
    assert survey.update(_state(time=1.0), Stage.COMPLETE)[0] > 0.0
    for tick, (x, y) in enumerate(DECK_ROUTE, start=2):
        survey.update(_state(x, y, time=float(tick)), Stage.COMPLETE)
    x, y = DECK_ROUTE[-1]
    assert survey.update(_state(x, y, time=6.0), Stage.COMPLETE) is None
    assert survey.update(_state(x, y, time=7.0), Stage.COMPLETE) is None
    assert phases == ['stairs', 'landing', 'survey', 'parking', 'parked']


def test_survey_stops_on_loss_of_deck_clearance():
    survey = DeckSurvey(lambda _phase: None)
    survey.ready = True
    assert survey.update(_state(), Stage.COMPLETE)[0] > 0.0
    assert survey.update(_state(y=6.4, time=1.0), Stage.COMPLETE) is None
    assert survey.phase == 'failed'
