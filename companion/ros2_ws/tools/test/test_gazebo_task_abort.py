from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import task1_gazebo_bootstrap as bootstrap
from task1_gazebo_bootstrap import ImuTakeoff


class Px4:
    def __init__(self, arming, landed):
        self.states = iter(arming)
        self.landed = iter(landed)
        self.commands = []

    def sample(self, topic):
        if topic == "vehicle_status":
            return f"    arming_state: {next(self.states)}"
        return f"    landed: {next(self.landed)}"

    def command(self, *args):
        self.commands.append(args)


def test_abort_waits_for_both_landing_and_disarm(monkeypatch):
    flight = ImuTakeoff.__new__(ImuTakeoff)
    flight.px4 = Px4([2, 2, 2, 1], [False, True, True])
    events = []
    flight.record = lambda stage, **fields: events.append(stage)
    monkeypatch.setattr(bootstrap.time, "sleep", lambda _: None)

    assert flight.abort(timeout_s=5.0)
    assert flight.px4.commands == [("commander", "land")]
    assert events == ["abort_land_requested", "abort_landed_disarmed"]


def test_abort_records_timeout_without_disarming(monkeypatch):
    flight = ImuTakeoff.__new__(ImuTakeoff)
    flight.px4 = Px4([2] * 8, [False] * 8)
    events = []
    flight.record = lambda stage, **fields: events.append((stage, fields))
    times = iter([10.0, 10.0, 11.0])
    monkeypatch.setattr(bootstrap.time, "monotonic", lambda: next(times))
    monkeypatch.setattr(bootstrap.time, "sleep", lambda _: None)

    assert not flight.abort(timeout_s=1.0)
    assert flight.px4.commands == [("commander", "land")]
    assert events[-1] == ("abort_landing_unconfirmed", {"landed": False, "armed": True})
