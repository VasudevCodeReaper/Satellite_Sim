"""What the visualizer shows has to be a real flight."""
import json
import re
from pathlib import Path

import numpy as np
import pytest

from physics_engine.avoidance import propagate_to_time
from physics_engine.collisions import d_crit, predict_closest_approach
from physics_engine.objects import StateVector
from physics_engine.physics import RE, rk4_step
from physics_engine.replay import lead, make_crowd, make_encounter, record, runs

PAGE = Path(__file__).parent.parent/"docs"


@pytest.mark.parametrize("angle, minutes, height", [(30, 5, 450), (90, 30, 800), (165, 50, 1300)])
def test_encounter_is_what_was_asked_for(angle, minutes, height):
    sat, debris = make_encounter(angle, 60*minutes, height, miss=0.02)
    distance, when = predict_closest_approach(sat, debris[101], steps=60*minutes + 60)
    assert distance == pytest.approx(0.02, abs=0.001)
    assert when == pytest.approx(60*minutes, abs=0.1)

    propagate_to_time(sat, 60*minutes)
    propagate_to_time(debris[101], 60*minutes)
    a, b = sat.state.v, debris[101].state.v
    assert np.degrees(np.arccos(a @ b/np.linalg.norm(a)/np.linalg.norm(b))) == pytest.approx(angle, abs=0.01)
    assert np.linalg.norm(sat.state.r) - RE == pytest.approx(height, abs=0.01)


def fly(row, seconds):
    state = StateVector(row[:3], row[3:])
    for _ in range(3):
        rk4_step(state, seconds/3)
    return np.concatenate([state.r, state.v])


def test_every_recorded_state_follows_from_the_one_before():
    run = record(*make_encounter(90, 1200))
    burns = {event["time"]: event["m_s"] for event in run["events"] if event["what"] in ("dodge", "burn")}
    assert run["time"][0] == -lead
    assert run["time"] == sorted(run["time"])

    for name, limit in ("satellite", 1e-5), ("planned", 1e-5), ("debris", 2e-3):
        rows = np.array(run["debris"][101] if name == "debris" else run[name])
        jumps = 0
        for a, b, start, end in zip(rows, rows[1:], run["time"], run["time"][1:]):
            if start != end:
                assert np.linalg.norm(fly(a, end - start)[:3] - b[:3]) < limit
            elif name == "satellite":
                #the same moment twice is a burn: the place stays, the speed changes
                assert np.linalg.norm(b[:3] - a[:3]) == 0
                assert 1000*np.linalg.norm(b[3:] - a[3:]) == pytest.approx(burns[start], abs=0.002)
                jumps += 1
        assert jumps == (len(burns) if name == "satellite" else 0)


def test_recording_ends_at_home():
    run = record(*make_encounter(60, 900))
    what = [event["what"] for event in run["events"]]
    assert what[:3] == ["alarm", "dodge", "pass"]
    assert what[-1] == "home"

    alarm, miss, home = [next(event["km"] for event in run["events"] if event["what"] == name) for name in ("alarm", "pass", "home")]
    assert alarm < d_crit < 2*d_crit <= miss
    assert home < 1e-3
    end = np.array(run["satellite"][-1]) - run["planned"][-1]
    assert np.linalg.norm(end[:3]) < 1e-3
    assert run["fuel"][0] == 50 and run["fuel"][-1] < 50
    json.dumps(run)


def test_no_danger_is_nothing_to_show():
    sat, debris = make_encounter(90, 1200, miss=5)
    with pytest.raises(ValueError):
        record(sat, debris)


def test_crowd_is_spread_around_the_whole_earth():
    crowd = make_crowd(2000)
    r = np.array([piece.state.r for piece in crowd.values()])
    v = np.array([piece.state.v for piece in crowd.values()])
    height = np.linalg.norm(r, axis=1) - RE
    assert 450 <= height.min() < height.max() <= 900
    assert np.abs(np.sum(r*v, axis=1)).max() < 1e-6
    assert np.linalg.norm((r/np.linalg.norm(r, axis=1)[:, None]).mean(axis=0)) < 0.03


#the crowded run takes a few seconds more, the others are enough to notice an old file
@pytest.mark.parametrize("number", range(4))
def test_saved_runs_are_up_to_date(number):
    saved = json.loads((PAGE/"runs.json").read_text())
    assert [run["name"] for run in saved] == [run[0] for run in runs]

    run, saved = record(*runs[number][2]()), saved[number]
    assert run["time"] == saved["time"]
    assert [event["what"] for event in run["events"]] == [event["what"] for event in saved["events"]]
    assert np.abs(np.array(run["satellite"]) - saved["satellite"]).max() < 1e-3


def test_page_has_all_its_files():
    for source in PAGE.glob("*.*"):
        if source.suffix in (".html", ".css", ".js"):
            text = source.read_text(encoding="utf-8")
            for name in re.findall(r"""(?:src=|href=|from |url\(|map\(|fetch\()['"]?([\w./-]+\.(?:js|css|json|webp|woff2)\b)""", text):
                assert (PAGE/name).is_file(), f"{source.name} asks for {name}"
