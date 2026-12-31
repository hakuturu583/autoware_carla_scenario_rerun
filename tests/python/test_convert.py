"""Converting trajectory logs, and reading the recordings back with Rerun's
dataframe API."""

from __future__ import annotations

import concurrent.futures
import json
import logging
import multiprocessing
import pickle
import math
import shutil
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import autoware_carla_scenario_rerun as acsr
from conftest import BIG_EPISODE, SCHEMA, TEST_MAP, V1_LOG, v2_records, write_log


def jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def cells(frame, column: str) -> list:
    return [c for c in frame[column] if c is not None]


# ---------------------------------------------------------------------------
# The schema and the generated types
# ---------------------------------------------------------------------------


def test_record_types_are_the_schemas() -> None:
    schema = json.loads(SCHEMA.read_text())
    consts = [schema["$defs"][ref["$ref"].rsplit("/", 1)[1]]["properties"]["type"]["const"] for ref in schema["oneOf"]]
    assert acsr.RECORD_TYPES == consts
    assert acsr.SCHEMA_VERSION == schema["x-schema-version"]
    assert acsr.RERUN_VERSION.startswith("0.38.")


def test_fixtures_follow_the_schema(v2_log: Path) -> None:
    jsonschema = pytest.importorskip("jsonschema")
    validator = jsonschema.Draft202012Validator(json.loads(SCHEMA.read_text()))
    for path in (V1_LOG, v2_log):
        for record in jsonl(path):
            validator.validate(record)


# ---------------------------------------------------------------------------
# A real version-1 log
# ---------------------------------------------------------------------------


def test_v1_log(v1_log: Path, tmp_path: Path, read_rrd, rrd_columns) -> None:
    out = tmp_path / "v1.rrd"
    stats = acsr.convert(v1_log, out, map_path=TEST_MAP)
    records = jsonl(v1_log)
    ticks = [r for r in records if r["type"] == "tick"]
    assert stats["ok"] and stats["error"] is None
    assert stats["schema_version"] == 1
    assert stats["ticks"] == len(ticks) == 334
    assert stats["lines"] == len(records)
    assert stats["actors"] == 1
    assert stats["traffic_lights"] == 15
    # No result record in version 1: _result.json beside the log is read.
    assert stats["has_result"]
    assert stats["unknown_types"] == {}
    assert out.stat().st_size == stats["rrd_bytes"] > 0

    columns = rrd_columns(out)
    for entity in (
        "/world/actors:Boxes3D:centers",
        "/world/actors/velocity:Arrows3D:vectors",
        "/ego/speed_mps:Scalars:scalars",
        "/ego/control:Scalars:scalars",
        "/world/traffic_lights:Boxes3D:centers",
        "/world/traffic_lights/bulbs:Points3D:positions",
        "/world/traffic_lights/tags:Points3D:labels",
        "/world/traffic_lights/stops:Points3D:positions",
        "/result:TextDocument:text",
        "/result/passed:Scalars:scalars",
        "/map/lanelet2/lane_boundaries:LineStrips3D:strips",
        "/map/lanelet2/stop_lines:LineStrips3D:strips",
        "/info:TextDocument:text",
    ):
        assert entity in columns, entity

    df = read_rrd(out, ["/world/actors", "/world/actors/velocity", "/ego/**"])
    # One row per tick on the frame timeline, at the tick's frame and time.
    assert df["frame"].tolist() == [r["frame"] for r in ticks]
    sim = df["sim_time"].dt.total_seconds().to_numpy()
    assert np.allclose(sim, [r["t"] for r in ticks], atol=1e-6)
    centers = df["/world/actors:Boxes3D:centers"].tolist()
    assert [len(c) for c in centers] == [len(r["actors"]) for r in ticks]
    for row, tick in zip(df["/world/actors/velocity:Arrows3D:vectors"], ticks):
        (_, *_, vx, vy, vz) = tick["actors"][0]
        assert np.allclose(row[0], [vx, -vy, vz], atol=1e-4)
    speeds = [c[0] for c in df["/ego/speed_mps:Scalars:scalars"]]
    expected = [math.hypot(*r["actors"][0][7:10]) for r in ticks]
    assert np.allclose(speeds, expected, atol=1e-4)
    controls = df["/ego/control:Scalars:scalars"].tolist()
    assert np.allclose(controls[5], ticks[5]["control"]["78"][:3])
    # The box: its centre is the origin plus the turned offset, y flipped.
    x, y, z = ticks[0]["actors"][0][1:4]
    actor = next(r for r in records if r["type"] == "actor")
    cx, cy, cz = centers[0][0]
    assert abs(cx - x) < 0.05 and abs(cy + y) < 0.05 and abs(cz - (z + actor["center"][2])) < 0.05
    labels = cells(df, "/world/actors:Boxes3D:labels")
    assert labels == [["78 vehicle.lincoln.mkz Ego"]]

    # The heads as wireframe boxes; three bulbs each, the one the state
    # names lit; each light's id and state above it.
    light_records = [r for r in records if r["type"] == "traffic_light"]
    heads = sum(len(r["boxes"]) for r in light_records)
    housings = read_rrd(out, "/world/traffic_lights", index=None)
    assert len(housings["/world/traffic_lights:Boxes3D:half_sizes"][0]) == heads
    lights = read_rrd(out, ["/world/traffic_lights/bulbs", "/world/traffic_lights/tags"])
    colors = cells(lights, "/world/traffic_lights/bulbs:Points3D:colors")
    changes = [r for r in ticks if r.get("lights")]
    assert len(colors) == len(changes)
    assert all(len(c) == 3 * heads for c in colors)
    red, dim_yellow, dim_green, green = 0xFF0000FF, 0x463800FF, 0x003E00FF, 0x00DC00FF
    assert colors[0].tolist()[:3] == [red, dim_yellow, dim_green]  # every light red
    assert colors[-1].tolist()[-3:] == [0x460000FF, dim_yellow, green]
    tags = cells(lights, "/world/traffic_lights/tags:Points3D:labels")
    # No light of the test map is near these (Town10HD's): named by CARLA's ids.
    assert list(tags[0]) == [f"carla {r['id']} Red" for r in light_records]
    assert list(tags[-1]) == [f"carla {r['id']} Green" for r in light_records]
    tag_colors = cells(lights, "/world/traffic_lights/tags:Points3D:colors")
    assert set(tag_colors[0].tolist()) == {red} and set(tag_colors[-1].tolist()) == {green}

    # Each light's state for the state timeline view; the run fails at its end.
    scenario = read_rrd(out, "/scenario/**")
    lanes = {c.split(":")[0] for c in scenario.columns if c.endswith(":StateChange:state")}
    ids = {r["id"] for r in records if r["type"] == "traffic_light"}
    assert lanes == {"/scenario/progress"} | {f"/scenario/traffic_lights/carla_{i}" for i in ids}
    progress = cells(scenario, "/scenario/progress:StateChange:state")
    assert [p[0] for p in progress] == ["running", "failed"]


# ---------------------------------------------------------------------------
# Version 2: every record type
# ---------------------------------------------------------------------------


def test_v2_log(v2_log: Path, tmp_path: Path, read_rrd) -> None:
    out = tmp_path / "v2.rrd"
    # Strict: every record and field the log has is in the schema (the ones
    # not drawn yet -- `rear_axle`, `turn_indicators`, `tick.angular_velocity`
    # -- included).
    stats = acsr.convert(v2_log, out, strict=True)
    assert stats["unknown_types"] == {} and stats["unknown_fields"] == {}
    assert stats["schema_version"] == 2
    assert stats["ticks"] == 40
    assert stats["actors"] == 3
    assert stats["markers"] == 5
    assert stats["plans"] == 4
    assert stats["metrics"] == 40
    assert stats["conditions"] == 5
    assert stats["actions"] == 6
    assert stats["events"] == 7
    assert stats["has_result"]
    # The map record names the file, and its offsets place it.
    assert stats["map"] == str(TEST_MAP)
    assert stats["warnings"] == []

    df = read_rrd(out, ["/world/actors", "/world/actors/events"])
    counts = [len(c) for c in df["/world/actors:Boxes3D:centers"]]
    assert counts == [2] * 10 + [3] * 10 + [2] * 20
    # Sizes and labels go again whenever who is on the road changes.
    labels = cells(df, "/world/actors:Boxes3D:labels")
    assert [list(lbl) for lbl in labels] == [
        ["1 vehicle.lincoln.mkz ego", "2 vehicle.tesla.model3"],
        ["1 vehicle.lincoln.mkz ego", "2 vehicle.tesla.model3", "3 walker.pedestrian.0001 pedestrian"],
        ["1 vehicle.lincoln.mkz ego", "3 walker.pedestrian.0001 pedestrian"],
    ]
    events = [list(e) for e in cells(df, "/world/actors/events:TextLog:text")]
    assert ["gone 2 vehicle.tesla.model3"] in events

    plan = read_rrd(out, ["/world/ego/plan", "/world/ego/plan/points"])
    strips = plan["/world/ego/plan:LineStrips3D:strips"].tolist()
    # Set at frame 105, a plan's each at 110, 112 and 120, cleared at 115.
    assert [len(s) for s in strips] == [2, 1, 1, 0, 1]
    assert plan["frame"].tolist() == [105, 110, 112, 115, 120]
    assert np.allclose(strips[0][0][2], [20.0, -3.0, 0.2])
    points = plan["/world/ego/plan/points:Points3D:positions"].tolist()
    assert [len(p) for p in points] == [2, 4, 4, 0, 4]

    # While a plan is drawn, the markers drawn before it: none first, none
    # once cleared, and none for the plan after the clearing.
    previous = read_rrd(out, "/world/ego/plan/previous")
    assert previous["frame"].tolist() == [105, 110, 112, 115, 120]
    strips = previous["/world/ego/plan/previous:LineStrips3D:strips"].tolist()
    assert [len(s) for s in strips] == [0, 2, 1, 0, 0]
    # At 112, plan 2's line exactly as its markers drew it (y flipped).
    assert np.allclose(strips[2][0][0], [11.0, 2.0, 0.4])
    # Speed against time ahead: the plan's, after the plan the step before
    # it; cleared with the markers at 115.
    profile = read_rrd(out, "/plan_profile/speed")
    assert profile["frame"].tolist() == [105, 110, 112, 115, 120]
    strips = profile["/plan_profile/speed:LineStrips2D:strips"].tolist()
    assert [len(s) for s in strips] == [1, 2, 2, 0, 2]
    assert np.allclose(np.stack(strips[0][0]), [[0.15, 10.0], [0.25, 10.0], [0.35, 10.0]], atol=1e-4)
    assert np.allclose([p[1] for p in strips[2][1]], [5.0] * 3, atol=1e-4)
    series = read_rrd(out, "/plan/**")
    inference = [c[0] for c in cells(series, "/plan/inference_seconds:Scalars:scalars")]
    assert np.allclose(inference, [0.01, 0.02, 0.03, 0.04])
    target = [c[0] for c in cells(series, "/plan/debug/speed_target:Scalars:scalars")]
    assert target == [10.0, 10.0, 5.0, 5.0]
    nan = [c[0] for c in cells(series, "/plan/debug/nan:Scalars:scalars")]
    assert len(nan) == 1 and math.isnan(nan[0])

    # The metrics computed once the run was over: one series each, over the
    # frames it was computed for; NaN where it read nothing.
    metrics = read_rrd(out, "/metrics/**")
    distance = [c[0] for c in cells(metrics, "/metrics/min_distance_to_obstacle_m:Scalars:scalars")]
    assert np.allclose(distance, [10.0 - 0.2 * i for i in range(40)])
    ttc = [c[0] for c in cells(metrics, "/metrics/crime_ttc_s:Scalars:scalars")]
    assert math.isnan(ttc[0]) and np.allclose(ttc[1:], [3.0, 2.0, 1.0])
    # A boolean or enum metric is a state timeline, a change wherever it
    # changed; `(no value)` where it read nothing. Not a series.
    assert not any(c.startswith(("/metrics/offroad", "/metrics/phase")) for c in metrics.columns)
    metric_states = read_rrd(out, "/metric_states/**")

    def metric_state(key: str) -> list[tuple[int, str]]:
        column = f"/metric_states/{key}:StateChange:state"
        return [(f, c[0]) for f, c in zip(metric_states["frame"], metric_states[column]) if c is not None]
    assert metric_state("offroad") == [(100, "(no value)"), (101, "false"), (120, "true"), (125, "false")]
    assert metric_state("phase") == [(100, "cruise"), (110, "merge"), (130, "stop")]

    cond = read_rrd(out, "/conditions/pass/0")
    values = [c[0] for c in cond["/conditions/pass/0:Scalars:scalars"]]
    # Carried forward on every tick: 0 until frame 130, 1 from then on.
    assert len(values) == 40
    assert values[:30] == [0.0] * 30 and values[30:] == [1.0] * 10

    result = read_rrd(out, ["/result/log", "/result/passed"])
    assert cells(result, "/result/passed:Scalars:scalars")[0][0] == 1.0

    # The state timeline view: the run, its conditions and its lights.
    scenario = read_rrd(out, "/scenario/**")

    def states(entity: str) -> list[tuple[int, str]]:
        column = f"/scenario/{entity}:StateChange:state"
        return [(f, c[0]) for f, c in zip(scenario["frame"], scenario[column]) if c is not None]
    assert states("progress") == [(100, "running"), (139, "passed")]
    # A condition's lane is named by its label.
    assert states("conditions/pass/reached_goal") == [(100, "not_satisfied"), (130, "satisfied")]
    assert states("conditions/fail/collision") == [(100, "not_satisfied")]
    # Light 9 is the map's traffic-light element 30: named by its Lanelet2 id.
    assert states("traffic_lights/30") == [(100, "Red"), (125, "Green")]
    tags = read_rrd(out, "/world/traffic_lights/tags")
    assert [list(t) for t in cells(tags, "/world/traffic_lights/tags:Points3D:labels")] == [["30 Red"], ["30 Green"]]
    # Each action's lifecycle, named by its label.
    assert states("actions/cut_in") == [
        (100, "standbyState"), (105, "startTransition"), (106, "runningState"),
        (115, "endTransition"), (116, "completeState"),
    ]
    assert states("actions/lead_speed") == [(100, "runningState")]
    # The turn indicators change with a command, not with every plan.
    assert states("turn_indicator") == [(105, "left"), (120, "off")]
    style = read_rrd(out, "/scenario/actions/cut_in", index=None)
    assert list(style["/scenario/actions/cut_in:StateConfiguration:labels"][0]) == [
        "standby", "start", "running", "end", "complete",
    ]
    style = read_rrd(out, "/scenario/conditions/pass/reached_goal", index=None)
    labels = style["/scenario/conditions/pass/reached_goal:StateConfiguration:labels"][0]
    assert list(labels) == ["satisfied", "not satisfied"]
    assert "PASSED" in cells(result, "/result/log:TextLog:text")[0][0]

    # The scenario's events, in order, a collision and a fall as warnings.
    log = read_rrd(out, "/scenario/events")
    texts = [c[0] for c in cells(log, "/scenario/events:TextLog:text")]
    levels = [c[0] for c in cells(log, "/scenario/events:TextLog:level")]
    assert log["frame"].tolist() == [108, 109, 110, 112, 114, 116, 135]
    assert texts[0].startswith("nade: adversity cut_in by npc at any")
    assert texts[1] == "route: npc reached waypoint 1 (time target, driver mode) at 0.45 s, +0.15 s from 0.30 s"
    assert texts[2] == "appear: spawned pedestrian (3 walker.pedestrian.0001 pedestrian)"
    assert texts[3] == "collision start: npc (2) and pedestrian (3), impulse 120.0 N*s"
    assert texts[4] == "collision end: npc (2) and pedestrian (3), impulse 150.0 N*s, lasted 0.10 s"
    assert texts[5] == "walker 3 pedestrian fell (dropped 0.60 m, tilted 70 deg)"
    # No label: the run despawned it. The actor named as world/actors labels it.
    assert texts[6] == "despawned pedestrian (3 walker.pedestrian.0001 pedestrian) (fallen)"
    assert levels == ["INFO", "INFO", "INFO", "WARN", "WARN", "WARN", "INFO"]

    # The ego's pose, which the chase view follows: its position and its yaw.
    pose = read_rrd(out, "/world/ego/pose")
    translations = pose["/world/ego/pose:Transform3D:translation"].tolist()
    assert len(translations) == 40 and np.allclose(translations[3][0], [3.0, -2.0, 0.1])
    (x, y, z, w) = pose["/world/ego/pose:Transform3D:quaternion"][3][0]
    assert abs(x) < 1e-6 and abs(y) < 1e-6
    assert math.isclose(math.degrees(2 * math.atan2(z, w)), -13.0, abs_tol=1e-3)  # yaw 13, y flipped

    path = read_rrd(out, "/world/ego/driven_path", index=None)
    strip = path["/world/ego/driven_path:LineStrips3D:strips"][0][0]
    # The ego drives 1 m a tick: a point every tick, y flipped.
    assert len(strip) == 40 and np.allclose(strip[3], [3.0, -2.0, 0.1])

    info = read_rrd(out, "/info", index=None)
    assert str(BIG_EPISODE) in info["/info:TextDocument:text"][0][0]

    lanes = read_rrd(out, "/map/lanelet2/**", index=None)
    bounds = lanes["/map/lanelet2/lane_boundaries:LineStrips3D:strips"][0]
    assert len(bounds) == 3  # ways 11, 10, 12: each once
    # Node 1 (lat 0, lon 0) is the map origin: x_map - ox, y_map - oy, z - z_offset.
    first = bounds[1][0]
    assert np.allclose(first, [-10.0, -20.0, -1.0], atol=1e-4)
    assert len(lanes["/map/lanelet2/stop_lines:LineStrips3D:strips"][0]) == 1


def test_simd_json_gives_the_same_recording(v2_log: Path, tmp_path: Path, read_rrd) -> None:
    a = acsr.convert(v2_log, tmp_path / "a.rrd", parser="serde_json")
    b = acsr.convert(v2_log, tmp_path / "b.rrd", parser="simd_json")
    for key in ("ticks", "actors", "actor_rows", "markers", "plans", "conditions", "actions", "events", "lines"):
        assert a[key] == b[key]
    da = read_rrd(tmp_path / "a.rrd", "/world/**")
    db = read_rrd(tmp_path / "b.rrd", "/world/**")
    assert da.drop(columns="rerun_segment_id").to_json(date_format="iso") == db.drop(
        columns="rerun_segment_id"
    ).to_json(date_format="iso")


# ---------------------------------------------------------------------------
# Unknown record types, malformed lines, empty files
# ---------------------------------------------------------------------------


def test_unknown_types_warn_once_per_type(tmp_path: Path, caplog, read_rrd) -> None:
    extra = ['{"type":"telemetry","x":1}'] * 3 + ['{"type":"future_thing"}']
    log = write_log(tmp_path / "Case-7.trajectory.jsonl", v2_records(ticks=5), extra)
    first_line = len(v2_records(ticks=5)) + 1
    with caplog.at_level(logging.WARNING, logger=acsr.LOGGER_NAME):
        stats = acsr.convert(log, tmp_path / "Case-7.rrd")
    assert stats["unknown_types"] == {"telemetry": 3, "future_thing": 1}
    assert stats["unknown_first_lines"] == {"telemetry": first_line, "future_thing": first_line + 3}
    warnings = [r for r in caplog.records if r.name == acsr.LOGGER_NAME]
    assert len(warnings) == 2, [r.getMessage() for r in warnings]
    by_type = {("telemetry" if "`telemetry`" in r.getMessage() else "future_thing"): r for r in warnings}
    assert all(r.levelno == logging.WARNING for r in warnings)
    message = by_type["telemetry"].getMessage()
    assert "Case-7.trajectory.jsonl" in message and "3 line(s)" in message and f"line {first_line}" in message
    # ... and in the recording, for whoever opens it in the viewer.
    diag = read_rrd(tmp_path / "Case-7.rrd", "/diagnostics/**", index=None)
    text = diag["/diagnostics/unknown_types/telemetry:TextLog:text"][0][0]
    assert "telemetry" in text and "3 line(s)" in text
    assert diag["/diagnostics/unknown_types/telemetry:TextLog:level"][0][0] == "WARN"


def test_strict_refuses_unknown_types(tmp_path: Path) -> None:
    log = write_log(tmp_path / "x.trajectory.jsonl", v2_records(ticks=3), ['{"type":"telemetry"}'])
    with pytest.raises(acsr.UnknownRecordTypeError) as info:
        acsr.convert(log, tmp_path / "x.rrd", strict=True)
    assert info.value.line == len(v2_records(ticks=3)) + 1
    assert info.value.record_type == "telemetry"
    assert isinstance(info.value, acsr.ConversionError)
    assert not (tmp_path / "x.rrd").exists()


@pytest.mark.parametrize(
    ("bad", "expect"),
    [
        ("{not json", "line"),
        ('{"type":"tick","frame":"x","t":0,"actors":[],"control":{}}', "invalid type"),
        ('{"type":"tick","frame":1,"t":0,"control":{}}', "missing field `actors`"),
        ('{"type":"actor","id":1}', "missing field"),
        ('{"frame":1}', "not a trajectory record"),
    ],
)
def test_malformed_lines_say_which(tmp_path: Path, bad: str, expect: str) -> None:
    records = v2_records(ticks=3)
    log = write_log(tmp_path / "bad.trajectory.jsonl", records, [bad])
    with pytest.raises(acsr.MalformedLineError) as info:
        acsr.convert(log, tmp_path / "bad.rrd")
    line = len(records) + 1
    assert info.value.line == line
    assert f":{line}: " in str(info.value) and expect in str(info.value)


def test_empty_file(tmp_path: Path, read_rrd) -> None:
    log = tmp_path / "Empty.trajectory.jsonl"
    log.write_text("")
    stats = acsr.convert(log)
    assert stats["output"] == str(tmp_path / "Empty.rrd")
    assert stats["ticks"] == 0 and stats["lines"] == 0
    assert stats["warnings"] == ["the trajectory log is empty"]
    diag = read_rrd(tmp_path / "Empty.rrd", "/diagnostics/**", index=None)
    assert "empty" in diag["/diagnostics/empty:TextLog:text"][0][0]


def test_missing_file_is_a_conversion_error(tmp_path: Path) -> None:
    with pytest.raises(acsr.ConversionError):
        acsr.convert(tmp_path / "none.trajectory.jsonl", tmp_path / "none.rrd")


def test_missing_map_is_a_warning(tmp_path: Path) -> None:
    records = v2_records(ticks=3)
    records[1]["lanelet2"]["path"] = "/nowhere/lanelet2_map.osm"
    log = write_log(tmp_path / "m.trajectory.jsonl", records)
    stats = acsr.convert(log, tmp_path / "m.rrd")
    assert stats["map"] is None
    assert any("not on this machine" in w for w in stats["warnings"])
    # map_dir finds it by the CARLA map's name.
    stats = acsr.convert(log, tmp_path / "m.rrd", map_dir=TEST_MAP.parent.parent)
    assert stats["map"] == str(TEST_MAP)


# ---------------------------------------------------------------------------
# A whole output directory
# ---------------------------------------------------------------------------


def test_convert_dir(tmp_path: Path, read_rrd) -> None:
    acsr.clear_map_cache()
    runs = tmp_path / "outputs" / "2026-10-18" / "08-48-12"
    for i in range(6):
        write_log(runs / f"Case-{i}.trajectory.jsonl", v2_records(ticks=10 + i))
    shutil.copy(V1_LOG, runs / V1_LOG.name)
    write_log(runs / "nested" / "Broken.trajectory.jsonl", v2_records(ticks=2), ["{oops"])
    results = acsr.convert_dir(tmp_path / "outputs", jobs=3, out_dir=tmp_path / "rrd", map_dir=TEST_MAP.parent.parent)
    assert len(results) == 8
    failed = [r for r in results if not r["ok"]]
    assert len(failed) == 1 and failed[0]["error_type"] == "MalformedLineError"
    assert failed[0]["input"].endswith("Broken.trajectory.jsonl")
    ok = [r for r in results if r["ok"]]
    assert sorted(r["ticks"] for r in ok if r["schema_version"] == 2) == list(range(10, 16))
    for r in ok:
        assert Path(r["output"]).is_file()
        assert Path(r["output"]).is_relative_to(tmp_path / "rrd" / "2026-10-18" / "08-48-12")
    # One map for all of them, read once. (The real log's Town10HD_Opt is not
    # under map_dir: a warning, and no map.)
    with_map = [r for r in ok if r["map"]]
    assert len(with_map) == 6
    town10 = next(r for r in ok if r["schema_version"] == 1)
    assert any("no Lanelet2 map of Town10HD_Opt" in w for w in town10["warnings"])
    assert sum(not r["map_cached"] for r in with_map) == 1


# ---------------------------------------------------------------------------
# The GIL
# ---------------------------------------------------------------------------


def test_conversion_releases_the_gil(tmp_path: Path) -> None:
    records = v2_records(ticks=3)
    head, tail = records[:4], records[-1]
    lines = []
    for i in range(60_000):
        actors = [[a, i * 0.1, a * 3.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0] for a in range(1, 13)]
        lines.append(json.dumps({"type": "tick", "frame": 100 + i, "t": round(i * 0.05, 3), "actors": actors,
                                 "control": {"1": [0.1, 0.0, 0.0, 1]}}))
    log = write_log(tmp_path / "Big.trajectory.jsonl", [*head, tail], lines)

    counter = 0
    done = threading.Event()

    def count() -> None:
        nonlocal counter
        while not done.is_set():
            counter += 1

    worker = threading.Thread(target=count)
    worker.start()
    try:
        time.sleep(0.2)
        # How fast the thread counts with the main thread idle.
        rate = counter / 0.2
        before = counter
        start = time.perf_counter()
        acsr.convert(log, tmp_path / "Big.rrd", no_map=True)
        elapsed = time.perf_counter() - start
        during = counter - before
    finally:
        done.set()
        worker.join()
    # Holding the GIL for the call would stop the counter for all of it (it
    # could only run up to the call, within one switch interval, 5 ms).
    assert elapsed > 0.05, elapsed
    assert during > 0.2 * rate * elapsed, (during, rate, elapsed)


def test_rerun_verifies_the_recordings(v1_log: Path, v2_log: Path, tmp_path: Path) -> None:
    """`rerun rrd verify` (the viewer's own loader) reads both back cleanly."""
    import subprocess
    import sys

    outs = [tmp_path / "v1.rrd", tmp_path / "v2.rrd"]
    acsr.convert(v1_log, outs[0], map_path=TEST_MAP)
    acsr.convert(v2_log, outs[1])
    rerun = Path(sys.executable).with_name("rerun")
    if not rerun.exists():
        pytest.skip("no rerun executable beside the interpreter")
    done = subprocess.run([str(rerun), "rrd", "verify", *map(str, outs)], capture_output=True, text=True)
    assert done.returncode == 0, done.stdout + done.stderr


def test_recordings_open_with_their_layout(v2_log: Path, tmp_path: Path) -> None:
    """The blueprint is in the file, active: a chase view on the ego and the
    state timelines of the conditions and the actions, and -- the log has
    plans -- the plan's speed and its series, and -- it has metrics -- the
    numbers' series and the booleans' and enums' states; the rest is left to
    the blueprint panel."""
    import subprocess
    import sys

    out = tmp_path / "v2.rrd"
    acsr.convert(v2_log, out)
    rerun = Path(sys.executable).with_name("rerun")
    if not rerun.exists():
        pytest.skip("no rerun executable beside the interpreter")
    done = subprocess.run([str(rerun), "rrd", "print", "--verbose", str(out)], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    text = done.stdout
    assert f'StoreId(Blueprint, "autoware_carla_scenario", "{v2_log.name.split(".")[0]}.blueprint"), make_active: true' in text
    assert text.count("ViewBlueprint:class_identifier") == 7
    for expected in ("/world/ego/pose@Transform3D", "EyeControls3D:position", "EyeControls3D:look_target"):
        assert expected in text, expected


@pytest.mark.parametrize("shown", [False, True])
def test_the_light_labels_start_hidden_unless_asked_for(v2_log: Path, tmp_path: Path, shown: bool) -> None:
    """The lights' labels, and their stop lines' names, are entities of their
    own (the stop lines are still drawn without them), hidden in the 3D view
    by an EntityBehavior override unless ``traffic_light_labels``."""
    import subprocess
    import sys

    out = tmp_path / "v2.rrd"
    acsr.convert(v2_log, out, traffic_light_labels=shown)
    rerun = Path(sys.executable).with_name("rerun")
    if not rerun.exists():
        pytest.skip("no rerun executable beside the interpreter")
    done = subprocess.run([str(rerun), "rrd", "print", "--verbose", str(out)], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    text = done.stdout
    assert "/world/traffic_lights/tags" in text
    assert "/world/traffic_lights/stop_tags" in text
    hidden = [
        line
        for line in text.splitlines()
        if "ViewContents/overrides/world/traffic_lights/" in line and "/visualizers" in line
    ]
    if shown:
        assert hidden == []
    else:
        assert any("/tags/visualizers" in line for line in hidden), text[-2000:]
        assert any("/stop_tags/visualizers" in line for line in hidden), text[-2000:]
        assert "EntityBehavior:visible" in text


# ---------------------------------------------------------------------------
# Forward compatibility: fields the schema does not define, nulls
# ---------------------------------------------------------------------------


def test_a_metric_value_of_another_kind_warns(tmp_path: Path, read_rrd) -> None:
    """A metric's kind is that of its first value but null; a value of
    another kind is drawn as no value, with a warning."""
    records = v2_records(ticks=6)
    for r in records:
        if r["type"] == "metric":
            r["values"] = {"offroad": r["frame"] != 102, "lane": 1.0}
            if r["frame"] >= 103:
                r["values"].update(offroad=0.5, lane="left")
    log = write_log(tmp_path / "Mixed.trajectory.jsonl", records)
    stats = acsr.convert(log, tmp_path / "Mixed.rrd", strict=True)
    assert stats["metrics"] == 6
    assert sorted(w.split("`")[1] for w in stats["warnings"]) == ["lane", "offroad"]
    assert any("`offroad` is a boolean, but 3 of its value(s) are not (the first, a number at frame 103)" in w
               for w in stats["warnings"])
    states = read_rrd(tmp_path / "Mixed.rrd", "/metric_states/**")
    offroad = [(f, c[0]) for f, c in zip(states["frame"], states["/metric_states/offroad:StateChange:state"])
               if c is not None]
    assert offroad == [(100, "true"), (102, "false"), (103, "(no value)")]
    lane = [c[0] for c in read_rrd(tmp_path / "Mixed.rrd", "/metrics/**")["/metrics/lane:Scalars:scalars"]
            if c is not None]
    assert lane[:3] == [1.0, 1.0, 1.0] and all(math.isnan(v) for v in lane[3:])


def test_unknown_fields_warn_and_convert(tmp_path: Path, caplog, read_rrd) -> None:
    records = v2_records(ticks=6)
    records[0]["weather"] = "rain"  # world
    records[1]["lanelet2"]["mtime"] = 3  # map -> FileRef
    for r in records:
        if r["type"] == "tick":
            r["gnss"] = [1, 2]
    log = write_log(tmp_path / "New.trajectory.jsonl", records)
    ticks_from = next(i for i, r in enumerate(records) if r["type"] == "tick") + 1
    with caplog.at_level(logging.WARNING, logger=acsr.LOGGER_NAME):
        stats = acsr.convert(log, tmp_path / "New.rrd")
    assert stats["ticks"] == 6
    assert stats["unknown_fields"] == {"map.lanelet2.mtime": 1, "tick.gnss": 6, "world.weather": 1}
    assert stats["unknown_field_first_lines"] == {"map.lanelet2.mtime": 2, "tick.gnss": ticks_from, "world.weather": 1}
    messages = [r.getMessage() for r in caplog.records if r.name == acsr.LOGGER_NAME]
    assert sum("`tick.gnss` on 6 line(s)" in m for m in messages) == 1
    diag = read_rrd(tmp_path / "New.rrd", "/diagnostics/**", index=None)
    assert "world.weather" in diag["/diagnostics/unknown_fields/world.weather:TextLog:text"][0][0]
    with pytest.raises(acsr.UnknownFieldError) as info:
        acsr.convert(log, tmp_path / "New.rrd", strict=True)
    assert (info.value.line, info.value.field) == (1, "world.weather")


def test_null_numbers_are_nan(tmp_path: Path, read_rrd) -> None:
    records = v2_records(ticks=4)
    tick = next(r for r in records if r["type"] == "tick" and r["frame"] == 102)
    tick["actors"][0][7] = None  # vx, as orjson writes NaN
    tick["actors"][0][1] = None
    log = write_log(tmp_path / "Nan.trajectory.jsonl", records)
    stats = acsr.convert(log, tmp_path / "Nan.rrd")
    assert stats["null_numbers"] == 2 and stats["ticks"] == 4
    assert any("null" in w for w in stats["warnings"])
    df = read_rrd(tmp_path / "Nan.rrd", "/world/actors/velocity")
    row = df[df["frame"] == 102]["/world/actors/velocity:Arrows3D:vectors"].iloc[0]
    assert math.isnan(row[0][0])


# ---------------------------------------------------------------------------
# Which map, and how it is placed
# ---------------------------------------------------------------------------


def test_another_map_is_placed_by_itself(tmp_path: Path, read_rrd) -> None:
    other = tmp_path / "maps" / "TestTown" / "lanelet2_map.osm"
    other.parent.mkdir(parents=True)
    other.write_text(TEST_MAP.read_text().replace("<!--", "<!-- another copy;"))
    (other.parent / "map_projector_info.yaml").write_text("projector_type: Local\n")
    log = write_log(tmp_path / "o.trajectory.jsonl", v2_records(ticks=3))
    for kwargs in ({"map_path": other}, {}):
        if not kwargs:
            # The recorded file is gone: map_dir finds the other copy.
            records = v2_records(ticks=3)
            records[1]["lanelet2"]["path"] = "/nowhere/lanelet2_map.osm"
            log = write_log(tmp_path / "o.trajectory.jsonl", records)
            kwargs = {"map_dir": tmp_path / "maps"}
        stats = acsr.convert(log, tmp_path / "o.rrd", **kwargs)
        assert stats["map"] == str(other)
        assert any("is not the Lanelet2 map the run recorded" in w for w in stats["warnings"]), stats["warnings"]
        lanes = read_rrd(tmp_path / "o.rrd", "/map/lanelet2/**", index=None)
        # Not shifted by the run's mgrs_offset/z_offset (10, 20, 1): its own origin.
        first = lanes["/map/lanelet2/lane_boundaries:LineStrips3D:strips"][0][1][0]
        assert np.allclose(first, [0.0, 0.0, 0.0], atol=1e-4)


def test_an_unreadable_map_is_a_warning(tmp_path: Path) -> None:
    broken = tmp_path / "broken" / "TestTown" / "lanelet2_map.osm"
    broken.parent.mkdir(parents=True)
    broken.write_text("<osm><node id='1' lat='0' lon='0'></way></osm>")
    log = write_log(tmp_path / "b.trajectory.jsonl", v2_records(ticks=3))
    stats = acsr.convert(log, tmp_path / "b.rrd", map_path=broken)
    assert stats["map"] is None and stats["ticks"] == 3
    assert any("no map drawn" in w for w in stats["warnings"])
    # Not remembered: once the file is fixed, the next conversion draws it.
    shutil.copy(TEST_MAP, broken)
    assert acsr.convert(log, tmp_path / "b.rrd", map_path=broken)["map"] == str(broken)


# ---------------------------------------------------------------------------
# Errors: what they say, that they pickle, and that nothing half-written stays
# ---------------------------------------------------------------------------


def test_errors_pickle_with_their_attributes(tmp_path: Path) -> None:
    log = write_log(tmp_path / "bad.trajectory.jsonl", v2_records(ticks=2), ["{oops"])
    with pytest.raises(acsr.MalformedLineError) as info:
        acsr.convert(log, tmp_path / "bad.rrd")
    again = pickle.loads(pickle.dumps(info.value))
    assert type(again) is acsr.MalformedLineError
    assert (again.line, again.input, again.path, str(again)) == (
        info.value.line, str(log), str(log), str(info.value))
    # Raised in a worker process, it arrives whole.
    context = multiprocessing.get_context("spawn")
    with concurrent.futures.ProcessPoolExecutor(1, mp_context=context) as pool:
        with pytest.raises(acsr.MalformedLineError) as remote:
            pool.submit(acsr.convert, str(log), str(tmp_path / "bad.rrd")).result()
        assert remote.value.line == info.value.line
        good = write_log(tmp_path / "good.trajectory.jsonl", v2_records(ticks=2))
        stats = pool.submit(acsr.convert, str(good), str(tmp_path / "good.rrd")).result()
        assert stats["ticks"] == 2
    log2 = write_log(tmp_path / "s.trajectory.jsonl", v2_records(ticks=2), ['{"type":"x"}'])
    with pytest.raises(acsr.UnknownRecordTypeError) as info2:
        acsr.convert(log2, strict=True)
    again = pickle.loads(pickle.dumps(info2.value))
    assert (again.record_type, again.line) == ("x", info2.value.line)


def test_failures_name_the_log_and_the_file_at_fault(tmp_path: Path) -> None:
    runs = tmp_path / "runs"
    log = write_log(runs / "R-1.trajectory.jsonl", v2_records(ticks=2)[:4] + v2_records(ticks=2)[4:-1])
    (runs / "R-1_result.json").write_text("{not json")
    results = acsr.convert_dir(runs, no_map=True)
    (failure,) = results
    assert not failure["ok"] and failure["error_type"] == "ConversionError"
    assert failure["input"] == str(log)
    assert failure["error_path"] == str(runs / "R-1_result.json")
    with pytest.raises(acsr.ConversionError) as info:
        acsr.convert(log, no_map=True)
    assert info.value.input == str(log) and info.value.path == str(runs / "R-1_result.json")


def test_no_partial_recording_is_left(tmp_path: Path) -> None:
    out = tmp_path / "x.rrd"
    out.mkdir()
    (out / "keep").write_text("")
    log = write_log(tmp_path / "x.trajectory.jsonl", v2_records(ticks=2))
    with pytest.raises(acsr.ConversionError):
        acsr.convert(log, out)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["x.rrd", "x.trajectory.jsonl"]


# ---------------------------------------------------------------------------
# actor_gone between written ticks
# ---------------------------------------------------------------------------


def test_actor_gone_takes_effect_at_its_own_frame(tmp_path: Path, read_rrd) -> None:
    records = v2_records(ticks=30)
    # The actor goes on frame 119, a tick the log left out (frame 119 has no
    # tick record): its box goes then, not at frame 120.
    for r in records:
        if r["type"] == "actor_gone":
            r["frame"], r["t"] = 119, 0.95
    records = [r for r in records if not (r["type"] == "tick" and r["frame"] == 119)]
    log = write_log(tmp_path / "g.trajectory.jsonl", records)
    acsr.convert(log, tmp_path / "g.rrd", no_map=True)
    df = read_rrd(tmp_path / "g.rrd", ["/world/actors", "/world/actors/events"])
    at = df.set_index("frame")
    assert len(at.loc[118, "/world/actors:Boxes3D:centers"]) == 3
    assert len(at.loc[119, "/world/actors:Boxes3D:centers"]) == 2
    assert list(at.loc[119, "/world/actors/events:TextLog:text"]) == ["gone 2 vehicle.tesla.model3"]
    events = [e for c in df["/world/actors/events:TextLog:text"] if c is not None for e in c]
    assert events.count("gone 2 vehicle.tesla.model3") == 1


@pytest.mark.parametrize("radius", [-1.0, float("inf"), float("nan")])
def test_a_draw_radius_that_is_no_distance_is_refused(
    v2_log: Path, tmp_path: Path, radius: float
) -> None:
    with pytest.raises(ValueError):
        acsr.convert(v2_log, tmp_path / "out.rrd", draw_radius_m=radius)



def test_a_draw_radius_leaves_out_what_is_far_from_the_ego(
    v2_log: Path, tmp_path: Path, rrd_columns
) -> None:
    near = tmp_path / "near.rrd"
    acsr.convert(v2_log, near, draw_radius_m=0.0, map_path=TEST_MAP)
    columns = rrd_columns(near)
    # The ego is still there; the map and the light are not, nor the other vehicle.
    assert "/world/actors:Boxes3D:centers" in columns
    assert "/world/traffic_lights:Boxes3D:centers" not in columns
    assert "/map/lanelet2/lane_boundaries:LineStrips3D:strips" not in columns


def test_crosswalks_are_filled(tmp_path: Path, read_rrd, rrd_columns) -> None:
    entity = "/map/lanelet2/crosswalks:Mesh3D"
    log = write_log(tmp_path / "c.trajectory.jsonl", v2_records(ticks=3))
    out = tmp_path / "c.rrd"
    # The fixture map has none.
    acsr.convert(log, out)
    assert f"{entity}:vertex_positions" not in rrd_columns(out)

    # 6.6 m by 3.3 m.
    crossing = """
  <node id="101" lat="0" lon="0.0002"/><node id="102" lat="0.00006" lon="0.0002"/>
  <node id="103" lat="0" lon="0.00023"/><node id="104" lat="0.00006" lon="0.00023"/>
  <way id="110"><nd ref="101"/><nd ref="102"/><tag k="type" v="virtual"/></way>
  <way id="111"><nd ref="103"/><nd ref="104"/><tag k="type" v="virtual"/></way>
  <relation id="120">
    <member type="way" ref="110" role="left"/><member type="way" ref="111" role="right"/>
    <tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/>
  </relation>
</osm>"""
    osm = tmp_path / "lanelet2_map.osm"
    osm.write_text(TEST_MAP.read_text().replace("</osm>", crossing))
    log = write_log(tmp_path / "c.trajectory.jsonl", v2_records(osm, ticks=3))
    acsr.convert(log, out)
    frame = read_rrd(out, "/map/lanelet2/crosswalks", index=None)
    corners = np.array(frame[f"{entity}:vertex_positions"][0].tolist())
    triangles = np.array(frame[f"{entity}:triangle_indices"][0].tolist())
    assert corners.shape == (4, 3) and triangles.shape == (2, 3)
    assert triangles.max() == len(corners) - 1
    # Placed by the run's offset (10, 20, 1).
    assert np.allclose(corners.min(axis=0), [22.26 - 10, -20, -1], atol=0.05)
    assert np.allclose(corners.max(axis=0), [25.60 - 10, 6.63 - 20, -1], atol=0.05)

    # Left out when far from the ego.
    acsr.convert(log, out, draw_radius_m=0.0)
    assert f"{entity}:vertex_positions" not in rrd_columns(out)


def test_a_crosswalk_that_cannot_be_filled_leaves_no_corners(tmp_path: Path, read_rrd) -> None:
    # Crosswalk 220's node 203 has no latitude; 120 is whole.
    crossings = """
  <node id="101" lat="0" lon="0.0002"/><node id="102" lat="0.00006" lon="0.0002"/>
  <node id="103" lat="0" lon="0.00023"/><node id="104" lat="0.00006" lon="0.00023"/>
  <node id="203" lat="" lon="0.00026"/>
  <way id="110"><nd ref="101"/><nd ref="102"/><tag k="type" v="virtual"/></way>
  <way id="111"><nd ref="103"/><nd ref="104"/><tag k="type" v="virtual"/></way>
  <way id="211"><nd ref="203"/><nd ref="104"/><tag k="type" v="virtual"/></way>
  <relation id="220">
    <member type="way" ref="110" role="left"/><member type="way" ref="211" role="right"/>
    <tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/>
  </relation>
  <relation id="120">
    <member type="way" ref="110" role="left"/><member type="way" ref="111" role="right"/>
    <tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/>
  </relation>
</osm>"""
    osm = tmp_path / "lanelet2_map.osm"
    osm.write_text(TEST_MAP.read_text().replace("</osm>", crossings))
    log = write_log(tmp_path / "c.trajectory.jsonl", v2_records(osm, ticks=3))
    out = tmp_path / "c.rrd"
    acsr.convert(log, out)
    frame = read_rrd(out, "/map/lanelet2/crosswalks", index=None)
    entity = "/map/lanelet2/crosswalks:Mesh3D"
    corners = np.array(frame[f"{entity}:vertex_positions"][0].tolist())
    triangles = np.array(frame[f"{entity}:triangle_indices"][0].tolist())
    assert corners.shape == (4, 3) and np.isfinite(corners).all()
    assert sorted(set(triangles.flatten().tolist())) == [0, 1, 2, 3]


@pytest.mark.parametrize("parser", ["serde_json", "simd_json"])
@pytest.mark.parametrize("held", [False, True])
@pytest.mark.parametrize("recorded", [False, True])
def test_an_invalid_condition(
    tmp_path: Path, read_rrd, parser: str, held: bool, recorded: bool
) -> None:
    """It is drawn as the others are; one that held makes the run INVALID, by
    the result's verdict or, in a log written before it had one, inferred."""
    records = v2_records(ticks=10)
    result = records.pop()
    condition = {"type": "condition", "role": "invalid", "index": 0, "label": "spawn_refused"}
    records.append({**condition, "frame": 100, "t": 0.0, "satisfied": False})
    if held:
        records.append({**condition, "frame": 109, "t": 0.45, "satisfied": True})
    result["passed"] = not held
    result["conditions"].append({"label": "invalid[0](spawn_refused)", "role": "invalid",
                                 "condition_type": "C", "satisfied": held, "message": ""})
    if recorded:
        result["verdict"] = "invalid" if held else "passed"
    log = write_log(tmp_path / "c.trajectory.jsonl", [*records, result])
    out = tmp_path / "c.rrd"
    # Strict: the schema knows the role and the verdict.
    acsr.convert(log, out, strict=True, parser=parser)

    values = [c[0] for c in cells(read_rrd(out, "/conditions/invalid/0"), "/conditions/invalid/0:Scalars:scalars")]
    assert values == [0.0] * 9 + [float(held)]
    lane = "/scenario/conditions/invalid/spawn_refused"
    states = [c[0] for c in cells(read_rrd(out, lane), f"{lane}:StateChange:state")]
    assert states == ["not_satisfied"] + ["satisfied"] * held
    style = read_rrd(out, lane, index=None)
    assert list(style[f"{lane}:StateConfiguration:labels"][0]) == ["INVALID", "not satisfied"]

    verdict = "invalid" if held else "passed"
    progress = cells(read_rrd(out, "/scenario/progress"), "/scenario/progress:StateChange:state")
    assert [c[0] for c in progress] == ["running", verdict]
    text = cells(read_rrd(out, "/result/log"), "/result/log:TextLog:text")[0][0]
    assert text.startswith(f"{verdict.upper()}: ")


def test_a_failed_run_with_an_invalid_condition_that_did_not_hold(tmp_path: Path, read_rrd) -> None:
    records = v2_records(ticks=3)
    records[-1]["passed"] = False
    records[-1]["conditions"].append({"label": "invalid[0](x)", "role": "invalid", "condition_type": "C",
                                      "satisfied": False, "message": ""})
    out = tmp_path / "c.rrd"
    acsr.convert(write_log(tmp_path / "c.trajectory.jsonl", records), out)
    text = cells(read_rrd(out, "/result/log"), "/result/log:TextLog:text")[0][0]
    assert text.startswith("FAILED: ")


def test_every_adversity_kind_is_an_event(tmp_path: Path, read_rrd) -> None:
    kinds = ["lane_change_abort", "head_on", "running_red_light", "stop_crossing", "merge"]
    records = v2_records(ticks=10)
    adversity = next(r for r in v2_records() if r["type"] == "adversity")
    result = records.pop()
    records += [{**adversity, "frame": 101 + i, "t": 0.05 * (i + 1), "kind": k} for i, k in enumerate(kinds)]
    out = tmp_path / "c.rrd"
    acsr.convert(write_log(tmp_path / "c.trajectory.jsonl", [*records, result]), out, strict=True)
    texts = [c[0] for c in cells(read_rrd(out, "/scenario/events"), "/scenario/events:TextLog:text")]
    for kind in kinds:
        assert any(kind in text for text in texts), (kind, texts)


@pytest.mark.parametrize("parser", ["serde_json", "simd_json"])
def test_null_numbers_outside_the_actor_rows_are_unknown(tmp_path: Path, read_rrd, parser: str) -> None:
    """Each place the schema allows a null: what is known is still drawn, and
    no NaN is."""
    records = v2_records(ticks=10)
    result = records.pop()
    actors = {r["id"]: r for r in records if r["type"] == "actor"}
    actors[1]["extent"][1] = None
    actors[1]["center"] = [None, None, None]
    light = next(r for r in records if r["type"] == "traffic_light")
    light["boxes"][0][6] = None  # One of its two heads.
    light["stops"].append([None, 3.0, 0.0, 0.0])
    light["stops"][0][3] = None  # A yaw, not drawn.
    ticks = [r for r in records if r["type"] == "tick"]
    ticks[2]["angular_velocity"] = {"1": [None, None, None]}
    first = next(r["frame"] for r in ticks)
    records += [
        {"type": "markers", "frame": first + 9, "t": 0.45, "actor": 1, "polylines": [
            {"points": [[0, 0, 0], [1, None, 0], [2, 0, 0]], "color": [1, 2, 3], "thickness": 0.1, "point_size": 0.2}]},
        {"type": "collision", "frame": first + 1, "t": 0.05, "phase": "start", "actors": ["a", "b"], "ids": [2, 3],
         "impulse": None, "duration": None, "ego": False},
        {"type": "walker_fallen", "frame": first + 2, "t": 0.1, "id": 3, "role": "p", "drop": None, "tilt": 80.0},
    ]
    out = tmp_path / "c.rrd"
    stats = acsr.convert(write_log(tmp_path / "c.trajectory.jsonl", [*records, result]), out, strict=True, parser=parser)
    assert stats["null_numbers"] == 4 + 3 + 1 + 2

    def static(entity: str, column: str) -> np.ndarray:
        return np.array(read_rrd(out, entity, index=None)[f"{entity}:{column}"][0].tolist())

    def rows(entity: str, column: str) -> list:
        return cells(read_rrd(out, entity), f"{entity}:{column}")

    half = np.array(rows("/world/actors", "Boxes3D:half_sizes")[0].tolist())
    centers = np.array(rows("/world/actors", "Boxes3D:centers")[0].tolist())
    assert np.isfinite(half).all() and np.isfinite(centers).all() and 0.5 in half[0]
    assert static("/world/traffic_lights", "Boxes3D:centers").shape == (1, 3)
    assert static("/world/traffic_lights/bulbs", "Points3D:positions").shape == (3, 3)
    assert len(rows("/world/traffic_lights/bulbs", "Points3D:colors")[0]) == 3
    assert static("/world/traffic_lights/stops", "Points3D:positions").shape == (1, 3)
    (strip,) = rows("/world/ego/plan", "LineStrips3D:strips")[-1]
    assert [p.tolist() for p in strip] == [[0, 0, 0], [2, 0, 0]]
    texts = " / ".join(c[0] for c in rows("/scenario/events", "TextLog:text"))
    assert "impulse unknown" in texts and "dropped unknown, tilted 80 deg" in texts


@pytest.mark.parametrize("radius", [None, 100.0])
def test_a_traffic_light_without_a_location(tmp_path: Path, read_rrd, rrd_columns, radius: float | None) -> None:
    records = v2_records(ticks=3)
    light = next(r for r in records if r["type"] == "traffic_light")
    light["location"] = [None, None, None]
    out = tmp_path / "c.rrd"
    log = write_log(tmp_path / "c.trajectory.jsonl", records)
    # Its tag is above its first head.
    acsr.convert(log, out, draw_radius_m=radius)
    entity = "/world/traffic_lights/tags"
    (tag,) = read_rrd(out, entity, index=None)[f"{entity}:Points3D:positions"][0].tolist()
    assert np.allclose(tag[:2], [30.0, -5.0]) and tag[2] > 5.0

    # With its heads unknown too, it is nowhere: no tag, but its states are told.
    light["boxes"] = [[None] * 7]
    log = write_log(tmp_path / "c.trajectory.jsonl", records)
    acsr.convert(log, out)
    columns = rrd_columns(out)
    assert not any(c.startswith((f"{entity}:", "/world/traffic_lights:")) for c in columns)
    assert "/world/traffic_lights/states:TextLog:text" in columns


def test_a_draw_radius_with_the_ego_first_at_an_unknown_place(tmp_path: Path, rrd_columns) -> None:
    records = v2_records(ticks=3)
    rows = [next(a for a in r["actors"] if a[0] == 1) for r in records if r["type"] == "tick"]
    rows[0][1:4] = [None, None, None]
    log = write_log(tmp_path / "c.trajectory.jsonl", records)
    acsr.convert(log, tmp_path / "c.rrd", draw_radius_m=1000.0)
    assert "/map/lanelet2/lane_boundaries:LineStrips3D:strips" in rrd_columns(tmp_path / "c.rrd")
