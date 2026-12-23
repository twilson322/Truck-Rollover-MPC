"""Fills docs/page.template.json and docs/README.template.md with numbers, charts and the simulation
data from the saved studies, and writes the project page's data file, its entry in the site
registry and README.md.

Run from the repository root after the studies and tests:
    python3 tools/export_web_data.py <site project folder> <site registry projects.json>
Every number on the page and in the README comes from results/. The script stops if a study's outcome no
longer matches a sentence the template states, so the text cannot drift from the data.
"""

import json
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import scipy.io as sio
from combination_results import combination_numbers

SLUG = "truck-rollover-limit"
SITE_URL = f"https://whoistristanwilson.com/{SLUG}/"
ROLL_SCALE = 3


def load(name):
    return sio.loadmat(Path("results") / name, squeeze_me=True, struct_as_record=False)["study"]


def plain(value):
    """MATLAB struct or array from scipy as JSON-ready Python."""
    if hasattr(value, "_fieldnames"):
        return {field: plain(getattr(value, field)) for field in value._fieldnames}
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def rounded(values, digits):
    return [None if not math.isfinite(v) else round(float(v), digits) for v in np.ravel(values)]


def fixed(value, digits):
    return f"{value:.{digits}f}"


def truck_properties(settings):
    """The same derived quantities as truck.model.vehicleProperties."""
    t = settings.truck
    unsprung = np.atleast_1d(t.unsprungMass_kg)
    mass = t.sprungMass_kg + unsprung.sum()
    a, b = (t.cgToFrontAxle_m, t.cgToRearAxle_m)
    roll_centers = np.atleast_1d(t.rollCenterHeight_m)
    roll_axis = (roll_centers[0] * b + roll_centers[1] * a) / (a + b)
    return {
        "mass": mass,
        "a": a,
        "b": b,
        "track": t.trackWidth_m,
        "cgHeight": (t.sprungMass_kg * t.sprungCgHeight_m + unsprung.sum() * t.unsprungCgHeight_m)
        / mass,
        "rollAxisHeight": roll_axis,
        "halfLength": [a + t.frontOverhang_m, b + t.rearOverhang_m],
        "halfWidth": t.bodyWidth_m / 2,
        "wheelLoad": settings.gravity_mps2
        * (np.array([b, a]) / (a + b) * t.sprungMass_kg + unsprung)
        / 2,
    }


def magic_formula_error(settings, wheel_load):
    """How far the linear tire force at the MPC's slip limit is from the Magic Formula's, in
    percent, at each axle's static load (truck.model.tireForce and corneringStiffness).
    """
    tire = settings.tire
    stiffness = (
        np.atleast_1d(tire.loadStiffness_prad)
        * wheel_load
        * math.sin(2 * math.atan(1 / tire.loadShape))
    )
    peak = tire.friction * wheel_load
    x = stiffness / (tire.shapeFactor * peak) * settings.mpc.slipLimit_rad
    nonlinear = peak * np.sin(
        tire.shapeFactor * np.arctan(x - tire.curvatureFactor * (x - np.arctan(x)))
    )
    linear = stiffness * settings.mpc.slipLimit_rad
    return 100 * np.max(linear / nonlinear - 1)


def succeeded(outcome):
    return (
        not outcome.wheelsLifted
        and bool(outcome.reachedObstacle)
        and (not outcome.hitObstacle)
        and (not outcome.leftRoad)
    )


def driver_category(outcome):
    if outcome.wheelsLifted:
        return "lifted"
    if outcome.hitObstacle:
        return "car"
    if outcome.leftRoad:
        return "road"
    return "ok"


def span(categories, previews, name):
    return [settings for settings, c in zip(previews, categories) if c == name]


def preview_ranges(previews, categories):
    """Contiguous preview-time ranges for the three ways the driver fails at the study distance. The
    template describes them in this order, so any other pattern stops the export."""
    order = []
    for category in categories:
        if not order or order[-1] != category:
            order.append(category)
    if order != ["lifted", "road", "car"]:
        sys.exit(
            f"driver outcomes at the study distance are {order}; update the sentence in the template"
        )
    return (
        span(categories, previews, "lifted"),
        span(categories, previews, "road"),
        span(categories, previews, "car"),
    )


def run_trace(run, rate, keys):
    step = run.time[1] - run.time[0]
    stride = max(1, round(1 / (rate * step)))
    return {key: rounded(np.atleast_1d(getattr(run, key))[::stride], 4) for key in keys}


def resample(run, times, key):
    values = np.interp(times, run.time, getattr(run, key))
    values[times > run.time[-1] + 1e-09] = np.nan
    return values


def test_summary():
    """Count and total time of the last runAllTests run, which writes results/tests.txt."""
    lines = [
        line
        for line in Path("results/tests.txt").read_text().splitlines()
        if re.search("\\b(PASS|FAIL)\\b", line)
    ]
    failed = [line for line in lines if "FAIL" in line]
    if failed:
        sys.exit("tests failed, fix them before exporting:\n" + "\n".join(failed))
    seconds = sum(
        float(m.group(1)) for line in lines for m in [re.search("\\(([\\d.]+) s\\)", line)] if m
    )
    return {"testCount": str(len(lines)), "testSeconds": f"{10 * math.ceil(seconds / 10):.0f}"}


def fill(value, numbers):
    if isinstance(value, str):
        missing = set(re.findall("{(\\w+)}", value)) - numbers.keys()
        if missing:
            sys.exit(
                f"template uses numbers the exporter does not compute: {', '.join(sorted(missing))}"
            )
        return value.format(**numbers)
    if isinstance(value, list):
        return [fill(v, numbers) for v in value]
    if isinstance(value, dict):
        return {k: fill(v, numbers) for k, v in value.items()}
    return value


def load_results():
    swerve = load("study_swerve.mat")
    threshold = load("study_threshold.mat")
    settings = swerve.parameters
    q = truck_properties(settings)
    previews = [round(float(v), 2) for v in np.atleast_1d(swerve.previewTime_s)]
    distances = [round(float(v), 2) for v in np.atleast_1d(swerve.distance_m)]
    study_distance = float(settings.scenario.obstacleDistance_m)
    driver_wins = np.atleast_2d(swerve.driverSucceeds).astype(bool)
    mpc_at = list(np.atleast_1d(swerve.mpcAtDistance))
    mpc_wins = [bool(m.succeeds) for m in mpc_at]

    # The closest distance from which a controller succeeds at every farther distance too.
    def closest(wins):
        result = None
        for distance, win in sorted(zip(distances, wins), reverse=True):
            if not win:
                break
            result = distance
        return result

    mpc_closest = closest(mpc_wins)
    driver_closest = closest(driver_wins.any(axis=1))
    if mpc_closest is None or driver_closest is None:
        sys.exit("a controller never succeeds; the figures need rewriting")
    driver_row = distances.index(driver_closest)
    best_previews = [previews[k] for k in np.flatnonzero(driver_wins[driver_row])]
    if len(best_previews) != 1:
        sys.exit(
            f"the driver succeeds at {driver_closest} m with previews {best_previews}; the text names one"
        )
    best_preview = best_previews[0]
    near = distances[distances.index(mpc_closest) - 1]
    near_outcome = mpc_at[distances.index(near)]
    if (
        near_outcome.wheelsLifted
        or near_outcome.obstacleGap_m < 0
        or near_outcome.leftEdgeExcess_m <= 0
    ):
        sys.exit(
            f"at {near} m the MPC does not just leave the road; update the sentence in the template"
        )
    if mpc_closest != study_distance:
        sys.exit("the text assumes the MPC's closest success is the study distance")
    categories = [driver_category(outcome) for outcome in np.atleast_1d(swerve.driver)]
    lifted, road_only, car = preview_ranges(previews, categories)
    runs = list(np.atleast_1d(swerve.driverRuns))
    fast_preview = 1.0
    slow_preview = best_preview
    fast_run = runs[previews.index(fast_preview)]
    slow_run = runs[previews.index(slow_preview)]
    if not fast_run.wheelsLifted or categories[previews.index(slow_preview)] != "car":
        sys.exit("the two example drivers no longer lift and hit the car; update the template")
    slack = np.atleast_1d(swerve.slack)
    return SimpleNamespace(
        swerve=swerve,
        threshold=threshold,
        settings=settings,
        q=q,
        previews=previews,
        distances=distances,
        study_distance=study_distance,
        driver_wins=driver_wins,
        mpc_at=mpc_at,
        mpc_wins=mpc_wins,
        mpc_closest=mpc_closest,
        driver_closest=driver_closest,
        best_preview=best_preview,
        fast_preview=fast_preview,
        slow_preview=slow_preview,
        fast_run=fast_run,
        slow_run=slow_run,
        slack=slack,
    )


def distance_grid_chart(results):
    return {
        "type": "grid",
        "distances": results.distances,
        "previews": results.previews,
        "driver": results.driver_wins.tolist(),
        "mpc": results.mpc_wins,
        "mpcDetail": [
            {
                "peakLtr": round(float(m.peakLtr), 2),
                "clearance": round(float(m.obstacleGap_m), 2),
                "roadExcess": round(float(m.leftEdgeExcess_m), 2),
            }
            for m in results.mpc_at
        ],
    }


def paths_chart(results, time_grid, names, examples):
    scene = {
        "rightEdge": -results.settings.road.laneWidth_m / 2,
        "leftEdge": 1.5 * results.settings.road.laneWidth_m,
        "laneCenter": results.settings.road.laneWidth_m,
        "obstacleStart": results.q["halfLength"][0] + results.study_distance,
        "obstacleLength": results.settings.scenario.obstacleLength_m,
        "obstacleWidth": results.settings.scenario.obstacleWidth_m,
    }
    return {
        "type": "paths",
        "scene": scene,
        "halfWidth": results.q["halfWidth"],
        "halfLength": results.q["halfLength"],
        "runs": [
            {
                "name": names[key],
                "X": rounded(resample(run, time_grid, "X"), 2),
                "Y": rounded(resample(run, time_grid, "Y"), 3),
                "heading": rounded(resample(run, time_grid, "heading"), 4),
            }
            for key, run in examples
        ],
    }


def ltr_time_chart(results, time_grid, names, examples):
    return {
        "type": "line",
        "x": rounded(time_grid, 2),
        "xLabel": "Time, s",
        "yLabel": "Weight moved to one side",
        "digits": 2,
        "series": [
            {"name": names[key], "y": rounded(resample(run, time_grid, "ltr"), 3)}
            for key, run in examples
        ],
        "references": [
            {"y": 1, "label": "Wheels lift"},
            {"y": float(results.settings.mpc.ltrLimit), "label": "Controller limit"},
            {"y": -float(results.settings.mpc.ltrLimit), "label": "Controller limit"},
            {"y": -1, "label": "Wheels lift"},
        ],
        "yRange": [-1, 1],
        "yTicks": [-1, -0.5, 0, 0.5, 1],
        "height": 280,
    }


def numbers_for_text(results):
    speed = results.settings.scenario.speed_mps
    mpc = results.swerve.mpc
    iterations = np.atleast_1d(results.swerve.iterations)
    horizon = int(results.settings.mpc.horizonSteps)
    ltr_error = np.atleast_1d(results.swerve.ltrError)
    roll_centers = np.atleast_1d(results.settings.truck.rollCenterHeight_m)
    return {
        "speedKmh": f"{speed * 3.6:.0f}",
        "rollScale": str(ROLL_SCALE),
        "mpcClosest": f"{results.mpc_closest:.0f}",
        "driverClosest": f"{results.driver_closest:.0f}",
        "driverBestPreview": fixed(results.best_preview, 1),
        "extraDistance": f"{results.driver_closest - results.mpc_closest:.0f}",
        "extraTime": fixed((results.driver_closest - results.mpc_closest) / speed, 1),
        "studyDistance": f"{results.study_distance:.0f}",
        "mpcPeakLtr": fixed(mpc.peakLtr, 2),
        "mpcClearance": fixed(mpc.obstacleGap_m, 2),
        "mpcInside": fixed(-max(mpc.leftEdgeExcess_m, mpc.rightEdgeExcess_m), 2),
        "mpcInsideLeft": fixed(-mpc.leftEdgeExcess_m, 2),
        "ltrLimit": fixed(results.settings.mpc.ltrLimit, 1),
        "mpcPeriodMs": f"{1000 / results.settings.mpc.rate_Hz:.0f}",
        "horizonS": fixed(horizon / results.settings.mpc.rate_Hz, 1),
        "previewMin": fixed(results.previews[0], 1),
        "previewMax": fixed(results.previews[-1], 1),
        "previewCount": str(len(results.previews)),
        "distanceCount": str(len(results.distances)),
        "threshold": fixed(results.threshold.measured_g, 3),
        "firstLiftG": fixed(results.threshold.firstAxleLift_g, 3),
        "rigidEstimate": fixed(results.threshold.rigidEstimate_g, 3),
        "compliantEstimate": fixed(results.threshold.compliantEstimate_g, 3),
        "rollGradientDeg": fixed(math.degrees(results.threshold.rollGradient_radpg), 1),
        "cgHeight": fixed(results.q["cgHeight"], 1),
        "track": fixed(results.q["track"], 1),
        "massT": f"{results.q['mass'] / 1000:.0f}",
        "sprungMassT": f"{results.settings.truck.sprungMass_kg / 1000:.0f}",
        "sprungCgHeight": fixed(results.settings.truck.sprungCgHeight_m, 1),
        "rollCenterFront": fixed(roll_centers[0], 1),
        "rollCenterRear": fixed(roll_centers[1], 1),
        "relaxation": fixed(results.settings.tire.relaxationLength_m, 1),
        "steerLag": fixed(results.settings.steer.lag_s, 2),
        "steerRateDeg": f"{math.degrees(results.settings.steer.maxRate_radps):.0f}",
        "ltrRms": fixed(np.sqrt(np.mean(ltr_error**2)), 3),
        "ltrMax": fixed(np.max(np.abs(ltr_error)), 3),
        "maxIterations": f"{int(iterations.max())}",
        "qpVariables": str(horizon + 4),
        "qpRows": f"{16 * horizon + 4:,}",
        "siteUrl": SITE_URL,
    }


def write_page(site_folder, registry_path, data, numbers):
    content = data["content"]
    target = Path(site_folder) / "data" / "truck.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False) + "\n")
    registry = json.loads(Path(registry_path).read_text())
    entry = next(project for project in registry["projects"] if project["slug"] == SLUG)
    entry.update(
        {"summary": content["summary"], "coverAlt": content["coverAlt"], "tools": ["MATLAB"]}
    )
    Path(registry_path).write_text(json.dumps(registry, indent=2, ensure_ascii=False) + "\n")
    Path("README.md").write_text(fill(Path("docs/README.template.md").read_text(), numbers))
    print(
        f"wrote {target} ({target.stat().st_size // 1024} KB) and README.md, and updated {SLUG} in {registry_path}"
    )


def page_data(results, numbers, brake_view, template, mpc_runs, check):
    content = fill(template, numbers)
    parameters = plain(results.settings)
    return {
        "braking": brake_view,
        "content": content,
        "parameters": {
            key: parameters[key]
            for key in (
                "gravity_mps2",
                "truck",
                "tire",
                "steer",
                "sim",
                "road",
                "scenario",
                "driver",
                "mpc",
            )
        },
        "rollScale": ROLL_SCALE,
        "mpcRuns": mpc_runs,
        "driverWins": {
            "distances": results.distances,
            "previews": results.previews,
            "wins": results.driver_wins.tolist(),
        },
        "check": check,
    }


def main(site_folder, registry_path):
    results = load_results()
    numbers = numbers_for_text(results)
    if not np.all(np.atleast_1d(results.swerve.converged)) or np.max(np.abs(results.slack)) > 1e-06:
        sys.exit(
            "a solve did not converge or used slack in the study swerve; update the solver result's text"
        )
    numbers.update(test_summary())
    time_grid = np.arange(0, results.settings.scenario.duration_s + 1e-09, 0.05)
    names = {
        "mpc": "Controller",
        "fast": f"Human driver, looks ahead {results.fast_preview:.1f} s",
        "slow": f"Human driver, looks ahead {results.slow_preview:.1f} s",
    }
    examples = [
        ("mpc", results.swerve.mpcRun),
        ("fast", results.fast_run),
        ("slow", results.slow_run),
    ]
    charts = {
        "distanceGrid": distance_grid_chart(results),
        "paths": paths_chart(results, time_grid, names, examples),
        "ltrTime": ltr_time_chart(results, time_grid, names, examples),
    }
    combination_values, combination_charts, brake_view = combination_numbers(load)
    numbers.update(combination_values)
    charts.update(combination_charts)
    template = json.loads(Path("docs/page.template.json").read_text())
    for result in template["results"]:
        result["chart"] = charts[result["chart"].lstrip("@")]
    keys = ["X", "Y", "heading", "roll", "steer", "ltr", "lateralAcceleration"]
    mpc_runs = []
    for distance, run, outcome in zip(
        results.distances, np.atleast_1d(results.swerve.mpcRunAtDistance), results.mpc_at
    ):
        trace = run_trace(run, 50, keys)
        trace.update(
            {
                "distance": distance,
                "step": 0.02,
                "succeeds": bool(outcome.succeeds),
                "peakLtr": round(float(outcome.peakLtr), 3),
                "clearance": round(float(outcome.obstacleGap_m), 3),
                "roadExcess": round(float(outcome.leftEdgeExcess_m), 3),
            }
        )
        mpc_runs.append(trace)
    check = []
    for preview, run in (
        (results.fast_preview, results.fast_run),
        (results.slow_preview, results.slow_run),
    ):
        stride = round(0.1 / (run.time[1] - run.time[0]))
        check.append(
            {
                "preview": preview,
                "time": rounded(run.time[::stride], 3),
                "Y": rounded(run.Y[::stride], 6),
                "ltr": rounded(run.ltr[::stride], 6),
            }
        )
    data = page_data(results, numbers, brake_view, template, mpc_runs, check)
    write_page(site_folder, registry_path, data, numbers)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
