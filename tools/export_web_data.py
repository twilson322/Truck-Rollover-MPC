"""Fills docs/page.template.json and docs/README.template.md with numbers, charts and the simulation data
from the saved studies, and writes the project page's data file, its entry in the site registry and
README.md.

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


def truck_properties(p):
    """The same derived quantities as truck.model.vehicleProperties."""
    t = p.truck
    unsprung = np.atleast_1d(t.unsprungMass_kg)
    mass = t.sprungMass_kg + unsprung.sum()
    a, b = t.cgToFrontAxle_m, t.cgToRearAxle_m
    roll_centers = np.atleast_1d(t.rollCenterHeight_m)
    roll_axis = (roll_centers[0] * b + roll_centers[1] * a) / (a + b)
    return {
        "mass": mass, "a": a, "b": b, "track": t.trackWidth_m,
        "cgHeight": (t.sprungMass_kg * t.sprungCgHeight_m + unsprung.sum() * t.unsprungCgHeight_m) / mass,
        "rollAxisHeight": roll_axis, "halfLength": [a + t.frontOverhang_m, b + t.rearOverhang_m], "halfWidth": t.bodyWidth_m / 2,
        "wheelLoad": p.gravity_mps2 * (np.array([b, a]) / (a + b) * t.sprungMass_kg + unsprung) / 2,
    }


def magic_formula_error(p, wheel_load):
    """How far the linear tire force at the MPC's slip limit is from the Magic Formula's, in percent, at
    each axle's static load (truck.model.tireForce and corneringStiffness)."""
    tire = p.tire
    stiffness = np.atleast_1d(tire.loadStiffness_prad) * wheel_load * math.sin(2 * math.atan(1 / tire.loadShape))
    peak = tire.friction * wheel_load
    x = stiffness / (tire.shapeFactor * peak) * p.mpc.slipLimit_rad
    nonlinear = peak * np.sin(tire.shapeFactor * np.arctan(x - tire.curvatureFactor * (x - np.arctan(x))))
    linear = stiffness * p.mpc.slipLimit_rad
    return 100 * np.max(linear / nonlinear - 1)


def succeeded(outcome):
    return (not outcome.wheelsLifted) and bool(outcome.reachedObstacle) and (not outcome.hitObstacle) and (not outcome.leftRoad)


def driver_category(outcome):
    if outcome.wheelsLifted:
        return "lifted"
    if outcome.hitObstacle:
        return "car"
    if outcome.leftRoad:
        return "road"
    return "ok"


def preview_ranges(previews, categories):
    """Contiguous preview-time ranges for the three ways the driver fails at the study distance. The
    template describes them in this order, so any other pattern stops the export."""
    order = []
    for category in categories:
        if not order or order[-1] != category:
            order.append(category)
    if order != ["lifted", "road", "car"]:
        sys.exit(f"driver outcomes at the study distance are {order}; update the sentence in the template")
    span = lambda name: [p for p, c in zip(previews, categories) if c == name]
    return span("lifted"), span("road"), span("car")


def run_trace(run, rate, keys):
    step = run.time[1] - run.time[0]
    stride = max(1, round(1 / (rate * step)))
    return {key: rounded(np.atleast_1d(getattr(run, key))[::stride], 4) for key in keys}


def resample(run, times, key):
    values = np.interp(times, run.time, getattr(run, key))
    values[times > run.time[-1] + 1e-9] = np.nan
    return values


def test_summary():
    """Count and total time of the last runAllTests run, which writes results/tests.txt."""
    lines = [line for line in Path("results/tests.txt").read_text().splitlines() if re.search(r"\b(PASS|FAIL)\b", line)]
    failed = [line for line in lines if "FAIL" in line]
    if failed:
        sys.exit("tests failed, fix them before exporting:\n" + "\n".join(failed))
    seconds = sum(float(m.group(1)) for line in lines for m in [re.search(r"\(([\d.]+) s\)", line)] if m)
    return {"testCount": str(len(lines)), "testSeconds": f"{10 * math.ceil(seconds / 10):.0f}"}


def fill(value, numbers):
    if isinstance(value, str):
        missing = set(re.findall(r"{(\w+)}", value)) - numbers.keys()
        if missing:
            sys.exit(f"template uses numbers the exporter does not compute: {', '.join(sorted(missing))}")
        return value.format(**numbers)
    if isinstance(value, list):
        return [fill(v, numbers) for v in value]
    if isinstance(value, dict):
        return {k: fill(v, numbers) for k, v in value.items()}
    return value


def main(site_folder, registry_path):
    swerve = load("study_swerve.mat")
    threshold = load("study_threshold.mat")
    model_check = load("study_model.mat")
    p = swerve.parameters
    q = truck_properties(p)
    g = p.gravity_mps2
    speed = p.scenario.speed_mps
    previews = [round(float(v), 2) for v in np.atleast_1d(swerve.previewTime_s)]
    distances = [round(float(v), 2) for v in np.atleast_1d(swerve.distance_m)]
    study_distance = float(p.scenario.obstacleDistance_m)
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
        sys.exit(f"the driver succeeds at {driver_closest} m with previews {best_previews}; the text names one")
    best_preview = best_previews[0]
    near = distances[distances.index(mpc_closest) - 1]
    near_outcome = mpc_at[distances.index(near)]
    if near_outcome.wheelsLifted or near_outcome.obstacleGap_m < 0 or near_outcome.leftEdgeExcess_m <= 0:
        sys.exit(f"at {near} m the MPC does not just leave the road; update the sentence in the template")
    if mpc_closest != study_distance:
        sys.exit("the text assumes the MPC's closest success is the study distance")

    categories = [driver_category(outcome) for outcome in np.atleast_1d(swerve.driver)]
    lifted, road_only, car = preview_ranges(previews, categories)
    mpc = swerve.mpc
    runs = list(np.atleast_1d(swerve.driverRuns))
    fast_preview, slow_preview = 1.0, best_preview
    fast_run = runs[previews.index(fast_preview)]
    slow_run = runs[previews.index(slow_preview)]
    if not fast_run.wheelsLifted or categories[previews.index(slow_preview)] != "car":
        sys.exit("the two example drivers no longer lift and hit the car; update the template")

    slack = np.atleast_1d(swerve.slack)
    iterations = np.atleast_1d(swerve.iterations)
    horizon = int(p.mpc.horizonSteps)
    ltr_error = np.atleast_1d(swerve.ltrError)
    relative = np.atleast_2d(model_check.relativeError)
    relaxation_lengths = np.atleast_1d(model_check.relaxationLength_m)
    roll_stiffness = np.sum(np.atleast_1d(p.truck.rollStiffness_Nmprad))
    roll_centers = np.atleast_1d(p.truck.rollCenterHeight_m)
    numbers = {
        "speedKmh": f"{speed * 3.6:.0f}", "stepMs": f"{1000 * p.sim.step_s:.0f}", "rollScale": str(ROLL_SCALE),
        "durationS": f"{p.scenario.duration_s:.0f}",
        "mpcClosest": f"{mpc_closest:.0f}", "driverClosest": f"{driver_closest:.0f}", "driverBestPreview": fixed(best_preview, 1),
        "extraDistance": f"{driver_closest - mpc_closest:.0f}", "extraTime": fixed((driver_closest - mpc_closest) / speed, 1),
        "mpcFailNear": f"{near:.0f}", "mpcFailNearRoad": fixed(near_outcome.leftEdgeExcess_m, 2),
        "studyDistance": f"{study_distance:.0f}",
        "mpcPeakLtr": fixed(mpc.peakLtr, 2), "mpcClearance": fixed(mpc.obstacleGap_m, 2),
        "mpcInside": fixed(-max(mpc.leftEdgeExcess_m, mpc.rightEdgeExcess_m), 2), "mpcInsideLeft": fixed(-mpc.leftEdgeExcess_m, 2), "mpcPeakG": fixed(mpc.peakLateralAcceleration_g, 2),
        "ltrLimit": fixed(p.mpc.ltrLimit, 1), "edgeMargin": fixed(p.road.edgeMargin_m, 1), "clearanceTarget": fixed(p.scenario.clearance_m, 1),
        "slipLimitDeg": fixed(math.degrees(p.mpc.slipLimit_rad), 1), "slipModelError": f"{magic_formula_error(p, q['wheelLoad']):.0f}",
        "mpcPeriodMs": f"{1000 / p.mpc.rate_Hz:.0f}", "horizonS": fixed(horizon / p.mpc.rate_Hz, 1),
        "previewMin": fixed(previews[0], 1), "previewMax": fixed(previews[-1], 1), "previewStep": fixed(previews[1] - previews[0], 1),
        "previewCount": str(len(previews)), "distanceMin": f"{distances[0]:.0f}", "distanceMax": f"{distances[-1]:.0f}",
        "distanceCount": str(len(distances)),
        "liftedUpTo": fixed(lifted[-1], 1), "noLiftFrom": fixed(road_only[0], 1), "roadOnlyTo": fixed(road_only[-1], 1), "carFrom": fixed(car[0], 1),
        "fastPreview": fixed(fast_preview, 1), "slowPreview": fixed(slow_preview, 1), "fastLiftTime": fixed(fast_run.liftTime_s, 1),
        "threshold": fixed(threshold.measured_g, 3), "firstLiftG": fixed(threshold.firstAxleLift_g, 3),
        "rigidEstimate": fixed(threshold.rigidEstimate_g, 3), "compliantEstimate": fixed(threshold.compliantEstimate_g, 3),
        "rollGradientDeg": fixed(math.degrees(threshold.rollGradient_radpg), 1), "rollAtLiftDeg": fixed(math.degrees(threshold.rollAtLift_rad), 1),
        "estimateDifference": fixed(100 * abs(threshold.compliantEstimate_g - threshold.measured_g) / threshold.measured_g, 1),
        "thresholdSpeedKmh": f"{p.threshold.speed_mps * 3.6:.0f}", "thresholdRateDeg": fixed(math.degrees(p.threshold.steerRate_radps), 1),
        "cgHeight": fixed(q["cgHeight"], 1), "track": fixed(q["track"], 1), "friction": fixed(p.tire.friction, 1),
        "massT": f"{q['mass'] / 1000:.0f}", "sprungMassT": f"{p.truck.sprungMass_kg / 1000:.0f}", "sprungCgHeight": fixed(p.truck.sprungCgHeight_m, 1),
        "rollCenterFront": fixed(roll_centers[0], 1), "rollCenterRear": fixed(roll_centers[1], 1),
        "relaxation": fixed(p.tire.relaxationLength_m, 1), "relaxationShort": fixed(relaxation_lengths[1], 1),
        "steerLag": fixed(p.steer.lag_s, 2), "steerRateDeg": f"{math.degrees(p.steer.maxRate_radps):.0f}",
        "rollStiffness": f"{roll_stiffness * math.pi / 180 / 1000:.1f}",
        "ltrRms": fixed(np.sqrt(np.mean(ltr_error ** 2)), 3), "ltrMax": fixed(np.max(np.abs(ltr_error)), 3),
        "pulseErrorDefault": f"{100 * relative[0, 2]:.0f}", "pulseErrorShort": fixed(100 * relative[1, 2], 1),
        "maxIterations": f"{int(iterations.max())}", "medianIterations": f"{float(np.median(iterations)):.0f}",
        "qpVariables": str(horizon + 4), "qpRows": f"{16 * horizon + 4:,}", "siteUrl": SITE_URL,
    }
    if not np.all(np.atleast_1d(swerve.converged)) or np.max(np.abs(slack)) > 1e-6:
        sys.exit("a solve did not converge or used slack in the study swerve; update the solver result's text")
    numbers.update(test_summary())

    # Charts.
    time_grid = np.arange(0, p.scenario.duration_s + 1e-9, 0.05)
    names = {"mpc": "MPC", "fast": f"Preview driver, {fast_preview:.1f} s", "slow": f"Preview driver, {slow_preview:.1f} s"}
    examples = [("mpc", swerve.mpcRun), ("fast", fast_run), ("slow", slow_run)]
    scene = {"rightEdge": -p.road.laneWidth_m / 2, "leftEdge": 1.5 * p.road.laneWidth_m, "laneCenter": p.road.laneWidth_m,
             "obstacleStart": q["halfLength"][0] + study_distance, "obstacleLength": p.scenario.obstacleLength_m,
             "obstacleWidth": p.scenario.obstacleWidth_m}
    threshold_run = threshold.run
    lateral_g = np.abs(threshold_run.lateralAcceleration) / g
    keep = np.unique(np.round(np.linspace(0, len(lateral_g) - 1, 240)).astype(int))
    axle_ltr = np.atleast_2d(threshold_run.axleLtr)
    charts = {
        "distanceGrid": {"type": "grid", "distances": distances, "previews": previews, "driver": driver_wins.tolist(), "mpc": mpc_wins,
                         "mpcDetail": [{"peakLtr": round(float(m.peakLtr), 2), "clearance": round(float(m.obstacleGap_m), 2),
                                        "roadExcess": round(float(m.leftEdgeExcess_m), 2)} for m in mpc_at]},
        "previewOutcomes": {"type": "outcomes", "previews": previews, "categories": categories,
                            "peakLtr": rounded([o.peakLtr for o in np.atleast_1d(swerve.driver)], 2),
                            "clearance": rounded([o.obstacleGap_m if math.isfinite(o.obstacleGap_m) else np.nan for o in np.atleast_1d(swerve.driver)], 2),
                            "roadExcess": rounded([o.leftEdgeExcess_m for o in np.atleast_1d(swerve.driver)], 2),
                            "mpcPeakLtr": round(float(mpc.peakLtr), 2), "ltrLimit": float(p.mpc.ltrLimit)},
        "paths": {"type": "paths", "scene": scene, "halfWidth": q["halfWidth"], "halfLength": q["halfLength"],
                  "runs": [{"name": names[key], "X": rounded(resample(run, time_grid, "X"), 2), "Y": rounded(resample(run, time_grid, "Y"), 3),
                            "heading": rounded(resample(run, time_grid, "heading"), 4)} for key, run in examples]},
        "ltrTime": {"type": "line", "x": rounded(time_grid, 2), "xLabel": "Time, s", "yLabel": "Load transfer ratio", "digits": 2,
                    "series": [{"name": names[key], "y": rounded(resample(run, time_grid, "ltr"), 3)} for key, run in examples],
                    "references": [{"y": 1, "label": "Wheels lift"}, {"y": float(p.mpc.ltrLimit), "label": "MPC limit"},
                                   {"y": -float(p.mpc.ltrLimit), "label": "MPC limit"}, {"y": -1, "label": "Wheels lift"}],
                    "yRange": [-1, 1], "yTicks": [-1, -0.5, 0, 0.5, 1], "height": 280},
        "threshold": {"type": "line", "x": rounded(lateral_g[keep], 4), "xLabel": "Sideways acceleration, g", "yLabel": "Load transfer ratio",
                      # An axle's LTR stops at 1 once its inner wheel has lifted.
                      "series": [{"name": "Whole truck", "y": rounded(np.abs(threshold_run.ltr[keep]), 3)},
                                 {"name": "Front axle", "y": rounded(np.minimum(np.abs(axle_ltr[keep, 0]), 1), 3)},
                                 {"name": "Rear axle", "y": rounded(np.minimum(np.abs(axle_ltr[keep, 1]), 1), 3)}],
                      "events": [{"x": round(float(threshold.rigidEstimate_g), 3), "label": "Rigid estimate"}],
                      "references": [{"y": 1, "label": "Wheels lift"}],
                      "yRange": [0, 1.1], "yTicks": [0, 0.25, 0.5, 0.75, 1], "xDomain": [0, 0.6], "digits": 2, "xDigits": 3, "height": 280},
        "modelLtr": {"type": "line", "x": rounded(swerve.mpcRun.time[::5], 2), "xLabel": "Time, s", "yLabel": "Load transfer ratio",
                     "series": [{"name": "Truck", "y": rounded(swerve.mpcRun.ltr[::5], 3)}, {"name": "MPC's model", "y": rounded(np.atleast_1d(swerve.modelLtr)[::5], 3)}],
                     "digits": 3, "height": 260},
        "solver": {"type": "table", "columns": ["Measure", "Value"],
                   "rows": [["Solves in the swerve", f"{len(iterations)}"], ["Variables per solve", numbers["qpVariables"]],
                            ["Inequality constraints per solve, at least", numbers["qpRows"]],
                            ["Iterations, median", numbers["medianIterations"]], ["Iterations, most", numbers["maxIterations"]],
                            ["Solves that converged", f"{int(np.sum(np.atleast_1d(swerve.converged)))} of {len(iterations)}"],
                            ["Largest slack used", f"{np.max(np.abs(slack)):.0e}"]]},
    }

    combination_values, combination_charts, brake_view = combination_numbers(load)
    numbers.update(combination_values)
    charts.update(combination_charts)
    template = json.loads(Path("docs/page.template.json").read_text())
    for result in template["results"]:
        result["chart"] = charts[result["chart"].lstrip("@")]
    content = fill(template, numbers)

    # The simulation: the parameters the browser model needs, the MPC's run at every distance for the
    # replay and the hologram, and two driver runs the browser model is checked against.
    keys = ["X", "Y", "heading", "roll", "steer", "ltr", "lateralAcceleration"]
    mpc_runs = []
    for distance, run, outcome in zip(distances, np.atleast_1d(swerve.mpcRunAtDistance), mpc_at):
        trace = run_trace(run, 50, keys)
        trace.update({"distance": distance, "step": 0.02, "succeeds": bool(outcome.succeeds), "peakLtr": round(float(outcome.peakLtr), 3),
                      "clearance": round(float(outcome.obstacleGap_m), 3), "roadExcess": round(float(outcome.leftEdgeExcess_m), 3)})
        mpc_runs.append(trace)
    check = []
    for preview, run in ((fast_preview, fast_run), (slow_preview, slow_run)):
        stride = round(0.1 / (run.time[1] - run.time[0]))
        check.append({"preview": preview, "time": rounded(run.time[::stride], 3), "Y": rounded(run.Y[::stride], 6), "ltr": rounded(run.ltr[::stride], 6)})
    parameters = plain(p)
    data = {
        "braking": brake_view,
        "content": content,
        "parameters": {key: parameters[key] for key in ("gravity_mps2", "truck", "tire", "steer", "sim", "road", "scenario", "driver", "mpc")},
        "rollScale": ROLL_SCALE,
        "mpcRuns": mpc_runs,
        "driverWins": {"distances": distances, "previews": previews, "wins": driver_wins.tolist()},
        "check": check,
    }
    target = Path(site_folder) / "data" / "truck.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False) + "\n")

    registry = json.loads(Path(registry_path).read_text())
    entry = next(project for project in registry["projects"] if project["slug"] == SLUG)
    entry.update({"summary": content["summary"], "coverAlt": content["coverAlt"], "tools": ["MATLAB"]})
    Path(registry_path).write_text(json.dumps(registry, indent=2, ensure_ascii=False) + "\n")

    Path("README.md").write_text(fill(Path("docs/README.template.md").read_text(), numbers))
    print(f"wrote {target} ({target.stat().st_size // 1024} KB) and README.md, and updated {SLUG} in {registry_path}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
