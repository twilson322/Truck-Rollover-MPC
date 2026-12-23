"""Numbers, charts and the braking view for the tractor and semitrailer (Parts 2 and 3) of the truck page."""
import math
import sys

import numpy as np

SHOWN = {"dry": 0, "wet": 1}


def rounded(values, digits):
    return [None if not math.isfinite(v) else round(float(v), digits) for v in np.ravel(values)]


def closest_from(distances, wins):
    """The closest distance from which every farther one succeeds too."""
    result = None
    for distance, win in sorted(zip(distances, wins), reverse=True):
        if not win:
            break
        result = distance
    return result


def combination_numbers(load):
    braking, swerve, amplification, tanker, height, wind = (load(f"study_{name}.mat") for name in ("braking", "combinationSwerve", "amplification", "tanker", "loadHeight", "crosswind"))
    p = braking.parameters
    c = p.combination
    curve, straight = braking.curve, braking.straight
    if not curve[0, 1].jackknifed or curve[0, 0].peakArticulation_deg > 5 or straight[1, 0].distance_m >= straight[1, 1].distance_m:
        sys.exit("the ABS comparison changed; update the text")
    distances = [float(d) for d in np.atleast_1d(swerve.distances_m)]
    mpc_wins = [bool(m.succeeded) for m in swerve.mpc]
    driver_wins = np.array([[bool(d.succeeded) for d in row] for row in swerve.driver])
    mpc_closest = closest_from(distances, mpc_wins)
    driver_closest = closest_from(distances, driver_wins.any(axis=1))
    ltr = np.asarray(height.peakLtr)
    truth = np.asarray(height.trueHeight_m)
    tallest = int(np.argmax(truth))
    limit = p.mpc.ltrLimit
    if ltr[tallest, 0] <= limit or ltr[tallest, 1] >= limit:
        sys.exit("the load-height comparison no longer crosses the limit; update the text")
    fill = np.asarray(tanker.fill)
    steps = np.asarray(tanker.stepLimit_g)
    peaks = np.array([[r.peakLtr for r in row] for row in tanker.swerve])
    half = int(np.argmin(np.abs(fill - 0.5)))
    wind_speeds = np.asarray(wind.windSpeed_mps)
    ok = np.asarray(wind.succeeded, dtype=bool)
    lifted = np.asarray(wind.peakLtr)
    trailers = list(wind.trailers)
    highest_ok = [int(wind_speeds[np.flatnonzero(ok[:, t])[-1]]) for t in range(2)]
    speeds = 3.6 * np.asarray(amplification.speeds_mps)
    mass = (np.sum(c.sprungMass_kg) + np.sum(c.unsprungMass_kg)) / 1000
    numbers = {
        "comboTonnes": f"{mass:.0f}", "comboLength": f"{c.steerAxle_m + c.frontOverhang_m + c.hitch_m + c.trailerRear_m:.0f}",
        "curveG": f"{p.braking.curveAcceleration_g[0]:g}", "wetCurveG": f"{p.braking.curveAcceleration_g[1]:g}", "wetFriction": f"{p.braking.wetFriction:g}", "dryFriction": f"{p.tire.friction:g}",
        "foldTime": f"{curve[0, 1].time_s:.1f}", "absFold": f"{curve[0, 0].peakArticulation_deg:.1f}", "steadyFold": f"{curve[0, 0].steadyArticulation_deg:.1f}", "wetFold": f"{curve[1, 1].peakArticulation_deg:.0f}", "wetAbsFold": f"{curve[1, 0].peakArticulation_deg:.1f}",
        "jackknifeDeg": f"{math.degrees(c.jackknifeAngle_rad):.0f}", "dryAbs": f"{straight[0, 0].distance_m:.0f}", "dryLocked": f"{straight[0, 1].distance_m:.0f}", "wetAbs": f"{straight[1, 0].distance_m:.0f}", "wetLocked": f"{straight[1, 1].distance_m:.0f}",
        "comboMpc": f"{mpc_closest:.0f}" if mpc_closest else "none", "comboDriver": f"{driver_closest:.0f}" if driver_closest else "none", "comboFarthest": f"{max(distances):.0f}",
        "comboPeakLtr": f"{swerve.mpc[distances.index(mpc_closest)].peakLtr:.2f}", "comboPreviews": str(driver_wins.shape[1]),
        "amplification": f"{amplification.ratio:.2f}", "amplificationSlow": f"{amplification.ratioByPeriod[-1]:.2f}", "amplificationSlowPeriod": f"{amplification.periods_s[-1]:g}",
        "heightBelieved": f"{p.loadHeight.believed_m:g}", "heightTallest": f"{truth[tallest]:g}", "heightNominalLtr": f"{ltr[tallest, 0]:.2f}", "heightEstimateLtr": f"{ltr[tallest, 1]:.2f}",
        "heightError": f"{100 * np.max(np.abs(np.asarray(height.estimate_m) - truth)):.0f}", "wanderSeconds": f"{p.loadHeight.wanderDuration_s:.0f}", "ltrLimitShown": f"{limit:g}",
        "sloshHz": f"{tanker.slosh[half].frequency_radps / 2 / math.pi:.2f}", "sloshTonnes": f"{tanker.slosh[half].mass_kg / 1000:.0f}", "stepSloshHalf": f"{steps[half, 0]:.2f}", "stepCap": f"{p.tank.stepSweep_g[-1]:g}",
        "sloshModelGain": f"{100 * (1 - peaks[0, 0] / peaks[0, 1]):.0f}", "sloshModelLoss": f"{100 * (peaks[-2, 0] / peaks[-2, 1] - 1):.0f}", "fillLow": f"{100 * fill[0]:.0f}", "fillHigh": f"{100 * fill[-2]:.0f}",
        "windLoaded": f"{highest_ok[trailers.index('loaded')]}", "windEmpty": f"{highest_ok[trailers.index('empty')]}",
        "windEmptyLift": f"{int(wind_speeds[np.argmax(lifted[:, trailers.index('empty')] >= 0.995)])}", "windLoadedLift": f"{int(wind_speeds[np.argmax(lifted[:, trailers.index('loaded')] >= 0.995)])}",
    }
    outcome = lambda run: "Folds into the tractor" if run.jackknifed else f"Folds to {run.peakArticulation_deg:.0f}°"
    charts = {
        "absTable": {"type": "table", "columns": ["Road and path", "With ABS", "Wheels locked"],
                     "rows": [["Dry, straight", f"Stops in {numbers['dryAbs']} m", f"Stops in {numbers['dryLocked']} m"], ["Wet, straight", f"Stops in {numbers['wetAbs']} m", f"Stops in {numbers['wetLocked']} m"],
                              [f"Dry, {numbers['curveG']} g curve", outcome(curve[0, 0]), outcome(curve[0, 1])], [f"Wet, {numbers['wetCurveG']} g curve", outcome(curve[1, 0]), outcome(curve[1, 1])]]},
        "comboTable": {"type": "table", "columns": ["Car ahead at", "MPC", "Preview driver, best of " + numbers["comboPreviews"]],
                       "rows": [[f"{d:.0f} m", "Clears it" if m else "Fails", "Clears it" if w else "Fails"] for d, m, w in zip(distances, mpc_wins, driver_wins.any(axis=1))]},
        "heightLtr": {"type": "line", "markers": True, "x": rounded(truth, 1), "xTicks": rounded(truth, 1), "xLabel": "Height of the trailer's load, m", "yLabel": "Peak load transfer ratio in the swerve", "digits": 2, "xDigits": 1,
                      "series": [{"name": f"Controller believes {numbers['heightBelieved']} m", "y": rounded(ltr[:, 0], 3)}, {"name": "Controller uses the estimate", "y": rounded(ltr[:, 1], 3)}],
                      "references": [{"y": float(limit), "label": f"Controller's limit, {limit:g}"}], "yRange": [0.3, 1], "yTicks": [0.4, 0.6, 0.8, 1], "height": 260},
        "sloshStep": {"type": "line", "x": rounded(np.asarray(tanker.stepLiquid.time), 2), "xLabel": "Time, s", "yLabel": "Load transfer ratio", "digits": 2, "xDigits": 1,
                      "series": [{"name": "Liquid, free to slosh", "y": rounded(np.abs(resample(tanker.stepLiquid)), 3)}, {"name": "Same liquid, frozen in place", "y": rounded(np.abs(resample(tanker.stepFrozen, tanker.stepLiquid)), 3)}], "height": 260},
        "amplificationChart": {"type": "line", "markers": True, "x": rounded(speeds, 0), "xLabel": "Speed, km/h", "yLabel": "Rearward amplification", "digits": 2, "xDigits": 0,
                               "series": [{"name": "Trailer over steer axle", "y": rounded(amplification.ratioBySpeed, 3)}], "references": [{"y": 1, "label": "Trailer as hard as tractor"}], "yRange": [0.6, 1.1], "yTicks": [0.6, 0.8, 1], "height": 240},
        "windLtr": {"type": "line", "markers": True, "x": rounded(wind_speeds, 0), "xLabel": "Side wind, m/s", "yLabel": "Peak load transfer ratio in the swerve", "digits": 2, "xDigits": 0,
                    "series": [{"name": f"{name.capitalize()} trailer", "y": rounded(lifted[:, t], 3)} for t, name in enumerate(trailers)], "references": [{"y": 1, "label": "Wheels lift"}], "yRange": [0, 1.1], "yTicks": [0, 0.5, 1], "height": 260},
    }
    view = {"hitch": c.hitch_m, "steerAxle": c.steerAxle_m, "frontOverhang": c.frontOverhang_m, "driveAxle": c.driveAxle_m, "trailerRear": c.trailerRear_m, "trailerAxle": c.hitchToTrailerAxle_m, "width": c.bodyWidth_m, "runs": {}}
    for road, row in SHOWN.items():
        for column, name in enumerate(("abs", "locked")):
            run = curve[row, column]
            time = np.asarray(run.time)
            start = np.searchsorted(time, 3.0)
            view["runs"][f"{road}-{name}"] = {"time": rounded(time[start:], 2), "brakeAt": 4, "speed": rounded(3.6 * np.asarray(run.speed)[start:], 1), "jackknifed": bool(run.jackknifed),
                                              "pose": [rounded(column_, 3) for column_ in np.asarray(run.pose)[start:].T], "slip": rounded(100 * np.clip(np.asarray(run.wheelSlip)[start:].max(axis=1), 0, 1), 0)}
    return numbers, charts, view


def resample(run, reference=None):
    values = np.asarray(run.ltr, dtype=float)
    if reference is None:
        return values
    return np.interp(np.asarray(reference.time), np.asarray(run.time), values)
