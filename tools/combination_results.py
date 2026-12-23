"""Numbers, charts and the braking view for the tractor and semitrailer (Parts 2 and 3) of the truck
page.
"""

import math
import sys
from types import SimpleNamespace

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


def outcome(run):
    return (
        "Folds into the tractor" if run.jackknifed else f"Folds to {run.peakArticulation_deg:.0f}°"
    )


def load_combination_results(load):
    braking, swerve, amplification, tanker, height, wind = (
        load(f"study_{name}.mat")
        for name in (
            "braking",
            "combinationSwerve",
            "amplification",
            "tanker",
            "loadHeight",
            "crosswind",
        )
    )
    settings = braking.parameters
    c = settings.combination
    curve = braking.curve
    straight = braking.straight
    if (
        not curve[0, 1].jackknifed
        or curve[0, 0].peakArticulation_deg > 5
        or straight[1, 0].distance_m >= straight[1, 1].distance_m
    ):
        sys.exit("the ABS comparison changed; update the text")
    distances = [float(d) for d in np.atleast_1d(swerve.distances_m)]
    mpc_wins = [bool(m.succeeded) for m in swerve.mpc]
    driver_wins = np.array([[bool(d.succeeded) for d in row] for row in swerve.driver])
    ltr = np.asarray(height.peakLtr)
    truth = np.asarray(height.trueHeight_m)
    tallest = int(np.argmax(truth))
    limit = settings.mpc.ltrLimit
    if ltr[tallest, 0] <= limit or ltr[tallest, 1] >= limit:
        sys.exit("the load-height comparison no longer crosses the limit; update the text")
    wind_speeds = np.asarray(wind.windSpeed_mps)
    trailers = list(wind.trailers)
    return SimpleNamespace(
        amplification=amplification,
        tanker=tanker,
        height=height,
        wind=wind,
        settings=settings,
        c=c,
        curve=curve,
        straight=straight,
        distances=distances,
        mpc_wins=mpc_wins,
        driver_wins=driver_wins,
        ltr=ltr,
        truth=truth,
        tallest=tallest,
        limit=limit,
        wind_speeds=wind_speeds,
        trailers=trailers,
    )


def abs_table_table(results, numbers):
    return {
        "type": "table",
        "columns": ["Road and path", "With ABS", "Wheels locked"],
        "rows": [
            [
                "Dry, straight",
                f"Stops in {numbers['dryAbs']} m",
                f"Stops in {numbers['dryLocked']} m",
            ],
            [
                "Wet, straight",
                f"Stops in {numbers['wetAbs']} m",
                f"Stops in {numbers['wetLocked']} m",
            ],
            [
                f"Dry, {numbers['curveG']} g curve",
                outcome(results.curve[0, 0]),
                outcome(results.curve[0, 1]),
            ],
            [
                f"Wet, {numbers['wetCurveG']} g curve",
                outcome(results.curve[1, 0]),
                outcome(results.curve[1, 1]),
            ],
        ],
    }


def combo_table_table(results, numbers):
    return {
        "type": "table",
        "columns": [
            "Car ahead at",
            "Controller",
            "Human driver, best of " + numbers["comboPreviews"],
        ],
        "rows": [
            [f"{d:.0f} m", "Clears it" if m else "Fails", "Clears it" if w else "Fails"]
            for d, m, w in zip(results.distances, results.mpc_wins, results.driver_wins.any(axis=1))
        ],
    }


def height_ltr_chart(results, numbers):
    return {
        "type": "line",
        "markers": True,
        "x": rounded(results.truth, 1),
        "xTicks": rounded(results.truth, 1),
        "xLabel": "Height of the load, m",
        "yLabel": "Most weight moved to one side",
        "digits": 2,
        "xDigits": 1,
        "series": [
            {
                "name": f"Believes the load is at {numbers['heightBelieved']} m",
                "y": rounded(results.ltr[:, 0], 3),
            },
            {"name": "Works out the height first", "y": rounded(results.ltr[:, 1], 3)},
        ],
        "references": [
            {"y": float(results.limit), "label": f"Controller's limit, {results.limit:g}"}
        ],
        "yRange": [0.3, 1],
        "yTicks": [0.4, 0.6, 0.8, 1],
        "height": 260,
    }


def slosh_step_chart(results):
    return {
        "type": "line",
        "x": rounded(np.asarray(results.tanker.stepLiquid.time), 2),
        "xLabel": "Time, s",
        "yLabel": "Weight moved to one side",
        "digits": 2,
        "xDigits": 1,
        "series": [
            {
                "name": "Liquid that sloshes",
                "y": rounded(np.abs(resample(results.tanker.stepLiquid)), 3),
            },
            {
                "name": "Same load, frozen solid",
                "y": rounded(
                    np.abs(resample(results.tanker.stepFrozen, results.tanker.stepLiquid)), 3
                ),
            },
        ],
        "height": 260,
    }


def wind_ltr_chart(results):
    lifted = np.asarray(results.wind.peakLtr)
    return {
        "type": "line",
        "markers": True,
        "x": rounded(results.wind_speeds, 0),
        "xLabel": "Side wind, m/s",
        "yLabel": "Most weight moved to one side",
        "digits": 2,
        "xDigits": 0,
        "series": [
            {"name": f"{name.capitalize()} trailer", "y": rounded(lifted[:, t], 3)}
            for t, name in enumerate(results.trailers)
        ],
        "references": [{"y": 1, "label": "Wheels lift"}],
        "yRange": [0, 1.1],
        "yTicks": [0, 0.5, 1],
        "height": 260,
    }


def combination_numbers_for_text(results):
    mpc_closest = closest_from(results.distances, results.mpc_wins)
    driver_closest = closest_from(results.distances, results.driver_wins.any(axis=1))
    fill = np.asarray(results.tanker.fill)
    steps = np.asarray(results.tanker.stepLimit_g)
    half = int(np.argmin(np.abs(fill - 0.5)))
    ok = np.asarray(results.wind.succeeded, dtype=bool)
    highest_ok = [int(results.wind_speeds[np.flatnonzero(ok[:, t])[-1]]) for t in range(2)]
    mass = (np.sum(results.c.sprungMass_kg) + np.sum(results.c.unsprungMass_kg)) / 1000
    truck = results.c
    length = truck.steerAxle_m + truck.frontOverhang_m + truck.hitch_m + truck.trailerRear_m
    return {
        "comboTonnes": f"{mass:.0f}",
        "comboLength": f"{length:.0f}",
        "curveG": f"{results.settings.braking.curveAcceleration_g[0]:g}",
        "wetCurveG": f"{results.settings.braking.curveAcceleration_g[1]:g}",
        "foldTime": f"{results.curve[0, 1].time_s:.1f}",
        "absFold": f"{results.curve[0, 0].peakArticulation_deg:.1f}",
        "dryAbs": f"{results.straight[0, 0].distance_m:.0f}",
        "dryLocked": f"{results.straight[0, 1].distance_m:.0f}",
        "wetAbs": f"{results.straight[1, 0].distance_m:.0f}",
        "wetLocked": f"{results.straight[1, 1].distance_m:.0f}",
        "comboMpc": f"{mpc_closest:.0f}" if mpc_closest else "none",
        "comboDriver": f"{driver_closest:.0f}" if driver_closest else "none",
        "comboPreviews": str(results.driver_wins.shape[1]),
        "amplification": f"{results.amplification.ratio:.2f}",
        "heightBelieved": f"{results.settings.loadHeight.believed_m:g}",
        "heightTallest": f"{results.truth[results.tallest]:g}",
        "heightNominalLtr": f"{results.ltr[results.tallest, 0]:.2f}",
        "heightEstimateLtr": f"{results.ltr[results.tallest, 1]:.2f}",
        "heightError": f"{100 * np.max(np.abs(np.asarray(results.height.estimate_m) - results.truth)):.0f}",
        "wanderSeconds": f"{results.settings.loadHeight.wanderDuration_s:.0f}",
        "ltrLimitShown": f"{results.limit:g}",
        "stepSloshHalf": f"{steps[half, 0]:.2f}",
        "stepCap": f"{results.settings.tank.stepSweep_g[-1]:g}",
        "windLoaded": f"{highest_ok[results.trailers.index('loaded')]}",
        "windEmpty": f"{highest_ok[results.trailers.index('empty')]}",
    }


def combination_numbers(load):
    results = load_combination_results(load)
    numbers = combination_numbers_for_text(results)
    charts = {
        "absTable": abs_table_table(results, numbers),
        "comboTable": combo_table_table(results, numbers),
        "heightLtr": height_ltr_chart(results, numbers),
        "sloshStep": slosh_step_chart(results),
        "windLtr": wind_ltr_chart(results),
    }
    view = {
        "hitch": results.c.hitch_m,
        "steerAxle": results.c.steerAxle_m,
        "frontOverhang": results.c.frontOverhang_m,
        "driveAxle": results.c.driveAxle_m,
        "trailerRear": results.c.trailerRear_m,
        "trailerAxle": results.c.hitchToTrailerAxle_m,
        "width": results.c.bodyWidth_m,
        "runs": {},
    }
    for road, row in SHOWN.items():
        for column, name in enumerate(("abs", "locked")):
            run = results.curve[row, column]
            time = np.asarray(run.time)
            start = np.searchsorted(time, 3.0)
            view["runs"][f"{road}-{name}"] = {
                "time": rounded(time[start:], 2),
                "brakeAt": 4,
                "speed": rounded(3.6 * np.asarray(run.speed)[start:], 1),
                "jackknifed": bool(run.jackknifed),
                "pose": [rounded(column_, 3) for column_ in np.asarray(run.pose)[start:].T],
                "slip": rounded(
                    100 * np.clip(np.asarray(run.wheelSlip)[start:].max(axis=1), 0, 1), 0
                ),
            }
    return numbers, charts, view


def resample(run, reference=None):
    values = np.asarray(run.ltr, dtype=float)
    if reference is None:
        return values
    return np.interp(np.asarray(reference.time), np.asarray(run.time), values)
