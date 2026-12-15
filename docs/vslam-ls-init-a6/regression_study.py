"""Deterministic timestamp-based slope study for the initialization window."""

import argparse
import json
import math
from pathlib import Path
import random
from statistics import mean


def fit(samples, window, weighting):
    finite = {t: (x,y) for t,x,y in samples if -window <= t <= 0
              and all(map(math.isfinite,(t,x,y)))}
    points = sorted(finite.items())
    if len(points) < 5 or points[-1][0]-points[0][0] < .5 or -points[-1][0] > .3:
        return None
    weights = [1.0 if weighting=="uniform" else math.exp(t/window) for t,_ in points]
    total = sum(weights)
    center = sum(w*t for w,(t,_) in zip(weights,points))/total
    spread = sum(w*(t-center)**2 for w,(t,_) in zip(weights,points))
    slopes, residuals = [], []
    for axis in (0,1):
        origin = points[0][1][axis]
        values = [v[axis]-origin for _,v in points]
        value_center = sum(w*v for w,v in zip(weights,values))/total
        slope = sum(w*(t-center)*(v-value_center) for w,(t,_),v in zip(weights,points,values))/spread
        slopes.append(slope)
        residuals.append(math.sqrt(sum(w*(v-value_center-slope*(t-center))**2
                                       for w,(t,_),v in zip(weights,points,values))/total))
    return slopes,residuals


def summarize(results, expected):
    valid = [item for item in results if item is not None]
    if not valid:
        return {"trials":len(results),"fallback_rate":1.0}
    errors = [[v-e for v,e in zip(slopes,expected)] for slopes,_ in valid]
    norms = sorted(math.hypot(*error) for error in errors)
    return {"trials":len(results),"fallback_rate":1-len(valid)/len(results),
            "bias_mps":[mean(axis) for axis in zip(*errors)],
            "axis_rmse_mps":[math.sqrt(mean(v*v for v in axis)) for axis in zip(*errors)],
            "horizontal_rmse_mps":math.sqrt(mean(v*v for v in norms)),
            "horizontal_p95_mps":norms[math.ceil(.95*len(norms))-1],
            "mean_axis_residual_rms_m":[mean(axis) for axis in zip(*(r for _,r in valid))]}


def main(output):
    rng = random.Random(73041)
    analysis = {"seed":73041,"trials_per_case":300,"white":[],"correlated":[],
                "motions":{},"history_cases":{}}
    for hz in (5,10,20):
        for window in (1,2,3):
            times = [-i/hz for i in range(window*hz,-1,-1)]
            for sigma,rho in [(s,0) for s in (.2,.5,1,2)] + ([(1,.85)] if hz==10 else []):
                trials = []
                for _ in range(300):
                    noise = [rng.gauss(0,sigma),rng.gauss(0,sigma)]
                    samples = []
                    for t in times:
                        noise = [rho*v+rng.gauss(0,sigma*math.sqrt(1-rho*rho)) for v in noise]
                        samples.append((t,300000-12*t+noise[0],1700000+9*t+noise[1]))
                    trials.append(samples)
                key = "correlated" if rho else "white"
                for method in ("uniform","recency"):
                    findings = summarize([fit(s,window,method) for s in trials],(-12,9))
                    if not rho and method == "uniform":
                        center = mean(times)
                        findings["analytic_axis_sigma_mps"] = sigma/math.sqrt(sum((t-center)**2 for t in times))
                    analysis[key].append(dict(hz=hz,window_s=window,sigma_m=sigma,rho=rho,
                                              weighting=method,**findings))
    turn = .2
    motion = {
        "acceleration": (lambda t:(15*t+t*t,0),(15,0)),
        "deceleration": (lambda t:(15*t-t*t,0),(15,0)),
        "turn": (lambda t:(15*math.sin(turn*t)/turn,15*(1-math.cos(turn*t))/turn),(15,0)),
        "start": (lambda t:(max(t+1,0)**2,0),(2,0)),
        "stop": (lambda t:(-max(-t-.5,0)**2,0),(0,0)),
    }
    for east,north in ((0,0),(5,0),(0,-15),(-20,15)):
        motion[f"constant_{east}_{north}"] = (lambda t,e=east,n=north:(e*t,n*t),(east,north))
    for name,(position,expected) in motion.items():
        analysis["motions"][name] = [
            dict(window_s=w,weighting=m,**summarize(
                [fit([(-i/10,*position(-i/10)) for i in range(10*w,-1,-1)],w,m)],expected))
            for w in (1,2,3) for m in ("uniform","recency")]
    base = [(t,420000+15*t,1700000-5*t) for t in (-2.9,-2.6,-1.7,-.85,-.42,-.07)]
    cases = {"irregular_missing":base,"duplicates_and_out_of_order":base[::-1]+base[::2],
             "future_and_nonfinite":base+[(.001,1e8,1e8),(-.1,math.nan,0)],
             "stale":base[:4],"insufficient":base[-3:],
             "collapsed_span":[(-i*.01,1,2) for i in range(10)]}
    for name,case in cases.items():
        result = fit(case,3,"uniform")
        valid = name in ("irregular_missing","duplicates_and_out_of_order","future_and_nonfinite")
        assert (result is not None) == valid
        if valid:
            assert math.dist(result[0],(15,-5)) < 1e-7
        analysis["history_cases"][name] = summarize([result],(15,-5))
    output.write_text(json.dumps(analysis,indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
