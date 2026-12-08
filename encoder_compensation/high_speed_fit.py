"""Fit on one complete native-time replay and evaluate a frozen model on another."""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd
from high_speed_angle import Estimator, wrap


def samples(run, model):
    meta = json.loads((run/'run.json').read_text())
    if not meta['completed']:
        raise ValueError('A complete replay is required')
    origin = meta['clock_origin_monotonic_s'] + meta['start_clock_s']
    ref = pd.read_csv(run/'raw.csv').query("phase == 'replay'").copy()
    ref['t'] = ref.motor_after_s - meta['start_clock_s']
    ref = ref[ref.t.between(0, 11.998)]
    a = pd.read_csv(run/'angle_500hz.csv')
    a = a[(a.end_ns/1e9-origin >= -.30) & (a.end_ns/1e9-origin < 12.1)]
    a = a[a.raw.notna() & (a.status.fillna(0).astype(int) & 32 != 0)]
    data = list(a.itertuples())
    est = Estimator(model)
    rows = []
    i = 0
    for motor in ref.itertuples():
        while i < len(data) and data[i].end_ns/1e9-origin <= motor.t:
            s = data[i]
            est.update(int(s.raw), (s.start_ns+s.end_ns)/2e9-origin)
            i += 1
        pred = est.estimate(motor.t)
        if pred is None:
            continue
        measured = motor.motor_after_count*360/51200
        rows.append(dict(t=motor.t, measured_deg=measured, predicted_deg=pred,
                         base_error=wrap(est.base-measured), error=wrap(pred-measured), **est.features()))
    return pd.DataFrame(rows)


def scores(e):
    return dict(n=len(e),rms_deg=float(np.sqrt(np.mean(e**2))),
                p95_abs_deg=float(np.percentile(abs(e),95)),max_abs_deg=float(abs(e).max()),
                bias_deg=float(np.mean(e)))


def fit(run, base):
    model = dict(base=base, terms={})
    data = samples(run, model)
    # Hold out contiguous time windows to select complexity. Final validation is a separate run.
    folds = np.minimum((data.t//3).astype(int),3)
    choices = [['offset'],['offset','velocity'],['offset','velocity','direction'],
               ['offset','velocity','direction','sin_phase','cos_phase']]
    results = []
    for keys in choices:
        x = data[keys].to_numpy()
        error = data.error.to_numpy()
        pred = np.empty(len(data))
        for fold in range(4):
            keep = folds != fold
            c = np.linalg.lstsq(x[keep], -error[keep], rcond=None)[0]
            pred[~keep] = error[~keep]+x[~keep]@c
        results.append(scores(pred)['rms_deg'])
    ix = next(i for i,v in enumerate(results) if v <= min(results)+.01)
    keys = choices[ix]
    model.update(terms=dict(zip(keys,np.linalg.lstsq(data[keys],-data.error,rcond=None)[0])),
                 training_run=run.name,cv=list(zip(choices,results)))
    return model


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['fit','score'])
    p.add_argument('run',type=Path)
    p.add_argument('calibration',type=Path)
    args=p.parse_args()
    model=json.loads(args.calibration.read_text())
    if args.mode=='fit':
        model=fit(args.run,model['10rpm'])
        (args.run/'high_speed.json').write_text(json.dumps(model,indent=2)+'\n')
        print(model['cv'], model['terms'])
    df=samples(args.run,model)
    df.to_csv(args.run/'high_speed_scored.csv',index=False)
    report={key:{m:scores(g[m]) for m in ('base_error','error')} for key,g in
            [('all',df),('over_40rpm',df[df.velocity.abs()>240]),('under_10rpm',df[df.velocity.abs()<60])]}
    (args.run/'high_speed_metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report))
