"""Summarise specified head-on trials, including failed or missing measurements."""
import argparse
import csv
import json
from pathlib import Path
from scenario import MARGIN


def longest_stop(rows, start, end):
    """Longest observed low-speed interval during the encounter, in sim seconds."""
    since=None
    duration=0.
    for r in rows:
        t=float(r['elapsed_s'])
        if start<=t<=end and float(r['speed_m_s'])<.08:
            if since is None:
                since=t
            duration=max(duration,t-since)
        else:
            since=None
    return duration


def summarize(path):
    mode=path.stem
    result={'trial':path.parent.name,'case':mode}
    inputs=path.with_suffix('.inputs.json')
    if inputs.is_file():
        meta=json.loads(inputs.read_text())
        result.update(seed=meta['noise_seed'],prediction=meta['prediction'],
                      predictor_sha=meta['sources']['predict.py'][:12],decay=meta['decay'])
    try:
        m=json.loads(path.with_suffix('.metrics.json').read_text())
        with path.open(newline='') as stream:
            rows=list(csv.DictReader(stream))
        if (m['case']!=mode or abs(float(rows[-1]['elapsed_s'])-m['duration_s'])>1e-5
                or m['arrived']!=(rows[-1]['phase']=='DONE')):
            raise ValueError('metrics and CSV disagree')
        people=m['actors']
        passed=[a['pass_s'] for a in people if a['pass_s'] is not None]
        end=max(passed) if len(passed)==len(people) and people else m['duration_s']
        minimum=min((a['min_sample_m'] for a in people),default=None)
        lower=min(a['linear_segment_lower_bound_m'] for a in [m['static']]+people)
        issues=m['screen_issues'].copy()
        if not lower>=MARGIN:
            issues.append('below local clearance reference')
        result.update(arrived=m['arrived'],contacts=m['sample_contacts'],
                      static_m=round(m['static']['min_sample_m'],4),
                      pedestrian_m=round(minimum,4) if people else '',
                      lower_bound_m=round(lower,4),duration_s=m['duration_s'],
                      error_m=round(m['error_m'],4),retries=max(0,len(m['goals'])-2-int(m.get('staged',False))),
                      stop_before_pass_s=round(longest_stop(rows,m['trigger_s'],end),3) if people else '',
                      status='REVIEW' if issues else ('HELD' if m.get('held') else 'OK'),notes=' / '.join(issues))
    except (OSError,KeyError,ValueError,IndexError) as exc:
        result.update(status='INCOMPLETE',notes=str(exc))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',nargs='+',type=Path,help='one source odometry CSV per attempted flight')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    paths=[p.resolve() for p in args.files]
    if len(paths)!=len(set(paths)) or args.out.resolve() in paths:
        parser.error('Use distinct CSV paths')
    records=[summarize(p) for p in paths]
    with args.out.open('w',encoding='utf-8-sig',newline='') as stream:
        columns=dict.fromkeys(k for row in records for k in row)
        writer=csv.DictWriter(stream,fieldnames=list(columns))
        writer.writeheader()
        writer.writerows(records)
    for case in sorted(set(r['case'] for r in records)):
        group=[r for r in records if r['case']==case]
        print(case, sum(r['status']=='OK' for r in group), '/',len(group),'OK,',sum(r['status']=='HELD' for r in group),'held')
    return int(any(r['status'] not in ('OK','HELD') for r in records))


if __name__=='__main__':
    raise SystemExit(main())
