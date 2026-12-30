"""Report every selected attempt. Keep non-arrivals separate from completed flights."""
import argparse
import csv
import json
from pathlib import Path
from encounters import REACTIVE
from stability import summarize


def record(meta):
    path=meta.with_suffix('').with_suffix('.csv')
    mode=path.stem
    if mode not in REACTIVE:
        raise ValueError('not a reaction case')
    row=summarize(path)
    row.update(notice_range_m='',notice_s='',wait_s='',hidden_frames='',panel_m='',
               spatial_bound_m='',interlock=False)
    log=path.with_suffix('.log')
    row['interlock']=log.exists() and 'simulation interlock:' in log.read_text(errors='replace')
    if row['status']=='INCOMPLETE':
        return row
    m=json.loads(path.with_suffix('.metrics.json').read_text())
    for key,value in [('notice_range_m','notice_range_m'),('notice_s','noticed_s'),('wait_s','wait_s')]:
        if value in m:
            row[key]=round(m[value],3)
    if 'partition' in m:
        row['hidden_frames']=m['hidden_frames']
        row['panel_m']=round(m['partition']['min_sample_m'],4)
    check=path.with_suffix('.spatial.json')
    if check.exists():
        data=json.loads(check.read_text())
        row['spatial_bound_m']=round(data['minimum_bound'],4)
        if data['issues']:
            row['status']='REVIEW'
            row['notes']=' / '.join(data['issues'])
    elif row['status'] in ('OK','HELD'):
        row.update(status='INCOMPLETE',notes='missing spatial review')
    if row['interlock']:
        row.update(status='REVIEW',notes='interlock / '+row['notes'])
    return row


def collect(dirs):
    inputs=sorted({p for directory in dirs for p in directory.glob('*.inputs.json')
                   if p.name.split('.')[0] in REACTIVE})
    if not inputs:
        raise ValueError('no matching trials')
    return [record(p) for p in inputs]


def write_report(rows,out):
    columns=dict.fromkeys(key for row in rows for key in row)
    with out.open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(columns))
        writer.writeheader()
        writer.writerows(rows)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('dirs',nargs='+',type=Path)
    parser.add_argument('--out',required=True,type=Path)
    args=parser.parse_args()
    if args.out.suffix!='.csv' or args.out.parent.resolve() in {d.resolve() for d in args.dirs}:
        parser.error('select a separate summary CSV outside the run directories')
    rows=collect(args.dirs)
    write_report(rows,args.out)
    for row in rows:
        print(row['trial'],row['case'],row['status'],row['spatial_bound_m'],row.get('notes',''))
    raise SystemExit(int(any(r['status'] not in ('OK','HELD') for r in rows)))
