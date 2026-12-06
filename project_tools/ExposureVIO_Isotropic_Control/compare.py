#!/usr/bin/env python3
"""Compare baseline/isotropic runs on exact shared pose timestamps, no scale fit."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import numpy as np


def state(path):
    values=np.loadtxt(path,ndmin=2)
    if len(values)<3 or values.shape[1]<8 or not np.isfinite(values).all():
        raise ValueError('Invalid state file: '+str(path))
    if not np.all(np.diff(values[:,0])>0): raise ValueError('State timestamps are not strictly increasing')
    return values


def config_digest(directory):
    return {str(p.relative_to(directory)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(directory.rglob('*')) if p.is_file()}


def log_data(directory,expected):
    text=(directory/'run.log').read_text(errors='replace')
    text=re.sub(r'\x1b\[[0-9;]*m','',text)
    if '[EXPOSURE CONTROL] mode='+expected not in text:
        raise ValueError('Missing mode banner: '+str(directory))
    frames=re.findall(r'\[CONTROL FRAME\]: mode=(\w+) t=([0-9.]+) observations=(\d+) weighted=(\d+) refined=0',text)
    if not frames or any(r[0]!=expected for r in frames):raise ValueError('Missing or mixed control frame logs')
    fits=re.findall(r'\[EXPOSURE\]: cam\d+ at [0-9.]+: (\d+) candidates, (\d+) refined',text)
    if any(int(a) or int(b) for a,b in fits):raise ValueError('Patch fitting ran in a control mode')
    weighted=sum(int(r[3]) for r in frames)
    if expected=='baseline' and weighted:raise ValueError('Baseline unexpectedly changed covariance')
    if expected=='isotropic' and not weighted:raise ValueError('Isotropic mode did not weight any observations')
    signature={}
    for name in ['orientation','bias gyro','velocity','bias accel','position']:
        match=re.search(r'\[init\]: '+name+r' = ([^\n]+)',text)
        signature[name]=match.group(1).strip() if match else None
    times=np.array([float(x)*1000 for x in re.findall(r'\[TIME\]: ([0-9.]+) seconds total',text)])
    return {'mode':expected,'frame_log_entries':len(frames),'weighted_observations':weighted,
            'initialization_at_logged_precision':signature,
            'median_processing_ms':float(np.median(times)) if len(times) else None,
            'p95_processing_ms':float(np.percentile(times,95)) if len(times) else None}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline',type=Path);parser.add_argument('isotropic',type=Path);parser.add_argument('groundtruth',type=Path)
    args=parser.parse_args();directories=[args.baseline,args.isotropic]
    for directory,expected in zip(directories,['baseline','isotropic']):
        if (directory/'control_mode.txt').read_text().strip()!=expected:raise ValueError('Wrong run directory order')
    if config_digest(directories[0]/'config_snapshot')!=config_digest(directories[1]/'config_snapshot'):
        raise ValueError('Configurations differ')
    if (directories[0]/'exposure.csv').read_bytes()!=(directories[1]/'exposure.csv').read_bytes():
        raise ValueError('Exposure files differ')
    if (directories[0]/'sequence_path.txt').read_text()!=(directories[1]/'sequence_path.txt').read_text():
        raise ValueError('Sequence paths differ')
    states=[state(p/'state.txt') for p in directories]
    gt=np.loadtxt(args.groundtruth,ndmin=2)
    if len(gt)<2 or gt.shape[1]<8 or not np.isfinite(gt).all() or not np.all(np.diff(gt[:,0])>0):
        raise ValueError('Invalid ground-truth file')
    times,ia,ib=np.intersect1d(states[0][:,0],states[1][:,0],return_indices=True)
    keep=(times>=gt[0,0])&(times<=gt[-1,0]);times=times[keep];ia=ia[keep];ib=ib[keep]
    # Do not interpolate over missing mocap intervals longer than 50 ms.
    right=np.searchsorted(gt[:,0],times,side='left').clip(1,len(gt)-1)
    keep=(gt[right,0]-gt[right-1,0]<=.05)
    times=times[keep];ia=ia[keep];ib=ib[keep]
    if len(times)<3:raise ValueError('Too few exact shared timestamps within valid GT coverage')
    truth=np.column_stack([np.interp(times,gt[:,0],gt[:,j]) for j in (1,2,3)])
    result={'compared_poses':len(times),'compared_duration_s':float(times[-1]-times[0]),
            'alignment':'separate rigid SE(3), no scale correction','runs':[]}
    for directory,expected,values,index in zip(directories,['baseline','isotropic'],states,[ia,ib]):
        X=values[index,5:8]-values[index,5:8].mean(0);Y=truth-truth.mean(0)
        U,_,Vt=np.linalg.svd(X.T@Y);R=U@np.diag([1,1,np.linalg.det(U@Vt)])@Vt
        error=np.linalg.norm(X@R+truth.mean(0)-truth,axis=1)
        entry=log_data(directory,expected)
        entry.update({'state_rows':len(values),'position_rmse_m':float(np.sqrt(np.mean(error**2))),
                      'maximum_position_error_m':float(error.max()),'final_aligned_error_m':float(error[-1])})
        result['runs'].append(entry)
    sig=[x['initialization_at_logged_precision'] for x in result['runs']]
    result['initialization_matches_at_logged_precision']=all(v is not None for v in sig[0].values()) and sig[0]==sig[1]
    result['caution']='A matched printed initialization is a coarse check. Playback rate is not verified by this script. One pair does not establish repeatable accuracy improvement.'
    if not result['initialization_matches_at_logged_precision']:
        result['warning']='Initialization differs or is missing. Do not attribute this pair solely to covariance weighting.'
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
