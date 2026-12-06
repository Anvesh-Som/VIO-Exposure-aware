#!/usr/bin/env python3
"""Render actual C++ exposure diagnostics into figures and a local HTML gallery."""
import argparse
from collections import Counter, defaultdict
import csv
import html
import json
from pathlib import Path
import sys

import numpy as np
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse


def key(row):
    return (int(row['camera']), int(row['feature_id']), round(float(row['time']), 6))


def load_csv(path):
    if not path.exists():
        return []
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def covariance(row, prefix):
    return np.array([[float(row[prefix+'_xx']), float(row[prefix+'_xy'])],
                     [float(row[prefix+'_xy']), float(row[prefix+'_yy'])]])


def ellipse(ax, cov, label, color, style='-'):
    if not np.isfinite(cov).all():
        return 0
    values, vectors = np.linalg.eigh(cov)
    if values.min() <= 0:
        return 0
    angle = np.degrees(np.arctan2(vectors[1,1], vectors[0,1]))
    # Radius = two standard deviations along each eigenvector. NOT a 95%
    # joint confidence region for 2D (which would require sqrt(5.991)).
    ax.add_patch(Ellipse((0,0), 4*np.sqrt(values[1]), 4*np.sqrt(values[0]),
                         angle=angle, fill=False, color=color, linestyle=style, lw=1.8, label=label))
    return 2*np.sqrt(values.max())


def number(value, digits=3):
    return format(float(value), '.'+str(digits)+'f')


def render_snapshot(source, destination, row, update_rows):
    fs = cv2.FileStorage(str(source), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise RuntimeError('Cannot open '+str(source))
    def matrix(name):
        node = fs.getNode(name)
        return None if node.empty() else node.mat()
    def scalar(name):
        return fs.getNode(name).real()
    images = {name:matrix(name) for name in ('reference','context','predicted_before','observed_before',
                                            'predicted_after','observed_after','streak')}
    raw = matrix('raw_covariance'); sent = matrix('sent_covariance')
    before = np.array([scalar('before_x'),scalar('before_y')])
    after = np.array([scalar('after_x'),scalar('after_y')])
    time = scalar('time'); blur = scalar('blur_px'); exposure = scalar('exposure_s')
    ref_time = scalar('reference_time')
    fs.release()
    success = row['success'] == '1'
    baseline_var = float(update_rows[0]['baseline_variance']) if update_rows else 1.0
    baseline_note = '' if update_rows else ' (assumed 1 px²; no updater row)'
    default_noise = float(np.linalg.norm(sent)) < 1e-12
    actual = baseline_var*np.eye(2) if default_noise else sent
    fig,axes = plt.subplots(2,4,figsize=(17,8))
    ax=axes.ravel()
    panels = [(0,'reference','Stored reference (assumed sharp): 41×41'),
              (1,'context','Current image: predicted streak + correction'),
              (2,'predicted_before','Blur model at KLT location'),
              (3,'observed_before','Observed at KLT location'),
              (4,'predicted_after','Blur model at fitted location'+('' if success else ' [not committed]')),
              (5,'observed_after','Observed at fitted location'+('' if success else ' [not committed]'))]
    for index,name,title in panels:
        image=images[name]
        if image is not None:
            ax[index].imshow(image,cmap='gray',vmin=0,vmax=255,interpolation='nearest')
        else:
            ax[index].text(.5,.5,'Unavailable',ha='center',va='center',transform=ax[index].transAxes)
        ax[index].set_title(title,fontsize=10)
        ax[index].set_xticks([]);ax[index].set_yticks([])
    if images['context'] is not None:
        center=np.array([40.,40.]);delta=after-before
        curve=images['streak']
        if curve is not None:
            c=curve-before+center
            ax[1].plot(c[:,0],c[:,1],'.-',color='#00d9ff',lw=1,label='Predicted exposure path (actual scale)')
        ax[1].plot(40,40,'+',color='#ffb600',ms=10,label='Original KLT')
        ax[1].plot(40+delta[0],40+delta[1],'x',color='#ff40cd',ms=7,label='Committed coordinate')
        ax[1].legend(loc='lower left',fontsize=6)
        zoom=ax[1].inset_axes([.55,.57,.43,.40])
        zoom.imshow(images['context'],cmap='gray',vmin=0,vmax=255,interpolation='nearest')
        if curve is not None:
            zoom.plot(c[:,0],c[:,1],'.-',color='#00d9ff',lw=1)
        zoom.plot(40,40,'+',color='#ffb600',ms=8)
        zoom.plot(40+delta[0],40+delta[1],'x',color='#ff40cd',ms=6)
        zoom.set_xlim(32,48);zoom.set_ylim(48,32);zoom.set_xticks([]);zoom.set_yticks([])
        zoom.set_title('16×16 pixel inset',fontsize=6,color='black',backgroundcolor='white')
    residual_pred=images['predicted_after'] if success else images['predicted_before']
    residual_obs=images['observed_after'] if success else images['observed_before']
    if residual_pred is not None and residual_obs is not None:
        diff=residual_obs-residual_pred
        im=ax[6].imshow(diff,cmap='coolwarm',vmin=-40,vmax=40,interpolation='nearest')
        fig.colorbar(im,ax=ax[6],fraction=.045)
        ax[6].set_title('Photometric residual (not reprojection error)\nRMS %.2f / 255'%np.sqrt(np.mean(diff**2)),fontsize=10)
    else:
        ax[6].text(.5,.5,'No valid photometric residual',ha='center',transform=ax[6].transAxes)
    ax[6].set_xticks([]);ax[6].set_yticks([])
    limits=[ellipse(ax[7],baseline_var*np.eye(2),'Baseline R'+baseline_note,'#777777','--')]
    if success:
        limits.append(ellipse(ax[7],raw,'Fitted R before floor','#d38a10',':'))
    limits.append(ellipse(ax[7],actual,'R sent to updater','#1579b5'))
    limit=max(limits+[2.5])*1.2
    ax[7].set_xlim(-limit,limit);ax[7].set_ylim(limit,-limit);ax[7].set_aspect('equal')
    ax[7].grid(alpha=.2);ax[7].legend(fontsize=6,loc='upper right')
    ax[7].set_title('Measurement covariance: 2σ axes, same origin\nPixel² matrices; no pose covariance shown',fontsize=10)
    ax[7].set_xlabel('Pixel offset x');ax[7].set_ylabel('Pixel offset y')
    eigen=np.linalg.eigvalsh(actual);ratio=eigen[1]/eigen[0]
    if update_rows:
        passed=sum(r['track_gate_passed']=='1' for r in update_rows)
        gate='MSCKF: observation seen in %d track test(s), %d passed'%(len(update_rows),passed)
        used=covariance(update_rows[0],'used')
        delivered='used R=[[%.3g, %.3g], [%.3g, %.3g]]'%tuple(used.ravel())
    else:
        gate='MSCKF: no matching updater record (NOT proof of rejection)';delivered=''
    fig.suptitle('t=%.6f s | feature %s | %s\nExposure %.2f ms | predicted streak %.2f px | correction %.3f px'%
                 (time,row['feature_id'],row['category'],1000*exposure,blur,np.linalg.norm(after-before)),fontsize=13)
    age='none' if ref_time<0 else '%.3f s'%(time-ref_time)
    costs='cost %.2f → %.2f'%(float(row['cost_before']),float(row['cost_after']))
    fig.text(.02,.025,'Reference age: '+age+' | '+costs+' | final covariance eigenvalue ratio %.2f\n'%ratio+gate+' | '+delivered,fontsize=9)
    fig.tight_layout(rect=[0,.08,1,.89]);fig.savefig(destination,dpi=115);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args();root=args.directory.resolve();out=(args.output or root/'viewer').resolve();out.mkdir(parents=True,exist_ok=True)
    rows=load_csv(root/'observations.csv');updates=load_csv(root/'msckf_observations.csv')
    if not rows:
        sys.exit('No observations.csv rows. Check OV_EXPOSURE_DEBUG_DIR and run exposure mode first.')
    by_key=defaultdict(list)
    for r in updates: by_key[key(r)].append(r)
    successful=[r for r in rows if r['success']=='1'];attempted=[r for r in rows if r['attempted']=='1']
    blurred=[r for r in rows if float(r['blur_px'])>=.75]
    corrections=np.array([float(r['correction_px']) for r in successful])
    floor=sum(r['category']=='success_floor_identity' for r in successful)
    seen=[r for r in rows if key(r) in by_key]
    summary={'observations':len(rows),'blurred_observations':len(blurred),'fit_attempts':len(attempted),
             'fit_successes':len(successful),'successful_covariances_floored_to_identity':floor,
             'correction_median_px':float(np.median(corrections)) if len(corrections) else None,
             'correction_p95_px':float(np.percentile(corrections,95)) if len(corrections) else None,
             'success_corrections_below_0.01px':int(sum(corrections<.01)),
             'categories':dict(Counter(r['category'] for r in rows)),
             'tracker_observations_seen_by_msckf':len(seen),
             'tracker_observations_in_any_passed_track':sum(any(u['track_gate_passed']=='1' for u in by_key[key(r)]) for r in seen)}
    ratios=[];changes=[]
    for r in updates:
        v=np.linalg.eigvalsh(covariance(r,'used'));ratios.append(v[1]/v[0])
        changes.append(not np.allclose(covariance(r,'used'),float(r['baseline_variance'])*np.eye(2),rtol=1e-6,atol=1e-6))
    summary['updater_observation_rows']=len(updates)
    summary['updater_rows_with_changed_R']=int(sum(changes))
    summary['updater_rows_with_anisotropy_above_1.05']=int(sum(np.array(ratios)>1.05))
    print(json.dumps(summary,indent=2));(out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    cards=[]
    for r in rows:
        filename=r['snapshot']
        if not filename: continue
        source=root/filename
        if not source.is_file(): continue
        target=out/(source.stem+'.png')
        render_snapshot(source,target,r,by_key.get(key(r),[]))
        cards.append({'file':target.name,'category':r['category'],'time':float(r['time']),
                      'id':r['feature_id'],'blur':float(r['blur_px']),'correction':float(r['correction_px'])})
    # JSON is embedded as a non-executable data block; escape HTML delimiters.
    card_json=json.dumps(cards).replace('<','\\u003c').replace('>','\\u003e').replace('&','\\u0026')
    doc='''<!doctype html><html><head><meta charset="utf-8"><title>Exposure VIO diagnostics</title>
<style>body{font:15px system-ui;margin:24px;background:#f5f6f7;color:#222}img{width:100%;max-width:1650px;background:white}select,button{font:inherit;padding:8px;margin:6px}pre{white-space:pre-wrap;background:white;padding:16px}#caption{margin:12px 0}</style></head>
<body><h1>Exposure VIO: actual recorded measurements</h1>
<p>These snapshots come from the running C++ matcher. A successful photometric fit does not prove a correct feature coordinate or a calibrated covariance.</p>
<label>Category <select id="category"><option value="">All categories</option></select></label>
<button id="prev">Previous</button><button id="next">Next</button><select id="record"></select>
<div id="caption"></div><img id="plot" alt="Diagnostic panels"><h2>All recorded observations</h2><pre>SUMMARY</pre>
<p>Sampling: first feature per status category in every Nth processed camera frame, with a fixed snapshot cap. CSV statistics use all surviving KLT observations, including failures. No updater record can mean initialization, track lifetime, triangulation rejection, or the end of playback; it does not uniquely mean an MSCKF gate rejection.</p>
<script type="application/json" id="data">CARDS</script><script>
const data=JSON.parse(document.getElementById('data').textContent), cat=document.getElementById('category'), rec=document.getElementById('record');
for(const name of [...new Set(data.map(x=>x.category))].sort()){const o=document.createElement('option');o.value=name;o.textContent=name;cat.append(o)}
let filtered=[];if(!data.length){document.getElementById('caption').textContent='No blurred-feature snapshots were recorded. Inspect the full observation counts below, or increase sampling density for another run.';}
function show(){const r=filtered[rec.selectedIndex];if(!r)return;document.getElementById('plot').src=r.file;document.getElementById('caption').textContent=`${rec.selectedIndex+1}/${filtered.length}: ${r.category}, t=${r.time.toFixed(6)} s, feature ${r.id}, blur ${r.blur.toFixed(2)} px, committed correction ${r.correction.toFixed(3)} px`;}
function filter(){filtered=data.filter(r=>!cat.value||r.category===cat.value);rec.replaceChildren();for(const r of filtered){const o=document.createElement('option');o.textContent=`${r.time.toFixed(3)} s | id ${r.id} | ${r.category}`;rec.append(o)}show()}
cat.onchange=filter;rec.onchange=show;document.getElementById('prev').onclick=()=>{rec.selectedIndex=Math.max(0,rec.selectedIndex-1);show()};document.getElementById('next').onclick=()=>{rec.selectedIndex=Math.min(filtered.length-1,rec.selectedIndex+1);show()};filter();
</script></body></html>'''
    doc=doc.replace('SUMMARY',html.escape(json.dumps(summary,indent=2))).replace('CARDS',card_json)
    (out/'index.html').write_text(doc,encoding='utf-8')
    print('Rendered %d snapshots. Open %s'%(len(cards),out/'index.html'))


if __name__=='__main__':
    main()
