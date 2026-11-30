"""Per-run world-Z and optical-depth monitoring for the CR7 IBVS experiment."""
from datetime import datetime,timezone,timedelta
from pathlib import Path
import csv
import json
import shutil
from .config import LOGS
import numpy as np


def summarize_z(folder):
    folder=Path(folder)
    with (folder/'trajectory.csv').open(encoding='utf-8') as f:rows=list(csv.DictReader(f))
    if not rows:return
    source='direct simulator samples at every IBVS control step'
    times=np.array([float(r['time_s']) for r in rows])
    report={'source':source,'samples':len(rows),'scope':'IBVS loop; startup reacquisition excluded',
            'world_Z_is_vertical':True,'depth_is_optical_axis_distance':True}
    for name,column in [('camera_world_z','camera_world_z_m'),('end_world_z','end_world_z_m'),('target_depth','depth_m')]:
        z=np.array([float(r[column]) for r in rows])
        report[name]={'start_m':z[0],'end_m':z[-1],'net_change_mm':(z[-1]-z[0])*1000,
                      'min_m':z.min(),'max_m':z.max(),'range_mm':np.ptp(z)*1000,
                      'max_abs_change_from_start_mm':np.max(np.abs(z-z[0]))*1000}
    (folder/'z_monitor.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    with (folder/'z_monitor.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(['time_s','camera_world_z_m','end_world_z_m','target_depth_m'])
        w.writerows([[r['time_s'],r['camera_world_z_m'],r['end_world_z_m'],r['depth_m']] for r in rows])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(8,6),sharex=True,layout='constrained')
    for column,label in [('camera_world_z_m','Camera world Z'),('end_world_z_m','End link world Z')]:
        z=np.array([float(r[column]) for r in rows]);axes[0].plot(times,(z-z[0])*1000,label=label)
    axes[0].set(ylabel='Vertical change (mm)',title='IBVS Z-direction monitoring');axes[0].legend();axes[0].grid(alpha=.2)
    depth=np.array([float(r['depth_m']) for r in rows]);axes[1].plot(times,(depth-depth[0])*1000,color='#d97706')
    axes[1].set(xlabel='Simulation time (s)',ylabel='Optical depth change (mm)');axes[1].grid(alpha=.2)
    fig.savefig(folder/'z_monitor.png',dpi=150);plt.close(fig)
    print('Z MONITOR: '+', '.join(f"{k}: net {report[k]['net_change_mm']:+.2f} mm, range {report[k]['range_mm']:.2f} mm" for k in ['camera_world_z','end_world_z','target_depth']),flush=True)
    return report


def archive_run(folder,report=None,has_samples=True):
    folder=Path(folder)
    destination=LOGS/'ibvs_runs'/datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S_%f')
    destination.mkdir(parents=True,exist_ok=False)
    # Only current numeric diagnostics; failed runs must not inherit old success images.
    names=['trajectory.csv','z_monitor.csv','z_monitor.json','z_monitor.png'] if has_samples else []
    for name in names:
        if (folder/name).exists():shutil.copy2(folder/name,destination/name)
    if report is not None:
        (destination/'result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    return destination


