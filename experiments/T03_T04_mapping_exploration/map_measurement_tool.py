"""Offline interactive SLAM map ruler. Run in WSL, not Docker."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, TextBox


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', type=int, required=True)
    p.add_argument('--data', type=Path, default=Path(__file__).resolve().parent / 'data')
    a = p.parse_args()
    folder = a.data / f'run_{a.run:02d}'
    with np.load(folder / 'final_map.npz', allow_pickle=False) as z:
        grid = z['grid']; resolution = float(z['resolution'])
    if grid.ndim != 2 or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid occupancy grid or resolution')
    path = a.data / 'geometry_measurements.json'
    store = json.loads(path.read_text()) if path.exists() else {'GROUND_TRUTH_M': {}, 'ENDPOINTS': {}}
    truth = store['GROUND_TRUTH_M']; endpoints = store['ENDPOINTS'].setdefault(str(a.run), {})
    if 'agg' == plt.get_backend().lower():
        raise RuntimeError('No interactive GUI backend. Use WSLg and install python3-tk if necessary.')
    fig, ax = plt.subplots(figsize=(10, 8))
    fig.subplots_adjust(bottom=.24)
    image = np.full(grid.shape,.65); image[(grid>=0)&(grid<=25)] = 1; image[grid>=65] = 0
    ax.imshow(image, cmap='gray', vmin=0, vmax=1, origin='lower', interpolation='nearest')
    ax.set(xlabel='Column (pixel)', ylabel='Row (pixel)', title=f'Run {a.run} | {resolution*100:g} cm/cell — select two points')
    feature = TextBox(fig.add_axes([.19,.145,.22,.045]), 'Feature ', initial='D1')
    actual = TextBox(fig.add_axes([.63,.145,.25,.045]), 'Actual (m) ', initial=str(truth.get('D1','')))
    status = fig.text(.5,.205,'Left-click two points; enter reference distance in metres.',ha='center',fontsize=10)
    save = Button(fig.add_axes([.14,.065,.22,.05]), 'Save measurement')
    reset = Button(fig.add_axes([.39,.065,.18,.05]), 'Clear points')
    delete = Button(fig.add_axes([.60,.065,.25,.05]), 'Delete feature (run)')
    points = []; artists = []
    def message(s):
        status.set_text(s); fig.canvas.draw_idle()
    def redraw():
        for artist in artists: artist.remove()
        artists.clear()
        for key, pts in endpoints.items():
            v = np.array(pts); artists.extend(ax.plot(v[:,0],v[:,1],'.-',linewidth=1.5))
            artists.append(ax.annotate(key,v.mean(axis=0),fontsize=10))
        if points:
            v=np.array(points); artists.extend(ax.plot(v[:,0],v[:,1],'o--',color='tab:red',linewidth=2))
        fig.canvas.draw_idle()
    def click(event):
        if event.inaxes != ax or event.button != 1 or event.xdata is None: return
        toolbar = getattr(fig.canvas,'toolbar',None)
        if toolbar and toolbar.mode: return
        x,y = int(round(event.xdata)),int(round(event.ydata))
        if not (0<=x<grid.shape[1] and 0<=y<grid.shape[0]): return
        if len(points)==2: points.clear()
        points.append([x,y]); redraw()
        if len(points)==2:
            distance=math.dist(*points)*resolution
            message(f'Map distance: {distance:.3f} m ({distance*100:.1f} cm). Enter actual distance and save.')
        else: message('Select the second point.')
    def persist():
        tmp=path.with_suffix('.tmp'); tmp.write_text(json.dumps(store,indent=2)); tmp.replace(path)
    def on_save(_):
        key=feature.text.strip()
        try: value=float(actual.text.strip().replace(',','.'))
        except ValueError: message('Enter a valid reference distance in metres.'); return
        if not key or len(points)!=2 or not math.isfinite(value) or value<=0 or points[0]==points[1]:
            message('Need a feature ID, two distinct points and a positive reference distance.'); return
        if key in truth and not math.isclose(value,truth[key],rel_tol=0,abs_tol=1e-9):
            message(f'{key} already has reference {truth[key]:g} m. Use the same value or a new ID.'); return
        truth[key]=value; endpoints[key]=[pt[:] for pt in points]; persist()
        d=math.dist(*points)*resolution; points.clear(); redraw()
        message(f'Saved {key}: map {d:.3f} m | reference {value:.3f} m | error {(d-value)*100:+.2f} cm')
    def on_reset(_):
        points.clear(); redraw(); message('Select two new points.')
    def on_delete(_):
        key=feature.text.strip()
        if key in endpoints:
            del endpoints[key]
            if not any(key in v for v in store['ENDPOINTS'].values()): truth.pop(key,None)
            persist(); redraw(); message(f'Deleted {key} for run {a.run}.')
        else: message('Feature not saved for this run.')
    def on_feature(key):
        actual.set_val(str(truth.get(key.strip(),'')))
    feature.on_submit(on_feature); save.on_clicked(on_save); reset.on_clicked(on_reset); delete.on_clicked(on_delete)
    fig.canvas.mpl_connect('button_press_event',click); redraw(); plt.show()

if __name__ == '__main__': main()
