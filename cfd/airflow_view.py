"""Shows the solved cooling airflow in the workbench: `python cfd/airflow_view.py` after `run_v51_cad_hose_cfd.py`.

Follows the air through the solved field from the hose to past the bed, and writes views/airflow.values.json. Needs vtk and fast_simplification.
"""
import base64, json, math, shutil
from pathlib import Path
import fast_simplification as fs, numpy as np, trimesh, vtk
from vtk.util.numpy_support import vtk_to_numpy as arr
from env_core import views
from env_core.backends import run_in_docker

R = Path(__file__).resolve().parents[1]; CASE = R / 'cfd/case_v51_cad_hose'; GEO = R / 'cfd/geom'
S = json.loads((R / 'cfd/v51_results/cfd_v51_summary.json').read_text()); M, Q = S['meta'], S['results']
UP = Q['ws7040_q_op_ls'] / Q['q_sim_ls']     # solved at one flow, shown at the flow the fan settles on
STEP, N, LAST = 1.5e-4, 240, .022             # seconds of real time between points on a path, how many paths, and when to stop

DICT = """streamlines
{{
    type streamLine; libs (fieldFunctionObjects); writeControl writeTime; setFormat vtk; U U; fields (U p);
    direction forward; lifeTime 20000; nSubCycle 6; cloud particleTracks; interpolationScheme cellPoint;
    seedSampleSet {{ type cloud; axis x; points ({pts}); }}
}}
"""

def paths():
    """OpenFOAM follows the air itself: other readers get its many-sided cells wrong."""
    c = np.array(M['inlet_center_mm']) / 1e3; rng = np.random.default_rng(1); rad = M['inlet_dia_mm'] / 2e3 * .9; P = []
    while len(P) < N:
        a, b = rng.uniform(-1, 1, 2)
        if a*a + b*b < 1: P.append(c + rad * np.array([a, b, 0]) - np.array([0, 0, .0015]))
    f = CASE / 'system/streamlines'; f.write_text(DICT.format(pts=' '.join('(%.6f %.6f %.6f)' % tuple(p) for p in P)))
    out = CASE / 'postProcessing/sets/streamlines'; shutil.rmtree(out, ignore_errors=True)
    log = run_in_docker('postProcess -func streamlines -latestTime > log.streamlines 2>&1; tail -20 log.streamlines', CASE).stdout
    v = sorted(out.rglob('*.vt[kp]')); assert v, log
    r = vtk.vtkXMLPolyDataReader() if v[0].suffix == '.vtp' else vtk.vtkPolyDataReader(); r.SetFileName(str(v[0])); getattr(r, 'ReadAllVectorsOn', lambda: 0)(); r.Update(); o = r.GetOutput()
    X = arr(o.GetPoints().GetData()).astype(float) * 1e3; U = np.linalg.norm(arr(o.GetPointData().GetArray('U')), axis=1); res = []; ids = vtk.vtkIdList(); L = o.GetLines(); L.InitTraversal()
    while L.GetNextCell(ids):
        i = np.array([ids.GetId(k) for k in range(ids.GetNumberOfIds())])
        if len(i) < 8: continue
        d = np.linalg.norm(np.diff(X[i], axis=0), axis=1) / 1e3; dt = d / np.maximum((U[i][1:] + U[i][:-1]) / 2, .05); t = np.concatenate([[0], np.cumsum(dt)]); t, k = np.unique(t, return_index=True); i = i[k]
        s = np.arange(0, min(t[-1], LAST), STEP); res.append((np.stack([np.interp(s, t, X[i, q]) for q in range(3)], 1), np.interp(s, t, U[i]) * UP))
    return res

def wall(name, n):
    m = trimesh.load(GEO / f"{M['case_tag']}_{name}.stl"); v, f = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_count=n) if len(m.faces) > n else (m.vertices, m.faces)
    return trimesh.Trimesh(v, f, process=True)

if __name__ == '__main__':
    b64 = lambda a, t: base64.b64encode(np.ascontiguousarray(np.asarray(a).astype(t)).tobytes()).decode()
    L = paths(); past = [p for p, u in L if p[-1, 2] < 60]; print(len(L), 'paths,', len(past), 'reach the nozzle,', sum(len(p) for p, _ in L), 'points, fastest', max(u.max() for _, u in L).round(1))
    lo = min(p[:, 2].min() for p, _ in L); print('lowest', lo.round(2), 'bounds', np.concatenate([p for p, _ in L]).min(0), np.concatenate([p for p, _ in L]).max(0))
    W = {}
    for k, n in dict(hose=1600, upper=9000, mono=16000, noz=9000).items():
        m = wall(k, n); a = m.face_adjacency_angles > math.radians(35); W[k] = dict(v=b64((m.vertices * 50).round(), np.int16), t=b64(m.faces, np.uint16), e=b64(m.face_adjacency_edges[a], np.uint16)); assert len(m.vertices) < 65536; print(k, len(m.faces), a.sum())
    items = {'flow': dict(paths=dict(n=[len(p) for p, _ in L], p=b64((np.concatenate([p for p, _ in L]) * 50).round(), np.int16), u=b64(np.concatenate([u for _, u in L]).clip(0, 75) * 3.4, np.uint8), step=STEP / UP), walls=W,
        op=dict(q=Q['ws7040_q_op_ls'], cfm=Q['ws7040_q_op_cfm'], p=Q['ws7040_p_op_pa'], chain=Q['dp_chain_at_op_pa'], left=Q['v_cheek_l_op_ms'], right=Q['v_cheek_r_op_ms'], uneven=Q['lr_imbalance_pct'], bead=Q['v_bead_op_ms'], cells=Q['n_cells']),
        fan=dict(p0=6800., q0=3.47), k=Q['ws7040_p_op_pa'] / Q['ws7040_q_op_ls']**2)}
    rho = 1.18; vin = Q['ws7040_q_op_ls'] / 1e3 / M['inlet_area_m2']; top = math.sqrt(2 * (Q['dp_chain_at_op_pa'] + rho * vin**2 / 2) / rho); jet = (Q['v_cheek_l_op_ms'] + Q['v_cheek_r_op_ms']) / 2
    method = dict(solver='OpenFOAM, simpleFoam', analysis='Steady airflow, not compressible, k-omega SST turbulence', mesh=f"{Q['n_cells']:,} cells, fitted to the real CAD of the hose, both crossing parts and the nozzle", loads=f"Air goes in at the hose at {Q['q_sim_ls']} L/s. Speeds are then scaled to the {Q['ws7040_q_op_ls']} L/s the fan settles at", held='Open air round the nozzle, bed 18 mm up', assumes='Smooth walls and no leaks at the bolted joints. The rest of the hose and the Y-split are one typical loss, not solved', accuracy='No finer mesh has been tried, so treat speeds as good to 10 or 15% at best')
    hand = [dict(what='Fastest the jets could be', by_hand=round(top, 1), solved=round(jet, 1), unit='m/s', how='√(2 × (pressure + ½ρv²) ÷ ρ), as if nothing were lost', note=f'The real jets reach {100 * jet / top:.0f}% of it. The rest goes to friction and bends')]
    p = views.write_values(R, 'airflow', items, uses=['cad/parts/' + f for f in ('01_crossing_upper_pacf.sc', '01_crossing_lower_pacf.sc', '00_ref_chc_xl.sc')] + ['cfd/v51_results/cfd_v51_summary.json'], made_by='cfd/airflow_view.py', method=method, hand=hand)
    p.write_text(json.dumps(json.loads(p.read_text()), separators=(',', ':'), ensure_ascii=False)); print(p.stat().st_size / 1e6, 'MB', vin, top, jet)
