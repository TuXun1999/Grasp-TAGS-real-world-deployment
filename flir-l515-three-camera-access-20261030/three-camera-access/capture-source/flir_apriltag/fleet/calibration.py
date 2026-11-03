"""Training-only camera graph/continuous trajectory fitting, sealed validation."""
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import time
import uuid
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation,RotationSpline
from .common import ROOT,atomic_json,digest,capture_profile
from .geometry import Camera,inverse,transform,vector,mean_transform,log,normalize_calibration
from flir_apriltag.charuco import load_board,observation_points,coverage,similar_observation


def progress(run, stage, **details):
    state=dict(stage=stage,updated_ns=time.time_ns(),**details)
    atomic_json(Path(run)/'solve-status.json',state)
    print(json.dumps(dict(state='calibration_solving',**state)),flush=True)


def read_rows(run,phase,transition_ns=None,keyframes=True):
    """The caller does not request validation until candidate hash is frozen."""
    rows=[]
    for file in Path(run).glob('hosts/*/records/*/frames.jsonl'):
        for line in file.read_text().splitlines():
            row=json.loads(line)
            if row['phase']!=phase or not row.get('board') or (keyframes and not row.get('keyframe')) or not row.get('transition_margin_ok'):continue
            if transition_ns and abs(row['frame']['capture_ns']-transition_ns)<2e9:continue
            path=file.parent/row['keyframe'] if row.get('keyframe') else None
            if path is not None and (not path.exists() or digest(path)!=row['board']['image_sha256']):raise ValueError('Calibration keyframe hash mismatch')
            rows.append(row|dict(image_path=str(path)))
    return rows


def unique_views(rows):
    chosen=[]
    for r in rows:
        if r.get('board') and len(r['board']['ids'])>=8 and not any(similar_observation(r['board'],p['board']) for p in chosen):chosen.append(r)
    return chosen


def fit_intrinsics(rows,original,board):
    usable=[];excluded=[]
    for row in rows:
        try:observation_points(row['board'],board);usable.append(row)
        except ValueError as exc:excluded.append(dict(frame_id=row['frame']['frame_id'],reason=str(exc)))
    rows=unique_views(usable);model=original['model'];size=original['image_size']
    if len(rows)<25:raise ValueError('Need25 diverse training views')
    cov=coverage([r['board'] for r in rows],size)
    if cov['span_xy'][0]<.65 or cov['span_xy'][1]<.5 or len(cov['grid_cells'])<8:raise ValueError('Insufficient intrinsic image coverage')
    pairs=[observation_points(r['board'],board) for r in rows]
    objects=[p[0] for p in pairs];pixels=[p[1] for p in pairs]
    if model=='fisheye':
        rms,k,d,rs,ts=cv2.fisheye.calibrate([o.reshape(-1,1,3) for o in objects],[p.reshape(-1,1,2) for p in pixels],tuple(size),None,None,
            flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC|cv2.fisheye.CALIB_CHECK_COND|cv2.fisheye.CALIB_FIX_SKEW)
    else:
        rms,k,d,rs,ts=cv2.calibrateCamera([o.astype(np.float32) for o in objects],[p.astype(np.float32) for p in pixels],tuple(size),None,None,
            flags=cv2.CALIB_RATIONAL_MODEL if model=='rational' else 0)
        d=d.ravel()[:8 if model=='rational' else 5]
    normals=np.stack([cv2.Rodrigues(a)[0][:,2] for a in rs])
    spread=float(np.arccos(np.clip(normals@normals.T,-1,1)).max())
    candidate=dict(model='fisheye' if model=='fisheye' else 'rational' if model=='rational' else 'pinhole',K=k.tolist(),distortion=d.ravel().tolist(),image_size=size,
        training_rms_px=float(rms),coverage=cov,training_views=len(rows),normal_spread_deg=float(np.rad2deg(spread)),excluded_training_views=excluded)
    if not np.isfinite(k).all() or not np.isfinite(d).all():raise ValueError('Nonfinite intrinsic fit')
    candidate['training_passed']=bool(rms<=1 and spread>=np.deg2rad(15) and 0<k[0,2]<size[0] and 0<k[1,2]<size[1])
    return candidate


def board_poses(rows,intrinsics,board,allow_ambiguous=False):
    result=[]
    for row in rows:
        if row['frame']['camera'] not in intrinsics:continue
        try:
            points,pixels=observation_points(row['board'],board);cam=Camera(intrinsics[row['frame']['camera']]);poses=cam.pose(points,pixels)
            if not poses or poses[0]['rms_px']>2:continue
            if not allow_ambiguous and len(poses)>1 and poses[1]['rms_px']-poses[0]['rms_px']<.1:continue
            result.append(row|dict(T_camera_board=poses[0]['T_camera_target'],rms_px=poses[0]['rms_px']))
        except (ValueError,cv2.error):continue
    return result


def edge_samples(poses,window=.04):
    groups=defaultdict(list)
    for r in poses:groups[r['frame']['camera']].append(r)
    from bisect import bisect_left,bisect_right
    for group in groups.values():group.sort(key=lambda r:r['frame']['capture_ns'])
    edges={}
    for a in groups:
        for b in groups:
            if a>=b:continue
            pairs=[];used=set();times=[y['frame']['capture_ns'] for y in groups[b]]
            for x in groups[a]:
                t=x['frame']['capture_ns'];lo=bisect_left(times,t-window*1e9);hi=bisect_right(times,t+window*1e9)
                options=[y for y in groups[b][lo:hi] if y['frame']['frame_id'] not in used]
                if not options:continue
                y=min(options,key=lambda y:abs(x['frame']['capture_ns']-y['frame']['capture_ns']));used.add(y['frame']['frame_id'])
                pairs.append((x,y,np.array(x['T_camera_board'])@inverse(np.array(y['T_camera_board']))))
            if pairs:edges[a,b]=pairs
    return edges


def initial_graph(poses,reference,pilot=False):
    edges=edge_samples(poses,.25 if pilot else .08);transforms={reference:np.eye(4)}
    while True:
        before=len(transforms)
        for (a,b),pairs in edges.items():
            t=mean_transform([p[2] for p in pairs])
            if a in transforms and b not in transforms:transforms[b]=transforms[a]@t
            if b in transforms and a not in transforms:transforms[a]=transforms[b]@inverse(t)
        if len(transforms)==before:break
    return transforms,edges


def continuous_fit(poses,intrinsics,board,initial,reference,cpu_temperature_limit_c=None):
    """Joint cubic SE(3) board trajectory, camera poses and residual time offsets."""
    groups=defaultdict(list)
    for r in poses:
        if r['frame']['camera'] in initial:groups[r['frame']['camera']].append(r)
    rows=[]
    for group in groups.values():
        group.sort(key=lambda r:r['frame']['capture_ns'])
        rows.extend(group[i] for i in np.unique(np.linspace(0,len(group)-1,min(300,len(group))).astype(int)))
    names=[n for n in initial if n!=reference]
    start=min(r['frame']['capture_ns'] for r in rows);end=max(r['frame']['capture_ns'] for r in rows)
    duration=(end-start)/1e9
    if duration<2:raise ValueError('Need motion across at least2seconds')
    step=max(.1,duration/min(150,max(4,len(rows)//4)));knots=np.linspace(0,duration,max(4,int(duration/step)+1));step=float(knots[1]-knots[0])
    # Training-only board pose initialization in the reference camera coordinates.
    measured=sorted([( (r['frame']['capture_ns']-start)/1e9,initial[r['frame']['camera']]@np.array(r['T_camera_board'])) for r in rows],key=lambda x:x[0])
    board0=[min(measured,key=lambda x:abs(x[0]-t))[1] for t in knots]
    x0=np.r_[np.concatenate([vector(initial[n]) for n in names]),np.zeros(len(names)),np.concatenate([vector(t) for t in board0])]
    nc=6*len(names);nt=len(names)
    def unpack(x):
        cameras={reference:np.eye(4)}|{n:transform(x[6*i:6*i+6]) for i,n in enumerate(names)}
        offsets={reference:0.}|{n:x[nc+i] for i,n in enumerate(names)}
        vectors=x[nc+nt:].reshape(-1,6);rotations=[transform(v)[:3,:3] for v in vectors]
        def pose_at(t):
            segment=int(np.floor(t/step));u=(t-segment*step)/step
            indices=np.clip(np.arange(segment-1,segment+3),0,len(knots)-1)
            b=np.array([(1-u)**3,3*u**3-6*u*u+4,-3*u**3+3*u*u+3*u+1,u**3])/6
            position=b@vectors[indices,:3];r=[rotations[i] for i in indices]
            rotation=r[0]@transform(np.r_[np.zeros(3),(1-b[0])*log(r[0].T@r[1])])[:3,:3]
            rotation=rotation@transform(np.r_[np.zeros(3),(b[2]+b[3])*log(r[1].T@r[2])])[:3,:3]
            rotation=rotation@transform(np.r_[np.zeros(3),b[3]*log(r[2].T@r[3])])[:3,:3]
            tb=np.eye(4);tb[:3,:3]=rotation;tb[:3,3]=position;return tb
        return cameras,offsets,pose_at,vectors
    models={n:Camera(c) for n,c in intrinsics.items()};objects=board.getChessboardCorners().astype(float)
    def residual(x):
        cams,offsets,pose_at,vectors=unpack(x);errors=[]
        for r in rows:
            name=r['frame']['camera'];t=(r['frame']['capture_ns']-start)/1e9+offsets[name]
            tb=pose_at(t)
            points=objects[r['board']['ids']];prediction=models[name].project(points,inverse(cams[name])@tb)
            errors.extend((prediction-np.array(r['board']['corners'])).ravel())
        # Smooth trajectory acceleration and bounded time corrections; no validation inputs.
        errors.extend((np.diff(vectors[:,:3],n=2,axis=0)*(.02/step**2)).ravel());errors.extend(x[nc:nc+nt]/.25)
        return np.asarray(errors)
    # Sparse pattern avoids a dense solve over the trajectory; finite differences share spline support conservatively.
    from scipy.sparse import lil_matrix
    count=sum(2*len(r['board']['ids']) for r in rows);pattern=lil_matrix((count+3*(len(knots)-2)+nt,len(x0)),dtype=int);idx=0
    for r in rows:
        m=2*len(r['board']['ids']);name=r['frame']['camera']
        if name!=reference:
            i=names.index(name);pattern[idx:idx+m,6*i:6*i+6]=1;pattern[idx:idx+m,nc+i]=1
        t=(r['frame']['capture_ns']-start)/1e9
        lower_segment=int(np.floor((t-.25)/step));upper_segment=int(np.floor((t+.25)/step))
        controls=range(max(0,lower_segment-1),min(len(knots),upper_segment+3))
        for control in controls:pattern[idx:idx+m,nc+nt+6*control:nc+nt+6*control+6]=1
        idx+=m
    for j in range(len(knots)-2):
        for k in range(j,j+3):pattern[idx+3*j:idx+3*j+3,nc+nt+6*k:nc+nt+6*k+3]=1
    for i in range(nt):pattern[idx+3*(len(knots)-2)+i,nc+i]=1
    lower=np.full(len(x0),-np.inf);upper=-lower;lower[nc:nc+nt]=-.25;upper[nc:nc+nt]=.25
    started=time.monotonic();original_residual=residual
    def bounded_residual(x):
        from .source import enforce_cpu_temperature
        if time.monotonic()-started>600:raise RuntimeError('Calibration solve exceeded600s')
        enforce_cpu_temperature({'cpu_temperature_limit_c':cpu_temperature_limit_c},'Calibration solve')
        return original_residual(x)
    options=dict(bounds=(lower,upper),loss='huber',f_scale=2,max_nfev=150,x_scale='jac')
    if len(x0)<=180:
        fit=least_squares(bounded_residual,x0,**options)
    else:
        fit=least_squares(bounded_residual,x0,jac_sparsity=pattern.tocsr(),tr_options={'atol':1e-8,'btol':1e-8,'maxiter':2000},**options)
    cams,offsets,pose_at,vectors=unpack(fit.x);jac=fit.jac
    from scipy.sparse import eye as sparse_eye,csr_matrix
    from scipy.sparse.linalg import splu
    jac=csr_matrix(jac);information=(jac.T@jac).tocsc();factor=splu(information+sparse_eye(len(x0),format='csc')*1e-9)
    columns=np.zeros((len(x0),nc+nt));columns[:nc+nt]=np.eye(nc+nt)
    covariance=factor.solve(columns)[:nc+nt]*max(1,float(np.mean(fit.fun**2)))
    # A flat time direction has high marginal uncertainty rather than a pseudoinverse zero.
    minimum_pivot=float(np.min(np.abs(factor.U.diagonal())));motion=np.ptp(vectors[:,:3],axis=0)
    timing={reference:dict(offset_s=0.,sigma_s=.004,validated=False)}
    for i,n in enumerate(names):
        col=nc+i;column=jac[:,col];info=float(np.sqrt(column.multiply(column).sum()));sigma=float(np.sqrt(max(0,covariance[col,col])))
        timing[n]=dict(offset_s=float(offsets[n]),sigma_s=max(sigma,.001),observable=bool(info>20 and np.linalg.norm(motion)>.15 and abs(offsets[n])<.245),validated=False)
    fullcov=np.zeros((6*len(cams),6*len(cams)));order=list(cams)
    for i,a in enumerate(names):
        for j,b in enumerate(names):fullcov[6*order.index(a):6*order.index(a)+6,6*order.index(b):6*order.index(b)+6]=covariance[6*i:6*i+6,6*j:6*j+6]
    return cams,timing,fullcov,dict(success=bool(fit.success),cost=float(fit.cost),optimality=float(fit.optimality),training_observations=len(rows),trajectory_step_s=step,
        minimum_information_pivot=minimum_pivot,reference_capture_origin_ns=start,trajectory_knots=knots.tolist(),trajectory_parameters=fit.x[nc+nt:].reshape(-1,6).tolist())


def report(run,bundle,validation):
    import html
    run=Path(run);atomic_json(run/'validation.json',validation)
    cameras=bundle['cameras'];positions={n:np.array(c['T_reference_camera'])[:3,3] for n,c in cameras.items()}
    extent=max([1.]+[float(np.max(np.abs(p[:2]))) for p in positions.values()]);scale=170/extent
    graph=['<svg viewBox="0 0 1000 430" style="width:100%;background:#edf2f6" xmlns="http://www.w3.org/2000/svg">']
    graph.append('<text x="25" y="25">Camera centres in reference optical X/Y; translations in metres</text>')
    for n,p in positions.items():
        x,y=500+p[0]*scale,210+p[1]*scale
        graph.append(f'<line x1="500" y1="210" x2="{x}" y2="{y}" stroke="#abc"/><circle cx="{x}" cy="{y}" r="6" fill="#185886"/><text x="{x+8}" y="{y-8}">{html.escape(n)} Z={p[2]:.3f}</text>')
    graph.append('</svg>');(run/'camera-graph.svg').write_text(''.join(graph))
    tiles=[]
    for folder in sorted((run/'hosts').glob('*/records/*')):
        files=list(folder.glob('training-*.png'));image=cv2.imread(str(files[0])) if files else None;label=folder.name+' | native keyframe'
        reviews=list(folder.glob('training.avi'))+list(folder.glob('review.avi'))
        if image is None and reviews:
            video=cv2.VideoCapture(str(reviews[0]));ok,image=video.read();video.release();label=folder.name+' | resized review only'
            if not ok:image=None
        if image is not None:
            tile=cv2.resize(image,(480,270));cv2.rectangle(tile,(0,0),(480,28),(12,20,30),-1);cv2.putText(tile,label,(10,20),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1);tiles.append(tile)
    if tiles:
        while len(tiles)%3:tiles.append(np.zeros_like(tiles[0]))
        sheet=np.vstack([np.hstack(tiles[i:i+3]) for i in range(0,len(tiles),3)]);cv2.imwrite(str(run/'inspection.jpg'),sheet)
    safe=html.escape(json.dumps(dict(calibration=bundle,validation=validation),indent=2))
    (run/'report.html').write_text('<!doctype html><meta charset="utf-8"><title>Fleet calibration report</title><style>body{font:15px system-ui;max-width:1200px;margin:30px auto;background:#f7f9fb;color:#142536}pre{white-space:pre-wrap}img{max-width:100%}</style><h1>Fleet calibration · '+html.escape(bundle['status'])+'</h1><p>Reference '+html.escape(bundle['reference'])+' · accepted='+str(bundle['accepted'])+'</p><img src="camera-graph.svg"><img src="inspection.jpg"><details><summary>Calibration, provenance and validation</summary><pre>'+safe+'</pre></details>')


def solve(run,cfg,mode='extrinsics',reference='flir-12mp',pilot=False):
    progress(run,'loading_training',mode=mode,reference=reference)
    run=Path(run);_,board=load_board(run/'board.json' if (run/'board.json').exists() else ROOT/cfg['board'])
    phases=json.loads((run/'phases.json').read_text()) if (run/'phases.json').exists() else []
    boundary=next((p['t_ns'] for p in phases if p['phase']=='validation'),None)
    train=read_rows(run,'training',boundary);intrinsics={n:c['intrinsics'] for n,c in cfg['cameras'].items()};intrinsic_results={};failures={}
    if not train:raise ValueError('No eligible training keyframes; raw recordings preserved')
    if mode in ('intrinsics','both'):
        for n in cfg['cameras']:
            progress(run,'intrinsics',camera=n)
            try:intrinsic_results[n]=fit_intrinsics([r for r in train if r['frame']['camera']==n],intrinsics[n],board);intrinsics[n]=intrinsic_results[n]
            except Exception as e:failures[n]=str(e);progress(run,'intrinsics_failed',camera=n,error=str(e))
    progress(run,'training_board_poses',intrinsic_failures=failures)
    dense_train=read_rows(run,'training',boundary,keyframes=False)
    # Dense identified corners are retained derived inputs for temporal fitting.
    poses=board_poses(dense_train,intrinsics,board,pilot)
    initial,edges=({}, {}) if mode=='intrinsics' else initial_graph(poses,reference,pilot)
    if reference not in {p['frame']['camera'] for p in poses} and mode!='intrinsics':raise ValueError('Reference camera cannot see board; training data preserved')
    timing={n:dict(offset_s=0.,sigma_s=1.,validated=False) for n in initial};cov=np.eye(6*len(initial))*.05**2;fit_result={}
    transforms=initial
    if not pilot and mode!='intrinsics':
        progress(run,'joint_extrinsics_timing',connected_cameras=list(initial))
        transforms,timing,cov,fit_result=continuous_fit(poses,intrinsics,board,initial,reference,
            cpu_temperature_limit_c=cfg.get('cpu_temperature_limit_c'))
    for n,t in timing.items():
        source_rows=[r for r in poses if r['frame']['camera']==n]
        if source_rows:
            t['profile']=capture_profile(source_rows[0]['frame'])
            t['exposure_us_range']=[min(r['frame']['exposure_us'] for r in source_rows),max(r['frame']['exposure_us'] for r in source_rows)]
    cameras={n:dict(intrinsics=intrinsics[n],intrinsics_id=hashlib.sha256(json.dumps(intrinsics[n],sort_keys=True).encode()).hexdigest() if n in intrinsic_results else cfg['cameras'][n]['intrinsics_id'],
        T_reference_camera=t.tolist(),corner_sigma_px=1.) for n,t in transforms.items()}
    candidate=dict(schema=1,id=uuid.uuid4().hex,accepted=False,status='SINGLE_SAMPLE_PROVISIONAL' if pilot else 'FROZEN_CANDIDATE',reference=reference,
        cameras=cameras,extrinsic_covariance=cov.tolist(),timing=timing,mode=mode,intrinsic_results=intrinsic_results,training_failures=failures,
        disconnected_cameras=sorted(set(cfg['cameras'])-set(transforms)),fit=fit_result,
        training_keyframes=[dict(path=r['image_path'],sha256=r['board']['image_sha256']) for r in train],world_alignment=None)
    candidate_path=run/'candidate.json'
    if candidate_path.exists():raise ValueError('Candidate already frozen; use a new analysis directory to refit')
    atomic_json(candidate_path,candidate);atomic_json(run/'candidate-freeze.json',dict(sha256=digest(candidate_path),frozen_ns=time.monotonic_ns(),selection='training only'))
    # This is the first read of held-out observations.
    progress(run,'held_out_validation')
    val=read_rows(run,'validation',boundary);validation=dict(pilot=pilot,checks={},cameras={},edges={},metric_accuracy_verified=False)
    train_hash={r['board']['image_sha256'] for r in train};validation['checks']['no_image_leakage']=all(r['board']['image_sha256'] not in train_hash for r in val)
    for n in cfg['cameras']:
        rows=unique_views([r for r in val if r['frame']['camera']==n]);errors=[]
        for r in rows:
            points,pixels=observation_points(r['board'],board);solutions=Camera(intrinsics[n]).pose(points,pixels)
            errors.append(solutions[0]['rms_px'] if solutions else 1e6)
        distinct=not any(similar_observation(v['board'],t['board']) for v in rows for t in train if t['frame']['camera']==n)
        passed=len(rows)>=10 and bool(errors) and max(errors)<=1.5 and distinct and (n not in intrinsic_results or intrinsic_results[n]['training_passed'])
        validation['cameras'][n]=dict(views=len(rows),rms_px=errors,distinct_from_training=distinct,intrinsics_passed=passed)
    dense_val=read_rows(run,'validation',boundary,keyframes=False)
    vp=board_poses(dense_val,intrinsics,board);ve=edge_samples(vp);te=edge_samples(poses)
    passing_edges=[]
    def distinct_pairs(pairs):
        selected=[]
        for pair in pairs:
            if not any(similar_observation(pair[0]['board'],p[0]['board']) for p in selected):selected.append(pair)
        return selected
    for (a,b),pairs in ve.items():
        if a not in transforms or b not in transforms:continue
        expected=inverse(transforms[a])@transforms[b];deltas=[inverse(expected)@p[2] for p in pairs]
        tr=[float(np.linalg.norm(d[:3,3])) for d in deltas];rr=[float(np.rad2deg(np.linalg.norm(log(d[:3,:3])))) for d in deltas]
        training_groups=len(distinct_pairs(te.get((a,b),[])))
        validation_groups=len(distinct_pairs(pairs))
        count=training_groups;passed=count>=12 and validation_groups>=5 and np.percentile(tr,95)<=.02 and np.percentile(rr,95)<=3
        validation['edges'][a+'::'+b]=dict(training_groups=count,validation_groups=validation_groups,translation_m=tr,rotation_deg=rr,passed=bool(passed))
        if passed:passing_edges.append((a,b))
    reached={reference}
    while True:
        before=len(reached)
        for a,b in passing_edges:
            if a in reached:reached.add(b)
            if b in reached:reached.add(a)
        if len(reached)==before:break
    validation['checks']['connected_validated_graph']=set(cfg['cameras'])<=reached
    validation['checks']['not_single_sample']=not pilot
    validation['checks']['independent_validation_positions']=bool(val) and all(v['distinct_from_training'] for v in validation['cameras'].values())
    validation['checks']['intrinsics']=(not failures and len(intrinsic_results)==len(cfg['cameras']) and all(v['intrinsics_passed'] for v in validation['cameras'].values())) if mode in ('intrinsics','both') else True
    validation['checks']['fit_converged']=bool(fit_result.get('success')) if mode!='intrinsics' else True
    validation['checks']['camera_graph']=not candidate['disconnected_cameras'] if mode!='intrinsics' else True
    if mode=='intrinsics':validation['checks']['connected_validated_graph']=True
    accepted=all(validation['checks'].values())
    timing_checks=validate_timing(vp,transforms,timing,reference) if not pilot and mode!='intrinsics' else {}
    validation['timing']=timing_checks
    for n,check in timing_checks.items():
        timing[n]=dict(timing[n],validated=check['passed'],sigma_s=max(timing[n].get('sigma_s',1),check.get('residual_p95_s',1))+check.get('reference_bound_s',0))
    final=candidate|dict(timing=timing,accepted=accepted,status='VALIDATED_REPROJECTION_AND_VIEW_CONSISTENCY' if accepted else candidate['status'],candidate_sha256=digest(candidate_path),validation=validation)
    # Dynamic timing remains disabled until its independent held-out motion check is present.
    atomic_json(run/'calibration.json',final);report(run,final,validation)
    progress(run,'complete',accepted=accepted,status=final['status'])
    return final


def activate(run,destination):
    run=Path(run);bundle=json.loads((run/'calibration.json').read_text());freeze=json.loads((run/'candidate-freeze.json').read_text())
    if digest(run/'candidate.json')!=freeze['sha256'] or bundle['candidate_sha256']!=freeze['sha256']:raise ValueError('Frozen calibration identity mismatch')
    frozen=json.loads((run/'candidate.json').read_text())
    for key in ['id','reference','mode','cameras','extrinsic_covariance','intrinsic_results']:
        if bundle.get(key)!=frozen.get(key):raise ValueError('Calibration geometry changed after training freeze: '+key)
    for name,entry in frozen.get('timing',{}).items():
        if bundle.get('timing',{}).get(name,{}).get('offset_s')!=entry.get('offset_s'):raise ValueError('Timing offset changed after training freeze')
    if not bundle['accepted'] or not all(bundle['validation']['checks'].values()):raise ValueError('Calibration is not validated')
    destination=Path(destination)
    if bundle['mode']=='intrinsics':
        destination=destination.with_name('fleet-intrinsics-active.json')
        bundle=dict(id=bundle['id'],activation_epoch=uuid.uuid4().hex,cameras={n:dict(intrinsics=c,intrinsics_id=hashlib.sha256(json.dumps(c,sort_keys=True).encode()).hexdigest()) for n,c in bundle['intrinsic_results'].items()})
    if destination.exists():
        backup=destination.with_name(destination.name+'.'+str(time.time_ns())+'.previous');backup.write_bytes(destination.read_bytes())
    bundle['activation_epoch']=uuid.uuid4().hex;atomic_json(destination,bundle);return bundle['activation_epoch']


def validate_timing(poses,transforms,timing,reference):
    """Held-out trajectory agreement tests frozen offsets; never adjusts them."""
    groups=defaultdict(list)
    for r in poses:
        n=r['frame']['camera']
        if n in transforms:
            t=r['frame']['capture_ns']/1e9+timing[n]['offset_s']
            tb=transforms[n]@np.array(r['T_camera_board']);groups[n].append((t,tb[:3,3]))
    result={n:dict(passed=False,reason='insufficient_held_out_motion') for n in transforms}
    if reference not in groups:return result
    ref=sorted(groups[reference],key=lambda x:x[0]);times=np.array([r[0] for r in ref]);points=np.array([r[1] for r in ref])
    unique=np.r_[True,np.diff(times)>1e-6];times=times[unique];points=points[unique]
    if len(times)<10 or np.linalg.norm(np.ptp(points,axis=0))<.15:return result
    spline=CubicSpline(times,points)
    for n,rows in groups.items():
        if n==reference:continue
        residuals=[]
        for t,p in rows:
            if not times[0]<t<times[-1]:continue
            i=np.searchsorted(times,t)
            if times[i]-times[i-1]>.2:continue
            velocity=spline(t,1);speed=np.linalg.norm(velocity)
            if speed<.15:continue
            delta=p-spline(t);residuals.append(float(abs(delta@velocity)/(speed*speed)))
        p95=float(np.percentile(residuals,95)) if residuals else 1.
        result[n]=dict(passed=bool(len(residuals)>=10 and p95<=.005 and timing[n].get('observable',False)),samples=len(residuals),residual_p95_s=p95,reason='held_out_frozen_offset_check')
    reference_rows=[r for r in poses if r['frame']['camera']==reference]
    reference_bound=max((r['frame'].get('time_sigma_ns',1e9)/1e9 for r in reference_rows),default=1.)
    modelled=all(r['frame'].get('native',{}).get('timestamp_model')=='scheduled_exposure_midpoint' for r in reference_rows)
    if modelled and reference_bound<=.005 and any(v['passed'] for v in result.values()):
        result[reference]=dict(passed=True,samples=len(ref),residual_p95_s=reference_bound,reason='scheduled_midpoint_model_and_latch_bounds')
    for n in result:
        if n!=reference:
            result[n]['reference_bound_s']=reference_bound
            rolling_bound=max((r['frame'].get('rolling_shutter_bound_ns',1e9)/1e9 for r in poses if r['frame']['camera']==n),default=1.)
            result[n]['rolling_shutter_bound_s']=rolling_bound
            result[n]['passed']=bool(result[n]['passed'] and modelled and max(rolling_bound,reference_bound+max(timing[n].get('sigma_s',1),result[n].get('residual_p95_s',1)))<=.005)
    return result
