"""Training-only robust relative pose/time fitting for recovered camera clocks.

Each edge estimates one rigid camera transform and one constant time offset.
No global spline spans missing cameras or invalid timestamp epochs.
"""
from pathlib import Path
import json,itertools,time
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation,Slerp
from .geometry import inverse,transform,vector,Camera
from .calibration import read_rows,fit_intrinsics,board_poses,unique_views,progress,report
from .common import atomic_json,digest
from flir_apriltag.charuco import load_board,observation_points,similar_observation

T_SCALE=.02
R_SCALE=np.deg2rad(3.)
OFFSET_BOUND=.25
MAX_GAP=.5


def valid_rows(rows,board):
    good=[];bad=[]
    for r in rows:
        try:observation_points(r['board'],board);good.append(r)
        except ValueError as e:bad.append(dict(camera=r['frame']['camera'],frame_id=r['frame']['frame_id'],reason=str(e)))
    return good,bad


class Trajectory:
    def __init__(self,rows,origin):
        self.rows=sorted(rows,key=lambda r:r['frame']['capture_ns'])
        self.t=np.array([(r['frame']['capture_ns']-origin)/1e9 for r in self.rows])
        if len(self.t)<2 or np.any(np.diff(self.t)<=0):raise ValueError('Invalid camera trajectory timeline')
        poses=np.array([r['T_camera_board'] for r in self.rows]);self.p=poses[:,:3,3];self.r=Rotation.from_matrix(poses[:,:3,:3]);self.slerp=Slerp(self.t,self.r)
    def supports(self,t,margin=0):
        lo=np.searchsorted(self.t,t-margin,side='right')-1;hi=np.searchsorted(self.t,t+margin,side='left')
        return lo>=0 and hi<len(self.t) and (hi==lo or (hi>lo and np.max(np.diff(self.t[lo:hi+1]))<=MAX_GAP))
    def at(self,t):
        return np.stack([np.interp(t,self.t,self.p[:,i]) for i in range(3)],axis=1),self.slerp(t)


def paired_rows(a,b,origin,offset=0,training=False):
    ta=Trajectory(a,origin);selected=[];last=-np.inf
    for row in sorted(b,key=lambda r:r['frame']['capture_ns']):
        t=(row['frame']['capture_ns']-origin)/1e9
        if t-last<.2:continue
        if ta.supports(t+offset,OFFSET_BOUND if training else 0):selected.append(row);last=t
    if len(selected)>200:selected=[selected[i] for i in np.unique(np.linspace(0,len(selected)-1,200).astype(int))]
    return ta,selected


def residual_components(ta,rows,origin,T,offset):
    t=np.array([(r['frame']['capture_ns']-origin)/1e9+offset for r in rows]);ap,ar=ta.at(t)
    tb=np.array([r['T_camera_board'] for r in rows]);br=Rotation.from_matrix(tb[:,:3,:3]);rr=Rotation.from_matrix(T[:3,:3])
    dp=ap-(rr.apply(tb[:,:3,3])+T[:3,3]);dr=(ar.inv()*rr*br).as_rotvec()
    return dp,dr


def fit_edge(a,b,origin):
    ta,rows=paired_rows(a,b,origin,training=True)
    independent=len(unique_views(rows))
    if independent<12:raise ValueError('Fewer than12 distinct training views')
    ap,ar=ta.at(np.array([(r['frame']['capture_ns']-origin)/1e9 for r in rows]));tb=np.array([r['T_camera_board'] for r in rows]);rel=ar*Rotation.from_matrix(tb[:,:3,:3]).inv()
    rot=rel.mean();pos=np.median(ap-rel.apply(tb[:,:3,3]),axis=0)
    x0=np.r_[pos,rot.as_rotvec(),0.]
    def fun(x):
        dp,dr=residual_components(ta,rows,origin,transform(x[:6]),x[6]);return np.c_[dp/T_SCALE,dr/R_SCALE].ravel()
    opt=least_squares(fun,x0,bounds=(np.r_[np.full(6,-np.inf),-OFFSET_BOUND],np.r_[np.full(6,np.inf),OFFSET_BOUND]),loss='huber',f_scale=1.,max_nfev=200,x_scale='jac')
    T=transform(opt.x[:6]);dp,dr=residual_components(ta,rows,origin,T,opt.x[6]);te=np.linalg.norm(dp,axis=1);re=np.linalg.norm(dr,axis=1)
    information=opt.jac.T@opt.jac;singular=np.linalg.svd(information,compute_uv=False)
    cov=np.linalg.pinv(information)*max(1,float(np.mean(opt.fun**2)))
    return dict(T_a_b=T.tolist(),offset_b_minus_a_s=float(opt.x[6]),offset_sigma_s=float(np.sqrt(max(0,cov[6,6]))) if singular[-1]>1e-8 else None,
                success=bool(opt.success),groups=independent,samples=len(rows),translation_median_m=float(np.median(te)),rotation_median_deg=float(np.rad2deg(np.median(re))),
                translation_p95_m=float(np.percentile(te,95)),rotation_p95_deg=float(np.rad2deg(np.percentile(re,95))),
                inlier_fraction=float(np.mean((te<.1)&(re<np.deg2rad(10)))),time_bound_hit=bool(abs(opt.x[6])>.245),min_information_eigenvalue=float(singular[-1]))


def graph_fit(edges,names,reference):
    eligible={k:e for k,e in edges.items() if e['success'] and e['inlier_fraction']>=.5 and e['translation_median_m']<.1 and e['rotation_median_deg']<10 and not e['time_bound_hit']}
    ordered=sorted(eligible,key=lambda k:eligible[k]['translation_median_m']/T_SCALE+eligible[k]['rotation_median_deg']/3)
    poses={reference:np.eye(4)};offsets={reference:0.}
    while True:
        before=len(poses)
        for a,b in ordered:
            e=eligible[a,b];T=np.array(e['T_a_b']);dt=e['offset_b_minus_a_s']
            if a in poses and b not in poses:poses[b]=poses[a]@T;offsets[b]=offsets[a]+dt
            if b in poses and a not in poses:poses[a]=poses[b]@inverse(T);offsets[a]=offsets[b]-dt
        if len(poses)==before:break
    free=[n for n in names if n in poses and n!=reference]
    if not free:raise ValueError('No supported camera edge connected to reference')
    n=len(free);x0=np.r_[np.concatenate([vector(poses[k]) for k in free]),[offsets[k] for k in free]]
    def unpack(x):return ({reference:np.eye(4)}|{k:transform(x[i*6:i*6+6]) for i,k in enumerate(free)}, {reference:0.}|{k:float(x[6*n+i]) for i,k in enumerate(free)})
    def fun(x):
        ps,ts=unpack(x);out=[]
        for (a,b),e in eligible.items():
            if a not in ps or b not in ps:continue
            delta=inverse(np.array(e['T_a_b']))@inverse(ps[a])@ps[b]
            weight=min(5.,np.sqrt(e['groups']/12))/(1+e['translation_median_m']/T_SCALE+e['rotation_median_deg']/3)
            out.extend(weight*np.r_[delta[:3,3]/T_SCALE,Rotation.from_matrix(delta[:3,:3]).as_rotvec()/R_SCALE,(ts[b]-ts[a]-e['offset_b_minus_a_s'])/.02])
        return np.asarray(out)
    fit=least_squares(fun,x0,loss='huber',f_scale=1,max_nfev=200,x_scale='jac');ps,ts=unpack(fit.x)
    return ps,ts,dict(success=bool(fit.success),cost=float(fit.cost),edges_used=[a+'::'+b for a,b in eligible if a in ps and b in ps],method='robust_pairwise_SE3_and_relative_time_graph')


def solve_recovered(run):
    run=Path(run);cfg=json.loads((run/'effective-config.json').read_text());reference='flir-12mp';names=list(cfg['cameras'])
    if (run/'candidate.json').exists():raise ValueError('Candidate already frozen; create another analysis')
    _,board=load_board(run/'board.json');phases=json.loads((run/'phases.json').read_text());boundary=next(p['t_ns'] for p in phases if p['phase']=='validation')
    train,excluded=valid_rows(read_rows(run,'training',boundary),board);intrinsics={n:c['intrinsics'] for n,c in cfg['cameras'].items()};intrinsic_results={};failures={}
    for name in names:
        progress(run,'intrinsics',camera=name)
        try:
            result=fit_intrinsics([r for r in train if r['frame']['camera']==name],intrinsics[name],board);intrinsic_results[name]=result
            if result['training_passed']:intrinsics[name]=result
            else:failures[name]='Training intrinsic acceptance checks failed; retain supplied intrinsics'
        except Exception as e:failures[name]=str(e)
    dense,bad=valid_rows(read_rows(run,'training',boundary,keyframes=False),board);poses=board_poses(dense,intrinsics,board)
    groups={n:[r for r in poses if r['frame']['camera']==n] for n in names};origin=min(r['frame']['capture_ns'] for r in poses);edges={};edge_failures={}
    for a,b in itertools.combinations(names,2):
        progress(run,'relative_pose_and_time',pair=[a,b])
        try:edges[a,b]=fit_edge(groups[a],groups[b],origin)
        except ValueError as e:edge_failures[a+'::'+b]=str(e)
    ps,offsets,fit=graph_fit(edges,names,reference)
    cameras={n:dict(intrinsics=intrinsics[n],intrinsics_id=digest(run/'effective-config.json')+':'+n,T_reference_camera=t.tolist(),corner_sigma_px=1.) for n,t in ps.items()}
    candidate=dict(schema=1,id=run.name,reference=reference,accepted=False,status='RECOVERED_TRAINING_CANDIDATE',cameras=cameras,
        timing={n:dict(offset_s=offsets[n],validated=False,sigma_s=.1) for n in ps},fit=fit,intrinsic_results=intrinsic_results,training_failures=failures,
        disconnected_cameras=sorted(set(names)-set(ps)),training_pose_counts={n:len(g) for n,g in groups.items()},training_excluded=excluded+bad,
        training_edges={a+'::'+b:e for (a,b),e in edges.items()},edge_failures=edge_failures,
        source_recovery_sha256=digest(run/'recovery.json'),mode='both',world_alignment=None,
        note='Receipt-clock recovery plus training-derived constant offsets; rolling shutter/fixed capture delay not independently validated. No absolute metric accuracy claim.')
    atomic_json(run/'candidate.json',candidate);atomic_json(run/'candidate-freeze.json',dict(sha256=digest(run/'candidate.json'),frozen_ns=time.monotonic_ns(),selection='training only; clock recovery frozen first'))
    progress(run,'held_out_validation')
    val,vbad=valid_rows(read_rows(run,'validation',boundary),board);vposes=board_poses(valid_rows(read_rows(run,'validation',boundary,keyframes=False),board)[0],intrinsics,board)
    vg={n:[r for r in vposes if r['frame']['camera']==n] for n in names};validation=dict(cameras={},edges={},excluded=vbad,metric_accuracy_verified=False)
    train_hash={r['board']['image_sha256'] for r in train};passing=[]
    for name in names:
        rows=unique_views([r for r in val if r['frame']['camera']==name]);errors=[]
        for row in rows:
            obj,xy=observation_points(row['board'],board);options=Camera(intrinsics[name]).pose(obj,xy,allow_general_fallback=True);errors.append(options[0]['rms_px'] if options else 1e6)
        distinct=not any(similar_observation(v['board'],t['board']) for v in rows for t in train if t['frame']['camera']==name)
        validation['cameras'][name]=dict(views=len(rows),rms_px=errors,distinct_from_training=distinct,intrinsics_passed=bool(len(rows)>=10 and errors and max(errors)<=1.5 and distinct and name in intrinsic_results and intrinsic_results[name]['training_passed']))
    for (a,b),edge in edges.items():
        if a not in ps or b not in ps:continue
        try:
            ta,rows=paired_rows(vg[a],vg[b],origin,offsets[b]-offsets[a]);dp,dr=residual_components(ta,rows,origin,inverse(ps[a])@ps[b],offsets[b]-offsets[a])
            independent=len(unique_views(rows));tr=np.linalg.norm(dp,axis=1);rr=np.rad2deg(np.linalg.norm(dr,axis=1));passed=bool(independent>=5 and edge['groups']>=12 and np.percentile(tr,95)<=.02 and np.percentile(rr,95)<=3)
            validation['edges'][a+'::'+b]=dict(training_groups=edge['groups'],validation_groups=independent,samples=len(rows),translation_p95_m=float(np.percentile(tr,95)),rotation_p95_deg=float(np.percentile(rr,95)),passed=passed)
            if passed:passing.append((a,b))
        except (ValueError,IndexError):validation['edges'][a+'::'+b]=dict(passed=False,reason='insufficient validation overlap')
    reached={reference}
    while True:
        old=len(reached)
        for a,b in passing:
            if a in reached:reached.add(b)
            if b in reached:reached.add(a)
        if old==len(reached):break
    validation['checks']=dict(no_image_leakage=all(r['board']['image_sha256'] not in train_hash for r in val),
        connected_validated_graph=set(names)<=reached,camera_graph=not candidate['disconnected_cameras'],fit_converged=fit['success'],
        intrinsics=all(v['intrinsics_passed'] for v in validation['cameras'].values()),independent_validation_positions=all(v['distinct_from_training'] for v in validation['cameras'].values()))
    final=candidate|dict(candidate_sha256=digest(run/'candidate.json'),validation=validation,validated_connected_subset=sorted(reached),accepted=all(validation['checks'].values()))
    final['status']='RECOVERED_VALIDATED_VIEW_CONSISTENCY' if final['accepted'] else 'RECOVERED_UNACCEPTED_CANDIDATE'
    atomic_json(run/'calibration.json',final);report(run,final,validation);progress(run,'complete',accepted=final['accepted'],subset=sorted(reached));return final
