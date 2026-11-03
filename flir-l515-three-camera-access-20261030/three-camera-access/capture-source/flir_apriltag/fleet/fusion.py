"""Central SE(3) corner filter with delayed replay and Schmidt calibration states."""
import copy
import time
import cv2
import numpy as np
from .geometry import Camera,tag_points,inverse,exp,log,skew
from .common import frame_key


class Track:
    def __init__(self,target,cameras,calibration_covariance):
        self.target=target;self.cameras=cameras;self.names=list(cameras);self.n=6*len(cameras)+1
        self.pn=np.zeros((self.n,self.n));self.pn[:-1,:-1]=calibration_covariance
        self.pn[-1,-1]=target.get('size_sigma_m',.0005)**2
        self.base=None;self.events=[];self.state=None;self.rejected=[];self.last_quaternion=None
    def predict(self,s,t):
        dt=(t-s['t'])/1e9
        if dt<0:raise ValueError('Filter update must be in event order')
        s=copy.deepcopy(s);s['p']+=s['v']*dt;s['r']=s['r']@exp(s['w']*dt)
        f=np.eye(12+self.n);f[:3,6:9]=np.eye(3)*dt;f[3:6,9:12]=np.eye(3)*dt
        f[3:6,3:6]=exp(-s['w']*dt)
        q=np.zeros_like(f)
        for start,vel,noise in [(0,6,2.),(3,9,np.pi)]:
            g=np.zeros((len(f),3));g[start:start+3]=np.eye(3)*dt*dt/2;g[vel:vel+3]=np.eye(3)*dt
            q+=g@g.T*noise**2
        s['P']=f@s['P']@f.T+q;s['t']=t;return s
    def pose(self,s):
        t=np.eye(4);t[:3,:3]=s['r'];t[:3,3]=s['p'];return t
    def _apply(self,s,event):
        f,tag=event['frame'],event['tag'];name=f['camera'];cal=self.cameras[name]
        model=Camera(cal['intrinsics']);tc=np.array(cal['T_reference_camera']);xy=np.array(tag['corners_px'])
        obj=tag_points(self.target['size_m']);t=int(f['capture_ns'])
        if s is None:
            candidates=model.pose(obj,xy,True)
            if not candidates or candidates[0]['rms_px']>2 or (len(candidates)>1 and candidates[1]['rms_px']-candidates[0]['rms_px']<.1):
                return None,False,'ambiguous_initial_pose'
            initial=tc@np.array(candidates[0]['T_camera_target']);p=np.eye(12+self.n)
            p[:3,:3]*=.02**2;p[3:6,3:6]*=np.deg2rad(10)**2;p[9:12,9:12]*=np.deg2rad(90)**2
            p[12:,12:]=self.pn
            # Initial pose shares the source camera's calibration uncertainty.
            j=np.zeros((12,self.n));i=6*self.names.index(name);j[:6,i:i+6]=np.eye(6)
            p[:12,:12]+=j@self.pn@j.T;p[:12,12:]=j@self.pn;p[12:,:12]=p[:12,12:].T
            s=dict(p=initial[:3,3],r=initial[:3,:3],v=np.zeros(3),w=np.zeros(3),P=p,t=t,measured=t,sources={name},accepted=1)
            return s,True,'initialized'
        s=self.predict(s,t);tr=self.pose(s)
        def projection(target=tr,camera=tc,points=obj):return model.project(points,inverse(camera)@target).ravel()
        predicted=projection();residual=xy.ravel()-predicted
        if not np.isfinite(predicted).all() or np.linalg.norm(residual)>max(50.,3*np.sqrt(len(residual))):return s,False,'reprojection_gate'
        h=np.zeros((len(residual),12+self.n));eps=1e-6
        for k in range(6):
            pert=tr.copy()
            if k<3:pert[k,3]+=eps
            else:pert[:3,:3]=pert[:3,:3]@exp(np.eye(3)[k-3]*eps)
            h[:,k]=(projection(target=pert)-predicted)/eps
            pert=tc.copy()
            if k<3:pert[k,3]+=eps
            else:pert[:3,:3]=pert[:3,:3]@exp(np.eye(3)[k-3]*eps)
            h[:,12+6*self.names.index(name)+k]=(projection(camera=pert)-predicted)/eps
        h[:,-1]=(projection(points=obj*(1+eps/self.target['size_m']))-predicted)/eps
        corner_sigma=max(.5,float(cal.get('corner_sigma_px',1.)))
        rr=np.eye(len(residual))*corner_sigma**2
        # Exposure, rolling shutter and clock timing affect a whole observation together.
        sigma=f['time_sigma_ns']/1e9
        motion=h[:,:3]@s['v']+h[:,3:6]@s['w'];rr+=np.outer(motion,motion)*sigma*sigma
        innovation=h@s['P']@h.T+rr
        score=float(residual@np.linalg.solve(innovation,residual))
        if score>26.125:return s,False,'innovation_gate' # 8 residual dimensions, 99.9%.
        gain=np.linalg.solve(innovation,h@s['P']).T;gain[12:]=0 # Schmidt: nuisance means never updated.
        delta=gain@residual;s['p']+=delta[:3];s['r']=s['r']@exp(delta[3:6]);s['v']+=delta[6:9];s['w']+=delta[9:12]
        a=np.eye(len(gain))-gain@h;s['P']=a@s['P']@a.T+gain@rr@gain.T
        # Reset covariance into the corrected orientation tangent space.
        reset=np.eye(len(gain));reset[3:6,3:6]-=.5*skew(delta[3:6]);s['P']=reset@s['P']@reset.T
        s['P']=(s['P']+s['P'].T)/2;s['measured']=t;s['sources'].add(name);s['accepted']+=1
        return s,True,'accepted'
    def add(self,event):
        t=event['frame']['capture_ns']
        if self.state and t-self.state['measured']>250_000_000:
            self.base=None;self.events=[];self.state=None;self.last_quaternion=None
        if self.base and t<self.base['t']:return False,'too_late'
        if self.state and t<self.state['t']-500_000_000:return False,'too_late'
        if not self.events or t>=self.events[-1]['frame']['capture_ns']:
            state,used,reason=self._apply(copy.deepcopy(self.state),event)
            event=dict(event,_state=copy.deepcopy(state));self.events.append(event);outcome=(used,reason)
        else:
            self.events.append(event);self.events.sort(key=lambda e:(e['frame']['capture_ns'],frame_key(e['frame'])))
            state=copy.deepcopy(self.base);outcome=(False,'not_applied')
            for item in self.events:
                state,used,reason=self._apply(state,item);item['_state']=copy.deepcopy(state)
                if item is event:outcome=(used,reason)
        self.state=state
        if state is None and len(self.events)>30:self.events=self.events[-30:]
        if state:
            cutoff=state['t']-500_000_000
            while self.events and self.events[0]['frame']['capture_ns']<cutoff:
                self.base=self.events.pop(0)['_state']
        return outcome
    def output(self,now):
        if not self.state:return None
        age=max(0.,(now-self.state['measured'])/1e9);s=self.state
        # Never publish an extrapolation beyond the TTL.
        if age<=.25:s=self.predict(s,max(now,s['t']))
        r=s['r'];q=cv2.Rodrigues(r)[0].ravel() # Convert through axis-angle, no Euler averaging.
        theta=np.linalg.norm(q);quat=np.r_[q*(np.sin(theta/2)/theta if theta>1e-12 else .5),np.cos(theta/2)]
        if self.last_quaternion is not None and float(quat@self.last_quaternion)<0:quat=-quat
        self.last_quaternion=quat.copy()
        return dict(pose=self.pose(s).tolist(),quaternion_xyzw=quat.tolist(),velocity_m_s=s['v'].tolist(),
            angular_velocity_rad_s=s['w'].tolist(),covariance=s['P'][:12,:12].tolist(),measurement_age_s=age,
            status='stale' if age>.25 else ('measured' if age<.02 else 'predicted'),
            measured_ns=self.state['measured'],state_time_ns=s['t'],published_ns=now,
            sources=sorted(s['sources']),accepted_measurements=s['accepted'])


class Fusion:
    def __init__(self,bundle,registry,allow_provisional=False):
        self.bundle=bundle or {};self.registry=registry;self.cameras=self.bundle.get('cameras',{});self.tracks={};self.seen={};self.rejections=[]
        self.allow_provisional=allow_provisional
        self.accepted=self.bundle.get('accepted',False)
        self.cov=np.array(self.bundle.get('extrinsic_covariance',np.eye(6*len(self.cameras))*.05**2),float)
    def update_registry(self,registry):
        # Changed physical scale/identity cannot reuse an old filter state.
        from .targets import metric_signature
        changed={key for key in set(self.registry)|set(registry) if metric_signature(self.registry.get(key))!=metric_signature(registry.get(key))}
        for key in list(self.tracks):
            if key.rsplit(':',1)[-1] in changed:del self.tracks[key]
        self.registry=registry
        return changed
    def ingest(self,obs,primary='local'):
        f=obs['frame'];key=frame_key(f)
        if obs['branch']!=primary:return {'used':False,'reason':'shadow'}
        if key in self.seen:return {'used':False,'reason':'duplicate_frame'}
        self.seen[key]=f['capture_ns'];latest=max(self.seen.values());self.seen={k:v for k,v in self.seen.items() if v>=latest-2_000_000_000}
        if f.get('replayed'):reason='recorded_replay'
        elif f['camera'] not in self.cameras:reason='uncalibrated_camera'
        elif not self.accepted and not self.allow_provisional:reason='provisional_calibration'
        elif f['calibration_id']!=self.cameras[f['camera']].get('intrinsics_id'):reason='calibration_mismatch'
        elif self.bundle.get('timing') and not self.bundle['timing'].get(f['camera'],{}).get('validated'):reason='capture_timing_unvalidated'
        elif f['time_sigma_ns']>5_000_000:reason='uncertain_capture_time'
        else:reason=None
        results=[]
        for tag in obs['tags']:
            target=self.registry.get(str(tag['tag_id']))
            why=reason or ('duplicate_tag_id' if tag['duplicate_id'] else 'unknown_tag_size' if not target else 'unconfirmed_target_size' if not target.get('metric_enabled',True) else 'small_tag' if tag['min_side_px']<15 else None)
            if why:results.append(dict(tag_id=tag['tag_id'],used=False,reason=why));continue
            keytag=tag['family']+':'+str(tag['tag_id'])
            track=self.tracks.setdefault(keytag,Track(target,self.cameras,self.cov))
            used,why=track.add(dict(frame=f,tag=tag));results.append(dict(tag_id=tag['tag_id'],used=used,reason=why))
        return {'results':results}
    def output(self,now=None):
        now=now or time.monotonic_ns()
        provisional=[]
        if not self.accepted:provisional.append('geometry_not_accepted')
        if 'extrinsic_covariance' not in self.bundle:provisional.append('extrinsic_covariance_unvalidated')
        if self.bundle.get('timing') and any(not v.get('validated') for v in self.bundle['timing'].values()):provisional.append('capture_timing_unvalidated')
        return dict(schema=1,kind='tracks',reference=self.bundle.get('reference','unanchored'),
            calibration_id=self.bundle.get('id'),provisional=bool(provisional),provisional_reasons=provisional,published_ns=now,
            tracks={k:v.output(now) for k,v in self.tracks.items() if v.state})
