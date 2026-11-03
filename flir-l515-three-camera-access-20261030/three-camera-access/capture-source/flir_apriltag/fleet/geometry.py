"""Projection adapters preserve native camera distortion and optical axes."""
import cv2
import numpy as np


def inverse(t):
    x=np.eye(4);x[:3,:3]=t[:3,:3].T;x[:3,3]=-x[:3,:3]@t[:3,3];return x


def skew(v):
    x,y,z=v;return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])


def exp(v):return cv2.Rodrigues(np.asarray(v,dtype=float))[0]
def log(r):return cv2.Rodrigues(np.asarray(r,dtype=float))[0].ravel()


def transform(v):
    t=np.eye(4);t[:3,3]=v[:3];t[:3,:3]=exp(v[3:]);return t


def vector(t):return np.r_[t[:3,3],log(t[:3,:3])]


class Camera:
    def __init__(self,cal):
        self.cal=cal;self.model=cal['model'];self.k=np.array(cal['K'],float)
        self.d=np.array(cal.get('distortion',[]),float);self.size=cal['image_size']
        if self.model not in ('fisheye','pinhole','rational','inverse_brown'):
            raise ValueError('Unsupported calibrated distortion: '+self.model)
        if self.model=='inverse_brown' and np.any(self.d):
            raise ValueError('Nonzero inverse Brown requires an independently validated projection adapter')
    def normalized(self,pixels):
        p=np.asarray(pixels,float).reshape(-1,1,2)
        if self.model=='fisheye':return cv2.fisheye.undistortPoints(p,self.k,self.d).reshape(-1,2)
        return cv2.undistortPoints(p,self.k,self.d).reshape(-1,2)
    def project(self,points,t):
        p=np.asarray(points,float).reshape(-1,1,3);r=log(t[:3,:3]);v=t[:3,3]
        if self.model=='fisheye':return cv2.fisheye.projectPoints(p,r,v,self.k,self.d)[0].reshape(-1,2)
        return cv2.projectPoints(p,r,v,self.k,self.d)[0].reshape(-1,2)
    def pose(self,points,pixels,square=False,allow_general_fallback=False):
        obj=np.asarray(points,float);xy=np.asarray(pixels,float)
        norm=self.normalized(xy)
        result=cv2.solvePnPGeneric(obj,norm,np.eye(3),None,
            flags=cv2.SOLVEPNP_IPPE_SQUARE if square else cv2.SOLVEPNP_IPPE)
        def collect(result):
            candidates=[]
            for r,v in zip(result[1],result[2]):
                t=np.eye(4);t[:3,:3]=exp(r);t[:3,3]=v.ravel()
                if not np.isfinite(t).all() or np.min((obj@t[:3,:3].T+t[:3,3])[:,2])<=0:continue
                rms=float(np.sqrt(np.mean(np.sum((self.project(obj,t)-xy)**2,axis=1))))
                if np.isfinite(rms):candidates.append(dict(T_camera_target=t.tolist(),rms_px=rms))
            return candidates
        candidates=collect(result)
        # Intrinsic reprojection checks need a valid nuisance board pose, not
        # a unique planar homography. IPPE may return no candidates for a row
        # of corners plus one off-row point; SQPnP can solve that geometry.
        # Keep training/tracking's planar ambiguity policy unchanged by default.
        if not candidates and allow_general_fallback and not square:
            candidates=collect(cv2.solvePnPGeneric(obj,norm,np.eye(3),None,flags=cv2.SOLVEPNP_SQPNP))
        return sorted(candidates,key=lambda x:x['rms_px'])


def normalize_calibration(data):
    if 'model' in data and data['model'] in ('fisheye','pinhole','rational','inverse_brown'):return data
    if 'color' in data:
        c=data['color']
        if 'parameters' in c: # Azure Kinect Brown-Conrady; validate distortion centre.
            p=dict(zip(c['parameter_names'],c['parameters']))
            if abs(p['codx'])+abs(p['cody'])>1e-8:raise ValueError('Nonzero Kinect distortion centre unsupported')
            return dict(model='rational',K=c['K'],image_size=c['image_size'],
                distortion=[p[k] for k in ['k1','k2','p1','p2','k3','k4','k5','k6']],factory=True)
        return dict(model='inverse_brown' if 'inverse' in c['model'] else 'pinhole',
            K=[[c['fx'],0,c['ppx']],[0,c['fy'],c['ppy']],[0,0,1]],distortion=c['coeffs'],
            image_size=[c['width'],c['height']],factory=True)
    return dict(model='fisheye' if data['model']=='opencv_fisheye' else 'pinhole',
        K=data['K'],distortion=data['distortion'],image_size=data['image_size'],factory=False)


def tag_points(size):
    s=size/2;return np.array([[-s,s,0],[s,s,0],[s,-s,0],[-s,-s,0]],float)


def mean_transform(ts):
    x=np.array(ts[0],float)
    for _ in range(20):
        delta=np.mean([np.r_[t[:3,3]-x[:3,3],log(x[:3,:3].T@t[:3,:3])] for t in ts],axis=0)
        x[:3,3]+=delta[:3];x[:3,:3]=x[:3,:3]@exp(delta[3:])
        if np.linalg.norm(delta)<1e-10:break
    return x
