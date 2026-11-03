"""Identical local/offloaded native-pixel AprilTag and ChArUco observations."""
import time
from collections import Counter
import cv2
import numpy as np
from .common import validate_frame
from .geometry import Camera,tag_points


def gray_pixels(frame,payload):
    validate_frame(frame,len(payload));w,h=frame['size'];s=frame['stride'];fmt=frame['format']
    raw=np.frombuffer(payload,np.uint8)
    if fmt=='mjpeg':
        if bytes(raw[:2])!=b'\xff\xd8' or bytes(raw[-2:])!=b'\xff\xd9':raise ValueError('Incomplete native JPEG')
        gray=cv2.imdecode(raw,cv2.IMREAD_GRAYSCALE)
    elif fmt=='gray8' or fmt=='nv12':gray=np.ndarray((h,w),np.uint8,buffer=payload,strides=(s,1)).copy()
    elif fmt=='yuyv':gray=np.ndarray((h,w),np.uint8,buffer=payload,strides=(s,2)).copy()
    elif fmt=='bayer_rg8':
        raw=np.ndarray((h,w),np.uint8,buffer=payload,strides=(s,1));gray=cv2.cvtColor(raw,cv2.COLOR_BayerRG2GRAY)
    else:
        image=np.ndarray((h,w,3),np.uint8,buffer=payload,strides=(s,3,1))
        gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY if fmt=='bgr8' else cv2.COLOR_RGB2GRAY)
    if gray is None or list(gray.shape[::-1])!=[w,h]:raise ValueError('Decoded geometry mismatch')
    return gray


class Detector:
    def __init__(self,threads=3,board=None,detect_tags=True):
        cv2.setNumThreads(threads);params=cv2.aruco.DetectorParameters();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        self.detect_tags=detect_tags
        self.tags=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),params)
        self.board=None
        if board:
            from flir_apriltag.charuco import load_board,Detector as Charuco
            _,self.board_geometry=load_board(board);self.board=Charuco(self.board_geometry)
    def process(self,frame,payload,branch,calibration=None,registry=None,with_gray=False):
        begin=time.monotonic_ns();gray=gray_pixels(frame,payload);decoded=time.monotonic_ns()
        corners,ids,_=self.tags.detectMarkers(gray) if self.detect_tags else ([],None,[]);values=[] if ids is None else list(map(int,ids.ravel()));counts=Counter(values)
        ox,oy=frame.get('roi',[0,0,0,0])[:2];tags=[]
        for value,quad in zip(values,corners):
            xy=quad.reshape(4,2).astype(float)+[ox,oy];entry=(registry or {}).get(str(value),{});size=entry.get('size_m') if entry.get('metric_enabled',True) else None
            row=dict(family='tag36h11',tag_id=value,corners_px=xy.tolist(),duplicate_id=counts[value]>1,
                min_side_px=float(np.min(np.linalg.norm(xy-np.roll(xy,1,axis=0),axis=1))),size_m=size,pose_candidates=[])
            if size and calibration:row['pose_candidates']=Camera(calibration).pose(tag_points(size),xy,True)
            tags.append(row)
        obs=dict(schema=1,kind='observation',frame=frame,branch=branch,detector=dict(cv2=cv2.__version__,family='tag36h11' if self.detect_tags else 'charuco',subpixel=True,detect_apriltags=self.detect_tags,detect_charuco=self.board is not None),
            tags=tags,board=None,decode_ms=(decoded-begin)/1e6,detect_ms=(time.monotonic_ns()-decoded)/1e6)
        if self.board:
            found,_,_=self.board.detect(gray)
            if found:
                found['corners']=(np.asarray(found['corners'])+[ox,oy]).tolist()
                obs['board']=found
        region=gray
        if obs.get('board'):
            pts=np.asarray(obs['board']['corners'])-[ox,oy]
            lo=np.maximum(0,np.floor(pts.min(0)-20).astype(int));hi=np.minimum([gray.shape[1],gray.shape[0]],np.ceil(pts.max(0)+20).astype(int))
            if np.all(hi>lo):region=gray[lo[1]:hi[1],lo[0]:hi[0]]
        obs['sharpness']=float(cv2.Laplacian(region,cv2.CV_64F).var())
        obs['sharpness_region']='board_roi' if obs.get('board') else 'full_image'
        obs['result_ns']=time.monotonic_ns()
        obs['detect_ms']=(obs['result_ns']-decoded)/1e6
        return (obs,gray) if with_gray else obs
