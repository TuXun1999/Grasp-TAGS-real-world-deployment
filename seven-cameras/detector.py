"""Native-resolution AprilTag observations; no camera imports."""
from collections import Counter
import time
import cv2
import numpy as np
from geometry import Camera,tag_points

class Detector:
    def __init__(self,calibration,sizes):
        self.calibration=calibration;self.sizes=sizes
        params=cv2.aruco.DetectorParameters();params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),params)
        self.models={n:Camera(c['intrinsics']) for n,c in calibration['cameras'].items()}
    def process(self,name,gray):
        if list(gray.shape[::-1])!=self.models[name].size:raise ValueError('Image dimensions do not match calibrated native pixels')
        begin=time.monotonic_ns();corners,ids,_=self.detector.detectMarkers(gray)
        values=[] if ids is None else [int(x) for x in ids.ravel()];counts=Counter(values);tags=[]
        for identity,quad in zip(values,corners):
            xy=quad.reshape(4,2).astype(float);size=self.sizes.get(str(identity));duplicate=counts[identity]>1;options=[]
            if size and not duplicate:options=self.models[name].pose(tag_points(size),xy,square=True)
            ambiguous=len(options)>1 and options[1]['rms_px']-options[0]['rms_px']<.1
            valid=bool(options and options[0]['rms_px']<=2 and not ambiguous)
            reference=np.array(self.calibration['cameras'][name]['T_reference_camera'])
            tags.append(dict(family='tag36h11',tag_id=identity,size_m=size,corners_px=xy.tolist(),duplicate_id=duplicate,
                ambiguous=ambiguous,pose_valid=valid,T_camera_tag=options[0]['T_camera_target'] if valid else None,
                T_reference_tag=(reference@np.array(options[0]['T_camera_target'])).tolist() if valid else None,
                pose_candidates=options,rms_px=options[0]['rms_px'] if options else None,
                status='duplicate_id' if duplicate else 'unknown_size' if not size else 'ambiguous' if ambiguous else 'measured' if valid else 'reprojection_rejected'))
        return dict(tags=tags,detect_ms=(time.monotonic_ns()-begin)/1e6,detector_version=cv2.__version__,native_coordinates=True)

