"""Review video and exact native-pixel ChArUco keyframes; split is never reused."""
import hashlib
import json
from pathlib import Path
import shutil
import time
import cv2
import numpy as np
from .common import atomic_json
from flir_apriltag.charuco import similar_observation


class Recorder:
    def __init__(self,out,camera,calibration,calibration_id):
        self.out=Path(out)/camera;self.out.mkdir(parents=True,exist_ok=False)
        atomic_json(self.out/'intrinsics.json',calibration)
        atomic_json(self.out/'identity.json',dict(camera=camera,intrinsics_id=calibration_id))
        self.log=(self.out/'frames.jsonl').open('w');self.videos={};self.next_video={};self.video_frames={}
        self.saved={'training':[],'validation':[]};self.last_save=0
    def process(self,frame,obs,gray,session):
        if shutil.disk_usage(self.out).free<20*1024**3:raise RuntimeError('Recording free space below20GB')
        t=frame['capture_ns'];transitions=session.get('transitions',[]);phase='training';distance=1e99
        for change in transitions:
            distance=min(distance,abs(t-change['t_ns']))
            if t>=change['t_ns']:phase=change['phase']
        if phase not in self.saved:return
        if phase not in self.videos:
            self.videos[phase]=cv2.VideoWriter(str(self.out/(phase+'.avi')),cv2.VideoWriter_fourcc(*'MJPG'),5,(960,540),False)
            if not self.videos[phase].isOpened():raise RuntimeError('Review video encoder unavailable')
            self.next_video[phase]=0;self.video_frames[phase]=0
        now=time.monotonic_ns()
        review_index=None
        if now>=self.next_video[phase]:
            self.videos[phase].write(cv2.resize(gray,(960,540)));self.next_video[phase]=now+200_000_000
            review_index=self.video_frames[phase];self.video_frames[phase]+=1
        board=obs.get('board');file=None;eligible=distance>=2e9 and frame.get('recording_elapsed_s',10)>=2
        cap=300 if phase=='training' else 150
        if eligible and board and len(board['ids'])>=8 and obs['sharpness']>=20 and len(self.saved[phase])<cap and now-self.last_save>=400_000_000:
            # Selection uses only the phase's own images; validation is not used to tune selection.
            if not any(similar_observation(board,p) for p in self.saved[phase]):
                file=f'{phase}-{frame["frame_id"]}.png';path=self.out/file
                if not cv2.imwrite(str(path),gray):raise RuntimeError('Cannot save calibration keyframe')
                board=dict(board,image_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
                self.saved[phase].append(board);self.last_save=now
        row=dict(frame=frame,board=board,sharpness=obs['sharpness'],phase=phase,
            transition_margin_ok=eligible,keyframe=file,review_frame_index=review_index,review_file=phase+'.avi',pixel_conversion='exact detector grayscale at native geometry')
        self.log.write(json.dumps(row,allow_nan=False)+'\n');self.log.flush()
        atomic_json(self.out/'status.json',dict(training=len(self.saved['training']),validation=len(self.saved['validation']),phase=phase,
            board_corners=len(board['ids']) if board else 0,sharpness=obs['sharpness']))
    def close(self):
        for video in self.videos.values():video.release()
        self.log.close()
        atomic_json(self.out/'review.json',dict(files={p:dict(file=p+'.avi',frames=n,container_fps=5) for p,n in self.video_frames.items()},
            note='Review playback is constant5FPS; authoritative capture timestamps and frameindices are in frames.jsonl.'))
