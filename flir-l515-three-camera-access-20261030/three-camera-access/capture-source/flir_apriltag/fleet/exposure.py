"""Hardware exposure profiles and bounded metering of the same physical board.

Gain units are device specific. ISO is recorded from Kinect frames, never treated
as a portable gain setting. UVC RGB exposure controls use 100 microsecond units.
"""
import json
import time
from pathlib import Path
import cv2
import numpy as np
from .common import ROOT, atomic_json
from .detection import gray_pixels
from flir_apriltag.charuco import load_board, Detector


def board_levels(gray, observation, board):
    if not observation or len(observation['ids']) < 12:
        return None, None
    points = board.getChessboardCorners()[observation['ids'], :2]
    square = board.getSquareLength()
    target = points / square * 80
    h, inliers = cv2.findHomography(np.asarray(observation['corners']), target, cv2.RANSAC, 2)
    if h is None or np.sum(inliers) < 12:
        return None, None
    sx, sy = board.getChessboardSize(); size = (sx * 80, sy * 80)
    warped = cv2.warpPerspective(gray, h, size)
    valid = cv2.warpPerspective(np.full(gray.shape, 255, np.uint8), h, size)
    # Interior only; common physical area across all views, independent of background.
    area = warped[20:-20, 20:-20]
    if np.mean(valid[20:-20, 20:-20] > 250) < .995:
        return None, None
    white, black = np.percentile(area, [85, 15])
    return dict(white_p85=float(white), black_p15=float(black),
                contrast=float(white-black), clipped_fraction=float(np.mean(area >= 250)),
                corners=len(observation['ids'])), warped


class Meter:
    """Tune gain at fixed shutter, then freeze after three settled observations."""
    def __init__(self, cfg, name, out, minimum, maximum, step, initial, apply):
        self.name=name; self.out=Path(out); self.minimum=minimum; self.maximum=maximum
        self.low=minimum; self.high=maximum; self.step=step; self.value=initial; self.apply=apply
        self.target=cfg.get('exposure_normalization', {}).get('target_white', 200)
        self.tolerance=10; self.stable=0; self.attempts=0; self.next=time.monotonic()+1.5; self.result=None
        self.started=time.monotonic(); _, self.board=load_board(ROOT/cfg['board'])
        self.detector=Detector(self.board); self.done=False
        self.log=(self.out/(name+'-exposure.jsonl')).open('a')
    def process(self, frame, payload, controls):
        now=time.monotonic()
        if now < self.next:
            return self.result
        self.next=now+.5
        gray=gray_pixels(frame,payload); found,_,_=self.detector.detect(gray)
        levels, warped=board_levels(gray,found,self.board)
        if levels is None:
            self.stable=0
            self.result=dict(state='board_not_visible',controls=dict(controls))
        else:
            if self.result is None or not (self.out/(self.name+'-before.png')).exists():
                cv2.imwrite(str(self.out/(self.name+'-before.png')),warped)
            good=abs(levels['white_p85']-self.target)<=self.tolerance and levels['clipped_fraction']<=.005
            self.stable=self.stable+1 if good else 0
            state='matched' if self.stable>=3 else 'settling' if good else 'tuning'
            self.result=dict(state=state,levels=levels,controls=dict(controls),stable_samples=self.stable,
                target_white=self.target,tolerance=self.tolerance,attempts=self.attempts,
                frame_id=frame['frame_id'],exposure_us=frame['exposure_us'],
                iso=frame.get('native',{}).get('iso'))
            if self.stable>=3:
                self.done=True
                cv2.imwrite(str(self.out/(self.name+'-after.png')),warped)
            elif not good and not self.done:
                if levels['white_p85'] < self.target and levels['clipped_fraction']<=.005:
                    self.low=max(self.low,self.value+self.step)
                else:
                    self.high=min(self.high,self.value-self.step)
                if self.low>self.high or self.attempts>=12:
                    self.result['state']='hardware_limit';self.done=True
                    cv2.imwrite(str(self.out/(self.name+'-after.png')),warped)
                else:
                    value=round(((self.low+self.high)/2-self.minimum)/self.step)*self.step+self.minimum
                    value=float(np.clip(value,self.low,self.high))
                    self.apply(value);self.value=value;self.attempts+=1
                    # Do not meter buffered frames from before a hardware-control change.
                    self.next=now+1.5
            elif not good and self.done:
                self.result['state']='brightness_changed_after_lock'
        self.log.write(json.dumps(self.result,allow_nan=False)+'\n');self.log.flush()
        atomic_json(self.out/(self.name+'-exposure.json'),self.result)
        return self.result
    def close(self):self.log.close()


class RealSenseControls:
    def __init__(self, device, rs, requested, out):
        self.rs=rs;self.sensor=device.first_color_sensor();self.requested=requested
        self.out=Path(out);self.before={};self.ranges={}
        for name in ['enable_auto_exposure','exposure','gain']:
            option=getattr(rs.option,name)
            if not self.sensor.supports(option):raise RuntimeError('Missing RGB control '+name)
            self.before[name]=self.sensor.get_option(option)
            r=self.sensor.get_option_range(option)
            self.ranges[name]=dict(min=r.min,max=r.max,step=r.step,default=r.default)
        atomic_json(self.out,dict(before=self.before,ranges=self.ranges,exposure_unit_us=100))
        try:
            self.sensor.set_option(rs.option.enable_auto_exposure,0)
            self.set('exposure',float(requested['exposure_us'])/100)
            self.set('gain',requested['gain'])
            self.cached=self.current()
        except Exception:
            self.restore();raise
    def set(self,name,value):
        r=self.ranges[name];step=r['step'] or 1
        value=r['min']+round((float(value)-r['min'])/step)*step
        if not r['min']<=value<=r['max']:raise ValueError('RGB control outside reported range')
        self.sensor.set_option(getattr(self.rs.option,name),value)
        actual=self.sensor.get_option(getattr(self.rs.option,name))
        if abs(actual-value)>step/2:raise RuntimeError('RGB control readback mismatch')
        if hasattr(self,'cached'):self.cached=self.current()
        return actual
    def current(self):
        result={n:float(self.sensor.get_option(getattr(self.rs.option,n))) for n in self.before}
        return dict(exposure_us=result['exposure']*100,gain=result['gain'],gain_unit='UVC',auto_exposure=result['enable_auto_exposure'])
    def restore(self):
        errors=[]
        # Restore manual values first and original auto/manual mode last.
        for name in ['exposure','gain','enable_auto_exposure']:
            try:self.sensor.set_option(getattr(self.rs.option,name),self.before[name])
            except Exception as e:errors.append(str(e))
        after={n:float(self.sensor.get_option(getattr(self.rs.option,n))) for n in self.before}
        if after['enable_auto_exposure']!=self.before['enable_auto_exposure']:errors.append('AE mode restoration failed')
        if not self.before['enable_auto_exposure'] and any(after[n]!=self.before[n] for n in ['exposure','gain']):errors.append('Manual restoration failed')
        atomic_json(self.out.with_name(self.out.stem+'-restored.json'),dict(before=self.before,after=after,errors=errors))
        if errors:raise RuntimeError('; '.join(errors))


def normalize(cfg, out, names, seconds=180, config_path=None):
    """One bounded hardware metering run. Persist only after clean owner cleanup."""
    import copy
    from .session import run
    destination=Path(config_path or ROOT/'config/fleet-tracking.json')
    original=destination.read_bytes();cfg=copy.deepcopy(cfg)
    cfg['_normalize_exposure']=True
    cfg['exposure_normalization']=dict(target_white=200,method='shared_charuco_board_p85')
    for name,c in cfg['cameras'].items():
        if name not in names:continue
        c['mode']='local';c['primary']='local'
        # K4A's SDK request is mapped by firmware; actual exposure/ISO stay in frame metadata.
        initial={'flir':dict(exposure_us=8333,gain=0,gain_unit='dB'),
                 'kinect':dict(exposure_us=3906,gain=128,gain_unit='K4A'),
                 'realsense':dict(exposure_us=8300,gain=64,gain_unit='UVC')}[c['kind']]
        c['exposure']=initial
    out=Path(out).resolve()
    run(cfg,out,names,seconds)
    results={}
    for name in names:
        host=cfg['cameras'][name]['host']
        results[name]=json.loads((out/'hosts'/host/(name+'-exposure.json')).read_text())
    atomic_json(out/'exposure-results.json',results)
    if any(r['state']!='matched' for r in results.values()):
        raise RuntimeError('Exposure matching incomplete; raw results preserved, default configuration unchanged')
    if destination.read_bytes()!=original:raise RuntimeError('Configuration changed during metering; refusing to overwrite')
    raw=json.loads(original)
    for name,row in results.items():
        requested=dict(cfg['cameras'][name]['exposure'])
        requested['gain']=row['controls']['gain']
        requested['measured_exposure_us']=row['exposure_us']
        requested['iso_readback']=row['iso']
        requested['normalization_run']=str(out)
        raw['cameras'][name]['exposure']=requested
    raw['exposure_normalization']=dict(method='shared_charuco_board_p85',target_white=200,
        tolerance=10,max_clipped_fraction=.005,run=str(out),hardware_controls=True)
    (out/'configuration-before.json').write_bytes(original)
    atomic_json(destination,raw);atomic_json(out/'configuration-after.json',raw)
    print(json.dumps(dict(state='exposure_profiles_saved',config=str(destination),results=results)),flush=True)
    return results
