"""Independent camera poses for inspection; never inputs to central fusion."""
import numpy as np
from .geometry import Camera,tag_points


def normalize_targets(observation,calibration,registry,version):
    """Correct stale source scale metadata; preserve measured native corners."""
    frame=observation['frame'];camera=calibration.get('cameras',{}).get(frame['camera']);tags=[]
    for original in observation['tags']:
        tag=dict(original);target=registry.get(str(tag['tag_id']))
        size=target.get('size_m') if target and target.get('metric_enabled',True) else None
        if tag.get('size_m')!=size:
            tag['source_size_m']=tag.get('size_m');tag['size_m']=size;tag['pose_candidates']=[]
            if size and camera and frame['calibration_id']==camera['intrinsics_id']:
                tag['pose_candidates']=Camera(camera['intrinsics']).pose(tag_points(size),tag['corners_px'],square=True)
        tags.append(tag)
    return dict(observation,tags=tags,target_registry_version=version)


def camera_poses(observation,calibration,registry):
    frame=observation['frame'];camera=calibration.get('cameras',{}).get(frame['camera'])
    if not camera or frame['calibration_id']!=camera['intrinsics_id']:return []
    result=[];model=Camera(camera['intrinsics']);reference=np.asarray(camera['T_reference_camera'])
    for tag in observation['tags']:
        target=registry.get(str(tag['tag_id']))
        if not target or not target.get('metric_enabled',True) or tag['duplicate_id'] or tag['min_side_px']<15:continue
        options=model.pose(tag_points(target['size_m']),tag['corners_px'],square=True)
        if not options or options[0]['rms_px']>2:continue
        ambiguous=len(options)>1 and options[1]['rms_px']-options[0]['rms_px']<.1
        result.append(dict(camera=frame['camera'],family=tag['family'],tag_id=tag['tag_id'],
            target_registry_version=observation.get('target_registry_version'),
            pose=(reference@np.asarray(options[0]['T_camera_target'])).tolist(),rms_px=options[0]['rms_px'],
            ambiguous=ambiguous,pose_candidates=len(options),size_m=target['size_m'],
            frame_id=frame['frame_id'],epoch=frame['epoch'],capture_ns=frame['capture_ns'],
            time_sigma_ms=frame['time_sigma_ns']/1e6,provisional=True,kind='independent_camera_observation'))
    return result
