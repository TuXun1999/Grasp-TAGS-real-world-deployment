"""Preview encoding is independent of native-resolution detection coordinates."""
import cv2
import numpy as np


def render(color,tags):
    if color is None:raise ValueError('Missing complete native image')
    h,w=color.shape[:2];scale=min(1,1280/w)
    shown=cv2.resize(color,(round(w*scale),round(h*scale))) if scale<1 else color.copy()
    for tag in tags:
        xy=np.round(np.array(tag['corners_px'])*scale).astype(np.int32)
        cv2.polylines(shown,[xy],True,(0,230,100) if tag['pose_valid'] else (0,190,255),2)
        cv2.putText(shown,f"tag {tag['tag_id']} / {tag['status']}",tuple(xy[0]),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,230,100),2)
    ok,jpeg=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,80])
    if not ok:raise RuntimeError('Preview encoding failed')
    return jpeg.tobytes()
