"""Bounded zero-order hold for brief tag-detection loss, never camera failures."""
from copy import deepcopy
import math


class TagPoseBuffer:
    def __init__(self, hold_seconds=.5):
        if not math.isfinite(hold_seconds) or hold_seconds < 0:
            raise ValueError("pose-hold-seconds must be finite and nonnegative.")
        self.hold_ns = round(hold_seconds * 1e9)
        self.last = {}

    def apply(self, poses, *, camera_id, camera_frame, stamp_ns, now_ns):
        result = {}
        for category, pose in poses.items():
            key = (camera_id, category)
            identity = (camera_frame, pose.get('tag_id'), pose.get('family'), pose.get('tag_size_m'))
            previous = self.last.get(key)
            if previous is not None and previous[0] != identity:
                self.last.pop(key)
                previous = None
            item = deepcopy(pose)
            item.update(buffered=False, measurement_stamp_ns=0, measurement_frame_number=-1)
            if pose.get('valid') is True and not pose.get('buffered', False):
                item.update(measurement_stamp_ns=stamp_ns,
                            measurement_frame_number=pose.get('frame_id') if pose.get('frame_id') is not None else -1)
                if (self.hold_ns and 0 < stamp_ns <= now_ns
                        and (previous is None or stamp_ns > previous[1])):
                    self.last[key] = (identity, stamp_ns, deepcopy(item))
            elif pose.get('reason') == 'TAG NOT FOUND':
                if (previous is not None and self.hold_ns and previous[1] <= stamp_ns
                        and 0 <= now_ns - previous[1] <= self.hold_ns):
                    # Keep the original measurement stamp and frame number.
                    item = deepcopy(previous[2])
                    item.update(valid=False, buffered=True, reason='BUFFERED: TAG NOT FOUND',
                                frame_id=pose.get('frame_id'))
                elif previous is not None and now_ns - previous[1] > self.hold_ns:
                    self.last.pop(key)
            else:
                # No buffering of errors, shutdown, rejected PnP or duplicate IDs.
                self.last.pop(key, None)
            result[category] = item
        return result
