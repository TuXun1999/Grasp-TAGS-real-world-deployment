"""Adam's hardware-ROI feedback design, adapted to two same-frame ROS tags.

Native pixels only. No pose filtering/prediction or mixing observations from
different frames. Camera header validation follows the original ROI tracker.
"""
from collections import deque
import math

import numpy as np

CROP_SIZES = (0, 256, 512, 768, 1024, 1536)


def roi_header_kind(header, expected, known_y_quirk=False):
    header, expected = tuple(header), tuple(expected)
    if header == expected:
        return "exact"
    # The caller gates this observed metadata pattern by device/firmware and
    # must verify the active camera ROI before accepting a corrected Y.
    x, y, w, h = expected
    if known_y_quirk and header == (x, x, w, h):
        return "firmware-y-duplicates-x"
    return None


class TwoTagROIController:
    """Track one assigned category, or enclose both tags when no assignment is set.

    Track both tags when present, otherwise track the visible object/robot tag.
    With tracked_category set, ignore the other tag and do not search for it.
    Three frames with NO tag corners trigger full-frame reacquisition. While
    tracking one tag, periodically search full-frame for the missing tag.
    Normal crop moves are capped at 4 Hz; returning from a full-frame search
    can crop immediately. Invalid PnP poses may supply ROI corners, but never
    become valid published measurements just because they are tracked.
    """
    def __init__(self, sensor, size=512, offset_increments=(4, 2),
                 dimension_increments=(4, 2), margin=24, *, reacquire_interval_s=2.,
                 tracked_category=None):
        if not math.isfinite(reacquire_interval_s) or reacquire_interval_s < 0:
            raise ValueError("reacquire_interval_s must be finite and nonnegative.")
        if tracked_category not in (None, 'object', 'robot'):
            raise ValueError("tracked_category must be object, robot, or None.")
        self.categories = (tracked_category,) if tracked_category else ('object', 'robot')
        self.full_roi = (0, 0, *sensor)
        self.size = size
        self.offset_increments = offset_increments
        self.dimension_increments = dimension_increments
        self.margin = margin
        self.misses = 0
        self.last_move = -math.inf
        self.reacquire_interval_s = reacquire_interval_s
        self.last_full_search = None

    def update(self, roi, poses, now):
        roi = tuple(roi)
        if self.size == 0:
            return self.full_roi, "FULL FRAME"
        if roi == self.full_roi or self.last_full_search is None:
            self.last_full_search = now
        found = []
        for category in self.categories:
            quad = np.asarray(poses.get(category, {}).get("corners_px", []), float)
            if quad.shape == (4, 2) and np.isfinite(quad).all():
                found.append((category, quad))
        if not found:
            self.misses += 1
            if self.misses >= 3 and roi != self.full_roi:
                self.last_move = now
                return self.full_roi, "REACQUIRING TAGS: NO TAG DETECTED"
            return roi, "WAITING FOR TAGS"
        self.misses = 0
        if (len(found) < len(self.categories) and roi != self.full_roi and self.reacquire_interval_s > 0
                and now - self.last_full_search >= self.reacquire_interval_s):
            self.last_move = now
            return self.full_roi, "SEARCHING FOR MISSING TAG"
        tracking = "TRACKING BOTH TAGS" if len(found) == 2 else f"TRACKING {found[0][0].upper()} TAG"
        corners = np.concatenate([quad for _, quad in found])
        low, high = corners.min(axis=0), corners.max(axis=0)
        dimensions = tuple(int(math.ceil(max(self.size, span + 2*self.margin)/inc)*inc)
                           for span, inc in zip(high-low, self.dimension_increments))
        sensor = self.full_roi[2:]
        if any(wanted > limit for wanted, limit in zip(dimensions, sensor)):
            if roi != self.full_roi:
                self.last_move = now
            return self.full_roi, "TAG REGION TOO LARGE"
        if now-self.last_move < .25 and roi != self.full_roi:
            return roi, tracking
        center = (low+high)/2
        current_center = np.asarray(roi[:2])+np.asarray(roi[2:])/2
        # Avoid restarting the camera for small changes in projected tag size.
        if roi != self.full_roi:
            dimensions = tuple(current if .75*current < required <= current else required
                               for required, current in zip(dimensions, roi[2:]))
        near_edge = np.any(low < np.asarray(roi[:2])+self.margin) or np.any(
            high > np.asarray(roi[:2])+np.asarray(roi[2:])-self.margin)
        error = center-current_center
        if dimensions == roi[2:] and not near_edge and np.max(np.abs(error)) <= max(16, min(dimensions)*.1):
            return roi, tracking
        offsets = tuple(max(0, min((limit-width)//inc*inc,
                                  int(round((value-width/2)/inc))*inc))
                        for value, limit, width, inc in zip(center, sensor, dimensions, self.offset_increments))
        desired = (*offsets, *dimensions)
        if desired != roi:
            self.last_move = now
        return desired, tracking


class FrameRates:
    """Processed images versus actual valid object/robot/both-tag measurements."""
    def __init__(self):
        self.samples = deque()

    def add(self, now, poses):
        self.samples.append((now, bool(poses["object"]["valid"]), bool(poses["robot"]["valid"])))
        return self.values(now)

    def values(self, now):
        while self.samples and now-self.samples[0][0] > 3:
            self.samples.popleft()
        result = dict(processed_hz=0., object_pose_hz=0., robot_pose_hz=0., complete_pose_hz=0.)
        if len(self.samples) < 2:
            return result
        elapsed = now-self.samples[0][0]
        if elapsed <= 0:
            return result
        events = list(self.samples)[1:]
        return dict(processed_hz=len(events)/elapsed,
                    object_pose_hz=sum(row[1] for row in events)/elapsed,
                    robot_pose_hz=sum(row[2] for row in events)/elapsed,
                    complete_pose_hz=sum(row[1] and row[2] for row in events)/elapsed)


class SensorRate:
    """Acquisition rate from camera timestamps/16-bit GigE frame IDs, not ROS Hz."""
    def __init__(self):
        self.samples = deque()
        self.previous_id = None
        self.unwrapped = 0

    def add(self, frame_id, timestamp_ns):
        if self.samples and (timestamp_ns <= self.samples[-1][0] or
                             not 0 < (frame_id-self.previous_id) % 65536 < 32768):
            self.__init__()
        if self.previous_id is not None:
            self.unwrapped += (frame_id-self.previous_id) % 65536
        self.previous_id = frame_id
        self.samples.append((timestamp_ns, self.unwrapped))
        while len(self.samples) > 2 and timestamp_ns-self.samples[0][0] > 3e9:
            self.samples.popleft()
        if len(self.samples) < 2:
            return 0.
        return (self.samples[-1][1]-self.samples[0][1])*1e9/(timestamp_ns-self.samples[0][0])
