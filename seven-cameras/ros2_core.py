"""SDK/ROS-free conversion and fresh-view selection for the ROS 2 bridge.

This is a selector, not a synchronized or uncertainty-weighted pose fusion.
All time values from camera hosts remain opaque, except durations in one host.
"""
from collections import OrderedDict
import hashlib
import json
import math


# Reserve 50 ms before expiry when choosing between measured views: a 30 Hz
# bridge update takes about 33 ms, with additional subscriber scheduling delay.
# This affects selection only; the configured measurement-age limit still holds.
NEAR_EXPIRY_HEADROOM_S = .05


def matrix(value):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError('Expected a 4x4 rigid transform')
    result = [[float(x) for x in row] for row in value]
    if any(len(row) != 4 for row in result) or not all(math.isfinite(x) for row in result for x in row):
        raise ValueError('Transform must be finite and 4x4')
    if max(abs(result[3][i] - (1 if i == 3 else 0)) for i in range(4)) > 1e-6:
        raise ValueError('Invalid homogeneous row')
    for i in range(3):
        for j in range(3):
            if abs(sum(result[k][i]*result[k][j] for k in range(3)) - (i == j)) > 1e-4:
                raise ValueError('Rotation is not orthonormal')
    r = result
    determinant = (r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
                   - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
                   + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]))
    if abs(determinant - 1) > 1e-4:
        raise ValueError('Rotation must be proper')
    return result


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(a):
    return [[a[j][i] for j in range(3)] + [-sum(a[j][i]*a[j][3] for j in range(3))]
            for i in range(3)] + [[0., 0., 0., 1.]]


def quaternion(a):
    """Return normalized xyzw, including rotations close to 180 degrees."""
    trace = sum(a[i][i] for i in range(3))
    if trace > 0:
        s = math.sqrt(trace + 1.) * 2
        q = [(a[2][1]-a[1][2])/s, (a[0][2]-a[2][0])/s, (a[1][0]-a[0][1])/s, s/4]
    else:
        i = max(range(3), key=lambda k: a[k][k]); j = (i+1) % 3; k = (i+2) % 3
        s = math.sqrt(max(0., 1+a[i][i]-a[j][j]-a[k][k])) * 2
        q = [0., 0., 0., 0.]; q[i] = s/4
        q[j] = (a[j][i]+a[i][j])/s; q[k] = (a[k][i]+a[i][k])/s
        q[3] = (a[k][j]-a[j][k])/s
    length = math.sqrt(sum(x*x for x in q))
    return [x/length for x in q]


def number(value, name, minimum=0.):
    if isinstance(value, bool):
        raise ValueError('Invalid '+name)
    x = float(value)
    if not math.isfinite(x) or x < minimum:
        raise ValueError('Invalid '+name)
    return x


class PoseSelector:
    def __init__(self, bundle, sizes, profile, main='flir-5mp', max_age=.25, pins=None, max_pair_skew=.1):
        self.bundle = bundle; self.sizes = sizes; self.profile = profile; self.main = main
        self.calibration_hash = hashlib.sha256(json.dumps(bundle, sort_keys=True).encode()).hexdigest()
        self.max_age = number(max_age, 'max age', .001)
        if self.max_age > .25:
            raise ValueError('Freshness may be tightened but not extended beyond 250 ms')
        self.max_pair_skew = number(max_pair_skew, 'maximum pair skew', .001)
        if self.max_pair_skew > .25:
            raise ValueError('Maximum pair skew must not exceed 250 ms')
        self.transforms = {n: matrix(c['T_reference_camera']) for n, c in bundle['cameras'].items()}
        if main not in self.transforms:
            raise ValueError('Unknown main camera')
        self.main_T_reference = inverse(self.transforms[main])
        self.pins = pins or {}
        if any(n and n not in self.transforms for n in self.pins.values()):
            raise ValueError('Unknown pinned camera')
        self.frames = OrderedDict(); self.latest = {}; self.selected = {}; self.published = OrderedDict()

    def process(self, packet, now_ns, monotonic_s, transport_age_s=0.):
        status = dict(schema=1, frame_id='flir_camera_optical_frame' if self.main == 'flir-5mp' else self.main.replace('-', '_')+'_optical_frame',
                      main_camera=self.main, reference=self.bundle['reference'], profile=self.profile,
                      tag_sizes_m=self.sizes, calibration_id=self.bundle['id'], calibration_provisional=True,
                      calibration_sha256=self.calibration_hash, tag_frame_convention='x_right_y_up_z_out',
                      timing_validated=False, absolute_accuracy_verified=False,
                      method='fresh_view_selection_with_30ms_hysteresis_expiry_headroom_and_pair_skew', covariance_available=False,
                      timestamp_note='Local ROS estimate of reported host receipt, NOT synchronized exposure. Native clocks retained in frame metadata.',
                      pair_valid=False, pair_skew_s=None, max_pair_skew_s=self.max_pair_skew,
                      targets={}, rejected=[], source_errors=packet.get('errors', []))
        raw = []; choices = {1: [], 7: []}; duplicate = set()
        if packet.get('state') != 'running':
            return self.unavailable(status, 'source_stopped'), raw, []
        if (packet.get('schema') != 1 or packet.get('profile') != self.profile
                or packet.get('tag_sizes_m') != self.sizes or packet.get('reference') != self.bundle['reference']):
            return self.unavailable(status, 'configuration_mismatch'), raw, []
        for name, obs in packet.get('observations', {}).items():
            try:
                if name not in self.transforms or obs.get('camera') != name:
                    raise ValueError('Unknown/mismatched camera identity')
                if (obs.get('calibration_id') != self.bundle['id'] or obs.get('reference') != self.bundle['reference']
                        or obs.get('profile', self.profile) != self.profile):
                    raise ValueError('Observation calibration/profile mismatch')
                if packet.get('cameras', {}).get(name, {}).get('state') != 'receiving' or obs.get('fresh') is not True:
                    raise ValueError('Camera not fresh/receiving')
                frame = obs['frame']; epoch = frame['epoch']; frame_id = frame['frame_id']; received = frame['received_ns']
                if not isinstance(epoch, str) or not epoch or not isinstance(frame_id, int) or not isinstance(received, int) or received <= 0:
                    raise ValueError('Invalid acquisition epoch/frame identity')
                key = (name, epoch, frame_id, received)
                age = number(obs['age_s'], 'frame age') + number(transport_age_s, 'transport age')
                # Kinect reports this separately before JPEG decoding; retain that cost.
                if frame.get('host_receipt_ns') is not None:
                    receipt = int(frame['host_receipt_ns'])
                    if not 0 < receipt <= received:
                        raise ValueError('Invalid native host receipt timestamp')
                    age += (received-receipt)/1e9
                previous = self.latest.get(name)
                if previous and previous[0] == epoch and (received < previous[1] or (received == previous[1] and key != previous[2])):
                    raise ValueError('Reordered/reversed frame in acquisition epoch')
                is_new = key not in self.frames
                if is_new:
                    self.latest[name] = (epoch, received, key)
                    self.frames[key] = (monotonic_s, age, max(0, now_ns-round(age*1e9)))
                    while len(self.frames) > 4096:
                        self.frames.popitem(last=False)
                first_seen, first_age, stamp = self.frames[key]
                age = max(age, first_age + max(0., monotonic_s-first_seen))
                if age > self.max_age:
                    raise ValueError('Frame older than freshness bound')
                identities = [t.get('tag_id') for t in obs.get('tags', [])]
                for tag in obs.get('tags', []):
                    tag_id = tag.get('tag_id')
                    if tag_id not in choices:
                        continue
                    if tag.get('duplicate_id') or identities.count(tag_id) > 1:
                        duplicate.add(tag_id)
                        continue
                    try:
                        if (tag.get('family') != 'tag36h11' or tag.get('pose_valid') is not True
                                or tag.get('ambiguous') or tag.get('buffered')):
                            raise ValueError('Invalid/ambiguous/held pose')
                        if abs(number(tag['size_m'], 'tag size', .001) - self.sizes[str(tag_id)]) > 1e-9:
                            raise ValueError('Wrong metric tag size')
                        rms = number(tag['rms_px'], 'reprojection RMS')
                        if rms > 2:
                            raise ValueError('Reprojection RMS exceeds 2 pixels')
                        camera_T_tag = matrix(tag['T_camera_tag'])
                        if camera_T_tag[2][3] <= 0:
                            raise ValueError('Nonpositive camera depth')
                        main_T_tag = multiply(self.main_T_reference, multiply(self.transforms[name], camera_T_tag))
                        # Recompute using frozen extrinsics instead of trusting an arbitrary reference pose.
                        value = dict(tag_id=tag_id, size_m=tag['size_m'], camera=name, frame=frame,
                                     T_main_tag=main_T_tag, age_s=age, stamp_ns=stamp, rms_px=rms,
                                     frame_key=list(key), score=age+.01*rms)
                        choices[tag_id].append(value)
                        if is_new:
                            raw.append(value)
                    except (ValueError, TypeError, KeyError, OverflowError) as exc:
                        status['rejected'].append(dict(camera=name, tag_id=tag_id, reason=str(exc)))
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                status['rejected'].append(dict(camera=name, reason=str(exc)))
        role_options = {}; selected = {}
        for role, tag_id in [('object', 7), ('robot', 1)]:
            options = [] if tag_id in duplicate else choices[tag_id]
            pin = self.pins.get(role)
            if pin:
                options = [v for v in options if v['camera'] == pin]
            role_options[role] = options
            if not options:
                status['targets'][role] = dict(tag_id=tag_id, valid=False,
                                              reason='duplicate_id' if tag_id in duplicate else 'no_fresh_unambiguous_pose')
                self.selected.pop(role, None)
                continue
            best = min(options, key=lambda v: (v['score'], v['camera']))
            current = next((v for v in options if v['camera'] == self.selected.get(role)), None)
            hysteresis_age_limit = max(0., self.max_age-NEAR_EXPIRY_HEADROOM_S)
            if best['age_s'] > hysteresis_age_limit:
                # Do not retain an older view near expiry, even when its lower
                # reprojection error or hysteresis would otherwise win. Keep
                # the freshest valid option if every view is near the limit.
                best = min(options, key=lambda v: (v['age_s'], v['rms_px'], v['camera']))
            elif (current and current['age_s'] <= hysteresis_age_limit
                  and current['score'] <= best['score']+.03):
                best = current
            selected[role] = best
        if len(selected) == 2:
            def pair_skew(pair):
                return abs(pair[0]['stamp_ns']-pair[1]['stamp_ns'])/1e9

            chosen = (selected['object'], selected['robot'])
            if pair_skew(chosen) > self.max_pair_skew:
                # Keep the usual view choices whenever they form a usable pair.
                # Otherwise choose only among already validated, fresh views;
                # never alter acquisition stamps or silently bypass camera pins.
                compatible = [(obj, robot) for obj in role_options['object']
                              for robot in role_options['robot']
                              if pair_skew((obj, robot)) <= self.max_pair_skew]
                if compatible:
                    chosen = min(compatible, key=lambda pair: (
                        max(v['age_s'] for v in pair), sum(v['score'] for v in pair),
                        pair_skew(pair), pair[0]['camera'], pair[1]['camera']))
                    selected['object'], selected['robot'] = chosen
            status['pair_skew_s'] = pair_skew(chosen)
            status['pair_valid'] = status['pair_skew_s'] <= self.max_pair_skew
        updates = []
        for role, best in selected.items():
            # Individual measurements remain useful even when no compatible
            # object/robot pair exists, for example when recording an object pose.
            self.selected[role] = best['camera']
            status['targets'][role] = dict(best, valid=True, reason='measured', role=role)
            key = (role, *best['frame_key'])
            if key not in self.published:
                updates.append(dict(best, role=role)); self.published[key] = True
        # Never publish raw data for a tag currently marked physically duplicated.
        raw = [v for v in raw if v['tag_id'] not in duplicate]
        while len(self.published) > 8192:
            self.published.popitem(last=False)
        return status, raw, updates

    @staticmethod
    def unavailable(status, reason):
        status['pair_valid'] = False; status['pair_skew_s'] = None
        status['targets'] = {role: dict(tag_id=tag_id, valid=False, reason=reason)
                             for role, tag_id in [('object', 7), ('robot', 1)]}
        return status


def demo_packet(bundle, sizes, profile, main, sequence):
    """Synthetic camera-free fixture; never opens a camera or robot API."""
    import time
    tags = []
    for tag_id, x in [(7, .2), (1, -.2)]:
        t = [[1., 0., 0., x], [0., 1., 0., .1], [0., 0., 1., 2.], [0., 0., 0., 1.]]
        tags.append(dict(tag_id=tag_id, size_m=sizes[str(tag_id)], family='tag36h11', pose_valid=True,
                         ambiguous=False, duplicate_id=False, rms_px=.2, T_camera_tag=t))
    return dict(schema=1, state='running', reference=bundle['reference'], profile=profile, tag_sizes_m=sizes,
                cameras={main: dict(state='receiving')}, errors=[], observations={main: dict(camera=main,
                calibration_id=bundle['id'], reference=bundle['reference'], profile=profile, fresh=True, age_s=0.,
                frame=dict(epoch='synthetic', frame_id=sequence, received_ns=time.monotonic_ns(),
                           timestamp_domain='synthetic; no physical camera'), tags=tags)})
