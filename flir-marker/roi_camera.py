"""Aravis hardware ROI changes with stream replacement and frame-header checks."""
import gc
import math

from camera import Camera, atomic_json, unpack_bayer
from roi_tracking import roi_header_kind

# Exact device/firmware pairs with observed duplicated-Y ROI metadata.
# This gates a checked workaround, not a claim about where the metadata bug originates.
DUPLICATED_Y_HEADER_EVIDENCE = {
    ('19476401', '1702.2.1.0'): 'metadata-v3-20261016-004539Z: raw GVSP header and image registration',
    ('19476401', '2103.0.340.0'): '20261026T201825/201955: repeated ROI Y=X with matching requested X/dimensions and Bayer payload',
    ('21440326', '2103.0.333.0'): '20261023T021040/021125/021405: repeated ROI Y=X with matching dimensions/payload',
}


class ROICamera(Camera):
    def open(self):
        super().open()
        self.roi = tuple(self.c.get_region())
        self.roi_changes = 0
        self.last_rejection = None
        self.firmware = self.c.get_string('DeviceFirmwareVersion')
        self.known_y_quirk = (self.c.get_device_serial_number(), self.firmware) in DUPLICATED_Y_HEADER_EVIDENCE
        self.header_y_corrections = 0
        self.offset_increments = tuple(math.lcm(2, int(self.c.get_integer_increment(n)))
                                       for n in ("OffsetX", "OffsetY"))
        self.dimension_increments = tuple(int(self.c.get_integer_increment(n)) for n in ("Width", "Height"))
        self.bounds = {n: list(self.c.get_integer_bounds(n)) for n in ("Width", "Height", "OffsetX", "OffsetY")}
        atomic_json(self.out / "roi-capabilities.json", {
            "bounds_at_full_frame": self.bounds, "offset_increments": self.offset_increments,
            "dimension_increments": self.dimension_increments, "method": "stop, replace stream, set ROI, verify, restart",
            "firmware": self.firmware, "known_y_header_quirk": self.known_y_quirk,
            "gain_bounds_db":list(self.c.get_gain_bounds()),
            "gain_selector":self.c.get_string("GainSelector"),
            "throughput_limit_Bps":self.c.get_integer("DeviceLinkThroughputLimit"),
            "throughput_bounds_Bps":list(self.c.get_integer_bounds("DeviceLinkThroughputLimit")),
            "packet_size":self.c.gv_get_packet_size(), "packet_delay":self.c.get_integer("GevSCPD") })

    def set_roi(self, roi):
        roi = tuple(int(v) for v in roi)
        if roi == self.roi:
            return False
        x, y, w, h = roi
        if (x < 0 or y < 0 or w < 64 or h < 64 or x+w > self.shape[0] or y+h > self.shape[1]
                or any(v % inc for v, inc in zip((x, y), self.offset_increments))
                or any(v % inc for v, inc in zip((w, h), self.dimension_increments))):
            raise ValueError("ROI violates sensor bounds, Bayer phase or increments")
        self.c.stop_acquisition()
        self.stream = None
        gc.collect()
        # Offsets must be zero before expanding dimensions.
        self.c.set_integer("OffsetX", 0)
        self.c.set_integer("OffsetY", 0)
        self.c.set_integer("Width", w)
        self.c.set_integer("Height", h)
        self.c.set_integer("OffsetX", x)
        self.c.set_integer("OffsetY", y)
        actual = tuple(self.c.get_region())
        if actual != roi or self.c.get_payload() != w*h:
            raise RuntimeError(f"Hardware ROI/payload readback mismatch: requested {roi}, got {actual}")
        self.roi = actual
        self.stream = self.c.create_stream(None, None)
        for _ in range(8):
            self.stream.push_buffer(self.A.Buffer.new_allocate(w*h))
        self.c.start_acquisition()
        self.roi_changes += 1
        return True

    def read(self):
        b = self.stream.timeout_pop_buffer(200000)
        if b is None:
            self.timeouts += 1
            return None
        while True:
            newer = self.stream.try_pop_buffer()
            if newer is None:
                break
            if b.get_status() != self.A.BufferStatus.SUCCESS:
                self.bad += 1
            self.stream.push_buffer(b)
            self.discarded += 1
            b = newer
        try:
            if b.get_status() != self.A.BufferStatus.SUCCESS:
                self.bad += 1
                self.last_rejection = {"reason":"buffer status", "status":int(b.get_status()), "expected_roi":self.roi}
                return None
            actual = (b.get_image_x(), b.get_image_y(), b.get_image_width(), b.get_image_height())
            header_kind = roi_header_kind(actual, self.roi, self.known_y_quirk)
            correction = None
            readback = None
            if header_kind == 'firmware-y-duplicates-x':
                # Header X/width/height must already match. Confirm the entire
                # active ROI freshly before replacing ONLY the duplicated Y.
                readback = tuple(self.c.get_region())
                if readback != self.roi:
                    header_kind = None
                else:
                    correction = {"header_roi":actual, "readback_roi":readback,
                        "camera_id":self.serial, "firmware":self.firmware,
                        "validation":"fresh full ROI readback plus header X/dimensions and exact payload size",
                        "evidence":DUPLICATED_Y_HEADER_EVIDENCE[(self.serial, self.firmware)]}
            if header_kind is None:
                self.bad += 1
                self.bad_payloads += 1
                self.last_rejection = {"reason":"ROI header mismatch", "header_roi":actual, "expected_roi":self.roi,
                                       "payload_bytes":len(b.get_data()), "camera_id":self.serial,
                                       "firmware":self.firmware, "known_y_header_quirk":self.known_y_quirk,
                                       "readback_roi":readback}
                if self.bad_payloads <= 3:
                    atomic_json(self.out / f"rejected-buffer-{self.bad_payloads}.json", self.last_rejection)
                return None
            raw = unpack_bayer(b.get_data(), self.roi[2], self.roi[3])
            if raw is None:
                self.bad += 1
                self.bad_payloads += 1
                self.last_rejection = {"reason":"payload length", "header_roi":actual, "payload_bytes":len(b.get_data())}
                return None
            if correction is not None:
                # Count/document only corrections that yielded an accepted image.
                self.header_y_corrections += 1
                if self.header_y_corrections == 1:
                    atomic_json(self.out/'first-header-y-correction.json', correction)
            self.good += 1
            self.last_frame_id = int(b.get_frame_id())
            self.last_timestamp_ns = int(b.get_timestamp())
            return raw
        finally:
            self.stream.push_buffer(b)

    def close(self):
        errors = []
        if self.c is not None and self.original is not None:
            try:
                self.c.stop_acquisition()
                self.stream = None
                gc.collect()
                self.c.set_integer("OffsetX", 0)
                self.c.set_integer("OffsetY", 0)
            except Exception as exc:
                errors.append("ROI restoration preparation: " + str(exc))
        return errors+super().close()
