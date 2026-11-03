"""Lab camera identities, addresses and capture defaults by serial."""

MAIN_CAMERA_ID = "19476401"
SECONDARY_CAMERA_ID = "21440326"
CAMERA_ADDRESSES = {
    MAIN_CAMERA_ID: "10.0.0.51",
    SECONDARY_CAMERA_ID: "10.0.0.52",
}
# Absolute gain prevents the increase accumulating each time capture restarts.
# Each stop adds 20 * log10(2) dB to the previous 0 dB baseline.
CAMERA_GAIN_DB = {
    MAIN_CAMERA_ID: 12.0412,       # 5 MP: two stops.
    SECONDARY_CAMERA_ID: 24.0824,  # 12 MP: four stops.
}


def camera_id_for_address(address):
    for serial, ip in CAMERA_ADDRESSES.items():
        if address in (serial, ip):
            return serial
    raise ValueError(f"Unknown camera {address!r}; expected one of {CAMERA_ADDRESSES}.")
