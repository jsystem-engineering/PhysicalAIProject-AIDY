"""VL53L1X distance. read_front_mm() -> calibrated FRONT-EDGE distance in mm, or None if invalid."""
import statistics
import config

_tof = None
_dry = False


def init(dry_run=False):
    global _tof, _dry
    _dry = dry_run
    if dry_run:
        return
    import VL53L1X
    _tof = VL53L1X.VL53L1X(i2c_bus=config.LIDAR_I2C_BUS, i2c_address=config.LIDAR_I2C_ADDRESS)
    _tof.open()
    _tof.start_ranging(config.LIDAR_MODE)


def _one_raw():
    if _dry:
        import vehicle_controller
        return 1500 - vehicle_controller.sim_travel_mm() + (config.LIDAR_TO_FRONT_EDGE_MM or 0)
    return _tof.get_distance()


def read_raw_mm():
    """Median sensor reading, or None if any sample is out of the valid range."""
    vals = []
    for _ in range(config.LIDAR_SAMPLES):
        try:
            v = _one_raw()
        except Exception:
            return None
        if v is None or not (config.LIDAR_MIN_VALID_MM <= v <= config.LIDAR_MAX_VALID_MM):
            return None
        vals.append(v)
    return statistics.median(vals)


def read_front_mm(offset_mm=None):
    """Front-edge distance = sensor reading - offset. Refuses to guess: None if the
    reading is invalid or the offset has not been calibrated."""
    off = config.LIDAR_TO_FRONT_EDGE_MM if offset_mm is None else offset_mm
    raw = read_raw_mm()
    if raw is None or off is None:
        return None
    return raw - off


def close():
    global _tof
    if _tof is not None:
        try:
            _tof.stop_ranging()
            _tof.close()
        except Exception:
            pass
        _tof = None
