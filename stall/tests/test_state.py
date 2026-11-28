from stall.state import StallState, save_state, load_state, boot_restore


def test_save_load_roundtrip(tmp_path):
    p = tmp_path / "sub" / "s.json"
    st = StallState(mode="LOOP", pose="LANE", drum="GRIPPED", cycle=2,
                    cycles_total=5, step="x", busy=True, lane_axis_imu=3.8)
    save_state(st, p)
    assert load_state(p) == st
    assert not list(p.parent.glob("*.tmp"))


def test_corrupt_file_returns_none(tmp_path):
    p = tmp_path / "s.json"
    p.write_text("{bad")
    assert load_state(p) is None
    assert load_state(tmp_path / "missing.json") is None


def test_boot_home_idle_restores():
    s = boot_restore(StallState(mode="IDLE", pose="HOME", drum="AT_PICKUP"), 93.8)
    assert (s.pose, s.drum, s.mode) == ("HOME", "AT_PICKUP", "IDLE")
    assert abs(s.lane_axis_imu - 3.8) < 1e-9
    assert s.pose_confirmed is True


def test_boot_mid_mission_is_error():
    s = boot_restore(StallState(mode="LOOP", pose="LANE", busy=True), 93.8)
    assert s.mode == "ERROR" and s.pose == "UNKNOWN" and not s.busy
    assert s.last_error.startswith("The AGV was interrupted")


def test_boot_no_file_is_error():
    s = boot_restore(None, 10.0)
    assert s.mode == "ERROR" and s.pose == "UNKNOWN"


def test_boot_home_without_imu_is_error():
    s = boot_restore(StallState(mode="IDLE", pose="HOME"), None)
    assert s.mode == "ERROR" and "IMU" in s.last_error


def test_lane_axis_wraps():
    s = boot_restore(StallState(mode="IDLE", pose="HOME"), -170.0)
    assert abs(s.lane_axis_imu - 100.0) < 1e-9


def test_boot_aborted_saved_state_is_error():
    s = boot_restore(StallState(mode="ABORTED", pose="HOME", drum="AT_PICKUP"), 93.8)
    assert s.mode == "ERROR" and s.pose == "UNKNOWN"


def test_boot_idle_not_home_is_error():
    s = boot_restore(StallState(mode="IDLE", pose="LANE_WEST", drum="AT_PICKUP"), 93.8)
    assert s.mode == "ERROR" and s.pose == "UNKNOWN"
