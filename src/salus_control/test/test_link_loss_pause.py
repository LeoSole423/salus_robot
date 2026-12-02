from salus_control.link_loss_pause import LinkLossPause


def test_continuous_link_loss_pauses_at_fifteen_minutes():
    state = LinkLossPause().observe(connected=False, now_s=100)
    assert not state.observe(connected=False, now_s=999.9).paused
    assert state.observe(connected=False, now_s=1000).paused


def test_restored_link_discards_previous_outage_before_timeout():
    state = LinkLossPause().observe(connected=False, now_s=100)
    state = state.observe(connected=True, now_s=999)
    state = state.observe(connected=False, now_s=1000)
    assert state.disconnected_since_s == 1000
    assert not state.observe(connected=False, now_s=1899).paused


def test_reconnecting_after_timeout_does_not_clear_pause():
    state = LinkLossPause().observe(connected=False, now_s=100)
    state = state.observe(connected=False, now_s=1000)
    assert state.observe(connected=True, now_s=1001).paused


def test_motion_hold_releases_traction_but_preserves_existing_brake():
    from salus_control.control_logic import DesiredCommand, apply_link_loss_pause, safe_command

    driving = DesiredCommand(drive_enabled=True, speed_mps=1.0)
    braking = DesiredCommand(brake_pct=60)
    emergency = DesiredCommand(estop=True)
    assert apply_link_loss_pause(driving, paused=False) is driving
    assert apply_link_loss_pause(driving, paused=True) == safe_command()
    assert apply_link_loss_pause(braking, paused=True) is braking
    assert apply_link_loss_pause(emergency, paused=True) is emergency
