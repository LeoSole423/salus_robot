from types import SimpleNamespace
from unittest.mock import Mock

from salus_interfaces.srv import GetNavState, GetRouteMissionState
from salus_web.ros_gateway import CockpitRosGateway


def test_timeout_of_one_authority_keeps_known_paused_route_recording(monkeypatch):
    response = GetRouteMissionState.Response()
    response.ok = True
    response.active = False
    response.paused = True
    ready = Mock()
    ready.done.return_value = True
    ready.result.return_value = response
    stalled = Mock()
    stalled.done.return_value = False
    client = Mock()
    client.service_is_ready.return_value = True
    subject = SimpleNamespace(_recording_futures=[ready, stalled, None],
        _recording_last_poll=0, _recordings=Mock(),
        _service_clients={"get_route_state": client, "get_patrol_state": client, "get_nav_state": client})
    monkeypatch.setattr('salus_web.ros_gateway.time.monotonic', lambda: 10)
    CockpitRosGateway._poll_recording_mission(subject)
    stalled.cancel.assert_called_once()
    subject._recordings.observe.assert_called_once_with(True)


def test_unavailable_authorities_never_invent_idle_state():
    client = Mock()
    client.service_is_ready.return_value = False
    subject = SimpleNamespace(_recording_futures=None, _recordings=Mock(),
        _service_clients={"get_route_state": client, "get_patrol_state": client, "get_nav_state": client})
    CockpitRosGateway._poll_recording_mission(subject)
    subject._recordings.observe.assert_called_once_with(None)

def test_manual_driving_requests_capture_without_a_route():
    client = Mock()
    future = Mock()
    future.done.return_value = True
    future.result.return_value = GetNavState.Response(ok=True, manual_enabled=True)
    subject = SimpleNamespace(
        _recording_futures=[None, None, future], _recordings=Mock(),
        _service_clients=dict.fromkeys(("get_route_state", "get_patrol_state", "get_nav_state"), client),
    )
    CockpitRosGateway._poll_recording_mission(subject)
    subject._recordings.observe.assert_called_once_with(True)
