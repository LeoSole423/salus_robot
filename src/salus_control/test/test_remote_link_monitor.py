from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock
from urllib.error import HTTPError, URLError

import pytest

from salus_control.remote_link_monitor import NoRedirect, reachable


@pytest.mark.parametrize(
    "status, expected", [(200, False), (204, True), (302, False), (503, False)],
)
def test_link_probe_requires_success_from_configured_endpoint(status, expected):
    opener = Mock()
    opener.open.return_value = nullcontext(SimpleNamespace(status=status))
    assert reachable(opener, "https://operator.example/health") is expected
    request = opener.open.call_args.args[0]
    assert request.get_header("User-agent") == "SALUS-Remote-Link/1.0"
    assert request.full_url == "https://operator.example/health"
    assert opener.open.call_args.kwargs["timeout"] == 2.0


@pytest.mark.parametrize(
    "failure", [TimeoutError(), URLError("offline"), HTTPError("", 503, "", {}, None)],
)
def test_link_probe_counts_transport_and_http_errors_as_failures(failure):
    opener = Mock()
    opener.open.side_effect = failure
    assert not reachable(opener, "https://operator.example/health")


def test_redirect_is_not_an_alternate_link():
    assert NoRedirect().redirect_request(None, None, 302, "", {}, "https://other.example") is None
