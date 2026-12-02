"""Observe the operator service from the rover, independent of browser sessions."""

import time
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from .link_loss_pause import LinkLossPause


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def reachable(opener, url: str) -> bool:
    try:
        request = Request(url, method="GET", headers={"User-Agent": "SALUS-Remote-Link/1.0"})
        with opener.open(request, timeout=2.0) as response:
            return response.status == 204
    except (OSError, URLError):
        return False


class RemoteLinkMonitor(Node):
    def __init__(self) -> None:
        super().__init__("salus_remote_link_monitor")
        self._url = str(self.declare_parameter("operator_health_url", "").value)
        target = urlsplit(self._url)
        if (target.scheme not in {"http", "https"} or not target.hostname
                or target.username or target.password):
            raise ValueError("operator_health_url must be an HTTP(S) URL without credentials")
        self._opener = build_opener(ProxyHandler({}), NoRedirect())
        self._policy = LinkLossPause()
        self.create_service(SetBool, "~/set_paused", self._set_paused)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._link = self.create_publisher(Bool, "/salus/remote_link_connected", qos)
        self._pause = self.create_publisher(Bool, "/salus/remote_link_pause_due", qos)
        self.create_timer(5.0, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _set_paused(
        self, request: SetBool.Request, response: SetBool.Response,
    ) -> SetBool.Response:
        if not request.data and (
            not self._policy.paused or not reachable(self._opener, self._url)
        ):
            response.message = "Link pause is inactive or the operator endpoint is unreachable"
            return response
        self._policy = LinkLossPause(paused=request.data)
        self._pause.publish(Bool(data=request.data))
        if not request.data:
            self._link.publish(Bool(data=True))
        response.success = True
        return response

    def _tick(self) -> None:
        connected = reachable(self._opener, self._url)
        self._policy = self._policy.observe(connected=connected, now_s=time.monotonic())
        self._link.publish(Bool(data=connected))
        self._pause.publish(Bool(data=self._policy.paused))


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = RemoteLinkMonitor()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
