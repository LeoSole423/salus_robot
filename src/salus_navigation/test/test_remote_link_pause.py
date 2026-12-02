from threading import Lock
from types import SimpleNamespace
from unittest.mock import Mock

from salus_interfaces.msg import CmdVelFinal
from salus_navigation.nav_command_server import NavCommandServer
from std_msgs.msg import Bool


def test_link_loss_cancels_once_without_an_emergency_brake():
    node = SimpleNamespace(
        _lock=Lock(), _remote_link_paused=False, _cancel_goal=Mock(), _event=Mock(),
    )
    NavCommandServer._on_remote_link_pause(node, Bool(data=True))
    NavCommandServer._on_remote_link_pause(node, Bool(data=True))
    NavCommandServer._on_remote_link_pause(node, Bool(data=False))
    assert node._remote_link_paused
    node._cancel_goal.assert_called_once_with("remote link timeout", apply_brake=False)


def test_paused_autonomy_publishes_zero_and_keeps_safety_brake():
    node = SimpleNamespace(_remote_link_paused=True, _final_pub=Mock())
    motion = CmdVelFinal(source=CmdVelFinal.SOURCE_AUTO)
    motion.twist.linear.x = 1.0
    NavCommandServer._publish(node, motion)
    outgoing = node._final_pub.publish.call_args.args[0]
    assert outgoing.twist.linear.x == 0.0
    assert outgoing.brake_pct == 0

    brake = CmdVelFinal(source=CmdVelFinal.SOURCE_SAFETY, brake_pct=100)
    NavCommandServer._publish(node, brake)
    node._final_pub.publish.assert_called_with(brake)
