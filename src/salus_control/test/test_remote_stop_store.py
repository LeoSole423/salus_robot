import pytest

from salus_control.remote_stop_store import RemoteStopStore


def test_stop_survives_controller_recreation_and_rearm_clears_it(tmp_path):
    path = str(tmp_path / "runtime" / "remote-stop")
    assert not RemoteStopStore(path).load()
    RemoteStopStore(path).save(True)
    assert RemoteStopStore(path).load()
    RemoteStopStore(path).save(False)
    assert not RemoteStopStore(path).load()


def test_invalid_state_does_not_release_stop(tmp_path):
    path = tmp_path / "remote-stop"
    path.write_bytes(b"partial")
    assert RemoteStopStore(str(path)).load()


def test_failed_replace_preserves_the_latch(tmp_path, monkeypatch):
    path = tmp_path / "remote-stop"
    store = RemoteStopStore(str(path))
    store.save(True)

    def fail(*_args):
        raise OSError("replace failed")

    monkeypatch.setattr("salus_control.remote_stop_store.os.replace", fail)
    with pytest.raises(OSError):
        store.save(False)
    assert store.load()
    assert list(tmp_path.iterdir()) == [path]


def test_uncommissioned_uart_state_keeps_traction_inhibited(tmp_path):
    store = RemoteStopStore(str(tmp_path / "remote-stop"))
    assert store.load(fail_closed_if_missing=True)
    store.save(False)
    assert not store.load(fail_closed_if_missing=True)
