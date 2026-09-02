from types import SimpleNamespace

from piper_bridge.model import PiperFeedback
from piper_bridge.sdk_adapter import PiperSdkAdapter


def healthy_feedback() -> PiperFeedback:
    return PiperFeedback(
        positions_rad=(0.0,) * 6,
        velocities_rad_s=(0.0,) * 6,
        efforts_nm=(0.0,) * 6,
        sdk_timestamp_s=1.0,
        joint_hz=50.0,
        status_hz=100.0,
        arm_status=0,
        ctrl_mode=1,
        motor_enabled=(True,) * 6,
        speed_sample_count=(1,) * 6,
    )


def test_resume_sends_explicit_resume_and_waits_for_normal_status(monkeypatch) -> None:
    calls = []
    fake_piper = SimpleNamespace(
        MotionCtrl_1=lambda *args: calls.append(args),
    )
    adapter = PiperSdkAdapter("can0", control_period_s=0.02)
    adapter._piper = fake_piper
    monkeypatch.setattr("piper_bridge.sdk_adapter.time.sleep", lambda _seconds: None)
    monkeypatch.setattr(
        adapter,
        "read_feedback",
        lambda require_speed_samples=False: healthy_feedback(),
    )

    feedback = adapter.resume(0.1)

    assert feedback.arm_status == 0
    assert calls == [(0x02, 0, 0)] * 5


def test_joint_command_uses_krushell_move_j_mit_high_follow_contract() -> None:
    calls = []
    fake_piper = SimpleNamespace(
        MotionCtrl_2=lambda *args: calls.append(("mode", args)),
        JointCtrl=lambda *args: calls.append(("joint", args)),
    )
    adapter = PiperSdkAdapter("can0", control_period_s=0.02)
    adapter._piper = fake_piper

    adapter.command_joint_positions((0.0, 1.5707963267948966, -1.5707963267948966, 0.0, 0.0, 0.0))

    assert calls[0] == ("mode", (0x01, 0x01, 0, 0xAD))
    assert calls[1] == ("joint", (0, 90000, -90000, 0, 0, 0))


def test_disable_repeats_until_all_motors_report_disabled(monkeypatch) -> None:
    reports = iter((True, True, False))
    calls = []
    fake_piper = SimpleNamespace(
        DisablePiper=lambda: calls.append("disable") or next(reports),
    )
    adapter = PiperSdkAdapter("can0", control_period_s=0.02)
    adapter._piper = fake_piper
    monkeypatch.setattr("piper_bridge.sdk_adapter.time.sleep", lambda _seconds: None)

    assert adapter.disable(0.1)
    assert calls == ["disable", "disable", "disable"]


def test_prepare_joint_control_reenables_motors_after_mode_switch(
    monkeypatch,
) -> None:
    clock = {"now": 0.0}
    state = {"enabled": False, "timestamp": 0.0, "enable_calls": 0}

    def monotonic() -> float:
        clock["now"] += 0.25
        return clock["now"]

    def get_status():
        state["timestamp"] += 0.005
        return SimpleNamespace(
            time_stamp=state["timestamp"],
            Hz=200.0,
            arm_status=SimpleNamespace(arm_status=0, ctrl_mode=1),
        )

    def enable_piper() -> bool:
        state["enable_calls"] += 1
        state["enabled"] = True
        return True

    fake_piper = SimpleNamespace(
        MotionCtrl_2=lambda *_args: None,
        GetArmStatus=get_status,
        GetArmEnableStatus=lambda: [state["enabled"]] * 6,
        EnablePiper=enable_piper,
    )
    adapter = PiperSdkAdapter("can0", control_period_s=0.02)
    adapter._piper = fake_piper
    monkeypatch.setattr("piper_bridge.sdk_adapter.time.monotonic", monotonic)
    monkeypatch.setattr("piper_bridge.sdk_adapter.time.sleep", lambda _seconds: None)
    monkeypatch.setattr(
        adapter,
        "read_feedback",
        lambda require_speed_samples=False: healthy_feedback(),
    )

    feedback = adapter.prepare_joint_control(3.0)

    assert state["enable_calls"] == 1
    assert all(feedback.motor_enabled)
