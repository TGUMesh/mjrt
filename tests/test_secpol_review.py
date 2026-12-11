# Tests for scripts/secpol-review.py, with policies in the style secpolgenerate writes.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "secpol-review.py"

GOOD = """
# === Rules for type mjrt_t ============
type mjrt_t;
allow mjrt_t self:ability {
    priority:1-63 mem_lock
    channel_connect:slogger_t,devb_t
};
allow_attach mjrt_t { /dev/mujoco/quadruped /dev/mujoco/cartpole };
# === Rules for type ctl_t ============
type ctl_t;
type ctl_t__run;
derive_type ctl_t run ctl_t__run;
allow ctl_t self:ability { mem_lock channel_connect:devb_t,mjrt_t };
# === Rules for type mjweb_t ============
type mjweb_t;
allow mjweb_t self:ability { channel_connect:mjrt_t,io_sock_t,devb_t };
"""


def run(policy):
    proc = subprocess.run([sys.executable, str(SCRIPT), "-"], input=policy,
                          capture_output=True, text=True, check=False)
    return proc.returncode, proc.stdout


def test_recorded_policy_with_empty_run_type_passes():
    code, out = run(GOOD)
    assert code == 0, out
    assert "controllers switch from ctl_t to ctl_t__run" in out
    assert "ctl_t__run has no rules" in out
    # multi-line statements are joined, and every rule of our types is listed for review
    assert "allow mjrt_t self:ability { priority:1-63 mem_lock channel_connect:slogger_t,devb_t };" in out
    assert "allow mjweb_t self:ability { channel_connect:mjrt_t,io_sock_t,devb_t };" in out


def test_rule_for_the_run_type_fails():
    code, out = run(GOOD + "allow ctl_t__run self:ability { channel_connect:devb_t };\n")
    assert code == 1
    assert "FAIL ctl_t__run has 1 rule(s)" in out
    assert "allow ctl_t__run self:ability { channel_connect:devb_t };" in out


def test_permission_to_switch_into_the_run_type_is_not_a_rule_of_it():
    # As recorded on QNX 8.0: ctl_t needs settypeid to lock itself down.
    policy = GOOD.replace(
        "allow ctl_t self:ability { mem_lock channel_connect:devb_t,mjrt_t };",
        "allow ctl_t self:ability {\n    nonroot mem_lock channel_connect:mjrt_t\n"
        "    settypeid:ctl_t__run\n};")
    code, out = run(policy)
    assert code == 0, out
    assert "ctl_t__run has no rules" in out
    assert "settypeid:ctl_t__run };" in out          # still listed for review


def test_rule_for_the_run_type_on_another_class_fails():
    code, out = run(GOOD + "allow_attach ctl_t__run { /dev/evil };\n")
    assert code == 1
    assert "FAIL ctl_t__run has 1 rule(s)" in out


def test_missing_derive_rule_fails_and_points_to_the_fallback():
    code, out = run(GOOD.replace("derive_type ctl_t run ctl_t__run;", ""))
    assert code == 1
    assert "Append qnx/mjrt.secpol" in out


def test_fallback_file_fixes_a_policy_without_derive_rule():
    policy = GOOD.replace("derive_type ctl_t run ctl_t__run;", "")
    policy += (ROOT / "qnx" / "mjrt.secpol").read_text(encoding="utf-8")
    code, out = run(policy)
    assert code == 0, out
    assert "controllers switch from ctl_t to ctl_run_t" in out


def test_type_missing_from_the_recording_fails():
    code, out = run(GOOD.replace("type mjweb_t;", ""))
    assert code == 1
    assert "FAIL types: mjweb_t not declared" in out


def test_comments_and_similar_names_are_not_rules():
    policy = GOOD + "# allow ctl_t__run self:ability { spawn };\nallow ctl_t__runner_t self:ability { spawn };\n"
    code, out = run(policy)
    assert code == 0, out


def test_policy_recorded_on_qnx_passes():
    # qnx/secpol-qemu-x86_64/policy.txt: recorded by secpolgenerate on QNX 8.0 and enforced there
    policy = (ROOT / "qnx" / "secpol-qemu-x86_64" / "policy.txt").read_text(encoding="utf-8")
    code, out = run(policy)
    assert code == 0, out
    assert "controllers switch from ctl_t to ctl_t__run" in out
    assert "ctl_t__run has no rules" in out
