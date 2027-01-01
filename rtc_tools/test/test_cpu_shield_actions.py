"""Shared cset-shield launch actions (issues #151, #233, #344).

Two properties matter here and neither is visible by reading a launch file:

* the shield-active probe checks ``cset`` **before** ``/sys/.../isolated``. A
  cset shield writes nothing to that file, so an isolcpus-only probe reads an
  active shield as inactive and re-runs ``on`` every launch (#151).
* ACTIVATE is emitted only when the adopt action exited 0. Getting this wrong is
  invisible in a green test run and only shows up as a robot doing 500 Hz motion
  control on CFS, so the callable is exercised directly at both exit codes.
"""

from __future__ import annotations

import pytest
from launch.actions import EmitEvent
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode

from rtc_tools.launch import cpu_shield, pinning


@pytest.fixture(autouse=True)
def _stub_script_path(monkeypatch):
    """Resolve script paths without an installed ``repo_scripts``.

    Both modules must be stubbed, and the second one is easy to miss: the chain
    calls ``pinning.adopt_process_into_shield``, which resolves the path through
    ``pinning``'s own reference — patching only this module's name leaves that
    call hitting the real ``ament_index``. The CI Python-test job installs just
    ``rtc_tools`` / ``rtc_msgs`` / ``rtc_digital_twin``, so the lookup raises
    ``PackageNotFoundError`` there while passing on a full local workspace.
    """
    monkeypatch.setattr(cpu_shield, "cpu_shield_path", lambda: "/opt/stub/cpu_shield.sh")
    monkeypatch.setattr(pinning, "cpu_shield_path", lambda: "/opt/stub/cpu_shield.sh")
    monkeypatch.setattr(pinning, "rt_common_path", lambda: "/opt/stub/rt_common.sh")


def _text(action) -> str:
    return action.cmd[2][0].text


def _lifecycle_node() -> LifecycleNode:
    """A real LifecycleNode — OnStateTransition rejects anything else.

    Construction only; nothing here launches it.
    """
    return LifecycleNode(
        package="integrated_bringup",
        executable="integrated_rt_controller",
        name="integrated_rt_controller",
        namespace="",
    )


def _on_exit_of(handler):
    """The ``on_exit`` value the handler was built with.

    launch stores it under one of two private names depending on what it was
    given — a callable lands in ``__on_event``, a static entity list in
    ``__actions_on_event`` — and that difference is exactly what the fail-closed
    wiring test needs to see.
    """
    inner = handler.event_handler
    return getattr(
        inner,
        "_OnActionEventBase__on_event",
        getattr(inner, "_OnActionEventBase__actions_on_event", None),
    )


# ── enable_cpu_shield ────────────────────────────────────────────────────────


@pytest.mark.parametrize("mode", ["--robot", "--sim"])
def test_shield_probe_is_cset_aware_before_isolcpus(mode):
    snippet = _text(cpu_shield.enable_cpu_shield(mode))

    cset_probe = snippet.index(f'"$SHIELD" check {mode}')
    isolcpus_probe = snippet.index('elif [ -n "$ISOLATED" ]')
    # Order is the fix, not a style choice: the isolcpus branch must be the
    # fallback, never the sole test (issue #151).
    assert cset_probe < isolcpus_probe
    assert f"on {mode}" in snippet


@pytest.mark.parametrize("mode", ["--robot", "--sim"])
def test_shield_probe_tests_currency_not_mere_presence(mode):
    """The probe must ask "is the shield *right*", not "is a shield up".

    This assertion replaced one that pinned the literal
    ``cset shield -s | grep -q "user"``. That probe answered presence only, so
    after a layout change the previous, wider shield satisfied it, the
    reconfigure was skipped, and the cores were never returned — while the
    launch log reported the shield as active (issue #349 D14). Delegating to
    ``cpu_shield.sh check`` keeps the mask comparison in one place and makes
    "cannot tell" fall through to a re-apply.
    """
    snippet = _text(cpu_shield.enable_cpu_shield(mode))

    assert 'grep -q "user"' not in snippet, "presence-only probe is back"
    assert f'"$SHIELD" check {mode}' in snippet


@pytest.mark.parametrize(
    ("enable_mpc", "expected"),
    [
        ("false", cpu_shield.MPC_OFF),
        ("False", cpu_shield.MPC_OFF),
        ("0", cpu_shield.MPC_OFF),
        ("no", cpu_shield.MPC_OFF),
        (" FALSE ", cpu_shield.MPC_OFF),
        ("", cpu_shield.MPC_ON),
        ("true", cpu_shield.MPC_ON),
        ("1", cpu_shield.MPC_ON),
        (None, cpu_shield.MPC_ON),
    ],
)
def test_only_an_explicit_false_opts_out(enable_mpc, expected):
    """Empty means "defer to the controller YAML", and deferring keeps reserving.

    The two errors are not symmetric. Reserving cores nobody uses wastes them;
    failing to reserve cores someone does use puts a SCHED_FIFO thread on a core
    the shield just handed back to the system cpuset. Anything that is not a
    recognised false therefore reserves.
    """
    assert cpu_shield.mpc_layout_profile(enable_mpc) == expected


@pytest.mark.parametrize(
    ("enable_mpc", "expected"),
    [
        ("true", True),
        (" YES ", True),
        ("1", True),
        ("false", False),
        ("0", False),
        ("", None),
        ("maybe", None),
    ],
)
def test_the_controller_choice_reads_the_same_spellings(enable_mpc, expected):
    """mpc.enabled is overridden only by a recognised value; whatever it says, the
    layout it implies agrees (None and True reserve the cores, False drops them)."""
    assert cpu_shield.mpc_enabled_choice(enable_mpc) is expected
    dropped = cpu_shield.mpc_layout_profile(enable_mpc) == cpu_shield.MPC_OFF
    assert dropped == (expected is False)


@pytest.mark.parametrize("enable_mpc", ["", "true", "false", "0", " YES ", "maybe"])
@pytest.mark.parametrize("empty", ["", "  "])
def test_an_empty_layout_profile_keeps_the_enable_mpc_mapping(empty, enable_mpc):
    """The argument's default is the launch line as it was before the argument."""
    expected = cpu_shield.mpc_layout_profile(enable_mpc)
    assert cpu_shield.resolve_layout_profile(empty, enable_mpc) == expected


@pytest.mark.parametrize("profile", ["mpc_on", "mpc_off", "mpc_par", "mpc_par_sim"])
def test_a_declared_layout_profile_is_taken_as_named(profile):
    assert cpu_shield.resolve_layout_profile(profile, "false") == profile
    assert cpu_shield.resolve_layout_profile(f" {profile} ", "") == profile


def test_the_layout_profile_argument_lists_the_declared_profiles():
    argument = cpu_shield.layout_profile_argument()
    assert argument.name == "layout_profile"
    assert argument.default_value[0].text == ""
    for profile in ("mpc_on", "mpc_off", "mpc_par", "mpc_par_sim"):
        assert profile in argument.description


@pytest.mark.parametrize("profile", ["mpc_parr", "MPC_PAR", "mpc", "mpc_par_robot"])
def test_an_undeclared_layout_profile_raises(profile):
    with pytest.raises(RuntimeError, match="not a declared layout profile"):
        cpu_shield.resolve_layout_profile(profile, "true")


@pytest.mark.parametrize(
    ("threads", "profile", "cores", "expected"),
    [
        ("", "mpc_on", 6, None),
        (" ", "mpc_par_sim", 6, None),
        ("1", "mpc_on", 6, 1),
        ("2", "mpc_par_sim", 6, 2),
        ("2", "mpc_par_sim", 7, 2),
        ("5", "mpc_par_sim", 8, 5),
        ("3", "mpc_par", 8, 3),
        ("5", "mpc_par", 12, 5),
    ],
)
def test_mpc_threads_within_the_profiles_workers(threads, profile, cores, expected):
    assert cpu_shield.mpc_solver_threads(threads, profile, cores) == expected


@pytest.mark.parametrize(
    ("threads", "profile", "cores"),
    [
        ("2", "mpc_on", 12),  # the default profiles seat no worker
        ("2", "mpc_off", 12),
        ("3", "mpc_par_sim", 6),  # one worker slot on the 6-core tier
        ("2", "mpc_par", 6),
        ("6", "mpc_par_sim", 16),
        ("4", "mpc_par", 8),
    ],
)
def test_mpc_threads_beyond_the_profiles_workers_raise(threads, profile, cores):
    with pytest.raises(RuntimeError, match=f"reserves .* on this {cores}-core host"):
        cpu_shield.mpc_solver_threads(threads, profile, cores)


@pytest.mark.parametrize("threads", ["0", "-1", "two", "2.0"])
def test_mpc_threads_must_be_a_positive_integer(threads):
    with pytest.raises(RuntimeError, match="mpc_threads"):
        cpu_shield.mpc_solver_threads(threads, "mpc_par_sim", 8)


def test_mpc_threads_reads_the_host_when_no_count_is_given():
    seats = len(
        cpu_shield.get_mpc_worker_slots("mpc_par_sim", cpu_shield.get_physical_cpu_count())
    )
    assert cpu_shield.mpc_solver_threads(str(seats + 1), "mpc_par_sim") == seats + 1
    with pytest.raises(RuntimeError):
        cpu_shield.mpc_solver_threads(str(seats + 2), "mpc_par_sim")


def test_profile_mapping_survives_an_unresolved_substitution():
    """The robot launches map a ``LaunchConfiguration``, resolved at run time.

    A string-only contract would pass every sim test and fail on exactly the two
    launches that cannot resolve the value while building their description.
    """
    profile = cpu_shield.mpc_layout_profile(LaunchConfiguration("enable_mpc"))

    assert isinstance(profile, PythonExpression)
    # Both outcomes have to be reachable from the emitted expression, otherwise
    # it collapses to a constant and the launch argument stops mattering.
    expression = "".join(
        part.text if hasattr(part, "text") else str(part) for part in profile.expression
    )
    assert cpu_shield.MPC_OFF in expression
    assert cpu_shield.MPC_ON in expression


@pytest.mark.parametrize("profile", [cpu_shield.MPC_ON, cpu_shield.MPC_OFF])
def test_shield_passes_the_profile_as_a_positional_argument(profile):
    """The id rides argv, so both launch styles share one call shape."""
    action = cpu_shield.enable_cpu_shield("--robot", layout_profile=profile)

    assert action.cmd[3][0].text == "rtc_cpu_shield"  # $0 for bash -c
    assert action.cmd[4][0].text == profile


def test_shield_accepts_an_unresolved_profile():
    action = cpu_shield.enable_cpu_shield(
        "--robot", layout_profile=cpu_shield.mpc_layout_profile(LaunchConfiguration("enable_mpc"))
    )

    assert isinstance(action.cmd[4][0], PythonExpression)


def test_shield_without_a_profile_reserves():
    """Omitting the keyword must not crash — it reserves, like it always did."""
    action = cpu_shield.enable_cpu_shield("--robot")

    assert action.cmd[4][0].text == cpu_shield.MPC_ON


def test_shield_rejects_unknown_mode():
    with pytest.raises(ValueError):
        cpu_shield.enable_cpu_shield("--robot-ish")


def test_shield_log_prefix_is_parameterised():
    assert "[SIM]" in _text(cpu_shield.enable_cpu_shield("--sim", log_prefix="[SIM]"))
    assert "[RT]" in _text(cpu_shield.enable_cpu_shield("--robot"))


def test_shield_missing_script_is_benign():
    snippet = _text(cpu_shield.enable_cpu_shield("--robot"))
    assert "cpu_shield.sh not found" in snippet
    assert "exit 0" in snippet


def test_shield_gating_toggles_condition():
    assert cpu_shield.enable_cpu_shield("--robot", gated=True).condition is not None
    assert cpu_shield.enable_cpu_shield("--robot", gated=False).condition is None


# ── shield_adopt_then_activate ───────────────────────────────────────────────


def test_chain_returns_adopt_and_two_handlers():
    node = _lifecycle_node()
    adopt, after_configure, after_adopt = cpu_shield.shield_adopt_then_activate(node)

    # gated=False: the caller gates ACTIVATE on this action's exit, so it has to
    # run (and exit) even when use_cpu_affinity:=false.
    assert adopt.condition is None
    assert after_configure is not None and after_adopt is not None


def test_fail_closed_activates_only_on_zero_exit():
    """Exit 0 activates; anything else must not."""
    node = _lifecycle_node()

    ok = cpu_shield.activate_or_refuse(node, 0, label="cm", log_prefix="[RT]")
    assert len(ok) == 1
    assert isinstance(ok[0], EmitEvent)

    refused = cpu_shield.activate_or_refuse(node, 1, label="cm", log_prefix="[RT]")
    # No EmitEvent at all — the controller stays inactive.
    assert not any(isinstance(entity, EmitEvent) for entity in refused)


def test_refusal_message_names_the_remedy():
    refused = cpu_shield.activate_or_refuse(
        _lifecycle_node(), 1, label="integrated_rt_controller", log_prefix="[RT]"
    )
    # LogInfo normalises its msg into a substitution list.
    msg = "".join(part.text for part in refused[0].msg)
    # An operator reading only this line must know what broke and what to do.
    assert "refusing to ACTIVATE" in msg
    assert "SCHED_FIFO" in msg
    assert "cpu_shield.sh off" in msg


def test_fail_closed_is_the_default():
    """Every launch calls this with no flag, so the default *is* the contract.

    Pinned separately from the explicit-argument test below: flipping the default
    to False would silently return all five launches to fail-open while every
    explicitly-parameterised test kept passing.
    """
    _, _, after_adopt = cpu_shield.shield_adopt_then_activate(_lifecycle_node())
    assert callable(_on_exit_of(after_adopt))


def test_fail_closed_installs_a_callable_and_opt_out_does_not():
    """The chain must actually consult the exit code, not just own the rule.

    fail_closed=True installs the callable form of ``on_exit`` (launch passes it
    the ProcessExited event); fail_closed=False installs a static entity list,
    which fires on any exit code — the pre-#344 behaviour.
    """
    node = _lifecycle_node()

    _, _, closed = cpu_shield.shield_adopt_then_activate(node, fail_closed=True)
    _, _, opened = cpu_shield.shield_adopt_then_activate(node, fail_closed=False)

    assert callable(_on_exit_of(closed))
    assert not callable(_on_exit_of(opened))
    assert any(isinstance(entity, EmitEvent) for entity in _on_exit_of(opened))


def test_adopt_targets_the_named_process():
    node = _lifecycle_node()
    adopt, _, _ = cpu_shield.shield_adopt_then_activate(
        node, label="integrated_rt_controller", process_grep="integrated_rt_controller"
    )
    # comm is truncated to 15 chars by the kernel; the helper must match that.
    assert 'pgrep -nx "integrated_rt_c"' in _text(adopt)


# ── The sudo gate, executed (issue #386 B) ───────────────────────────────────
#
# These run the generated bash against a fake `sudo` that emulates the ONLY
# sudoers file this repo ships: install_rt.sh::setup_rt_sudoers grants NOPASSWD
# for the root-owned copy of cpu_shield.sh, and nothing else.
# On such a machine the old gate — `sudo -n true` — could not pass, so
# `enable_cpu_shield` printed "sudo requires a password" and never brought the
# shield up. Asserting on the snippet *text* cannot catch that: the old text was
# perfectly well-formed, it just asked about the wrong command.

_FAKE_SUDO = """#!/bin/bash
printf '%s\\n' "$*" >>"$FAKE_SUDO_LOG"
allowed="${ALLOWED_CMD:-}"
if [ "$1" = "-n" ] && [ "$2" = "-l" ]; then
  # `sudo -l <cmd>` answers "may I", without running anything.
  shift 2
  if [ -n "$allowed" ] && [ "$1" = "$allowed" ]; then exit 0; fi
  echo "sudo: a password is required" >&2; exit 1
fi
if [ "$1" = "-n" ]; then shift; fi
if [ -n "$allowed" ] && [ "$1" = "$allowed" ]; then shift; exec "$allowed" "$@"; fi
echo "sudo: a password is required" >&2; exit 1
"""

# The host must not decide the outcome: a box booted with isolcpus= has a
# non-empty isolated file and would take the "already active" branch instead of
# ever reaching the gate.
_FAKE_CAT = """#!/bin/bash
printf '%s\\n' "$*" >>"$FAKE_CAT_LOG"
if [ "$1" = "/sys/devices/system/cpu/isolated" ]; then exit 0; fi
exec /bin/cat "$@"
"""

_FAKE_PGREP = '#!/bin/bash\necho "${FAKE_PGREP_PID:-}"\n'

# `check` reports "not current" so the snippet always reaches the gate whether or
# not the host has cset installed.
_SHIELD_STUB = """#!/bin/bash
printf '%s\\n' "$*" >>"$SHIELD_LOG"
[ "$1" = "check" ] && exit 1
[ "$1" = "copy-state" ] && echo "${COPY_STATE-current} ${COPY_PATH:-$0}"
[ "$1" = "${SHIELD_FAILS:-}" ] && exit 1
exit 0
"""


def _bin(tmp_path, name, body):
    p = tmp_path / name
    p.write_text(body)
    p.chmod(0o755)
    return p


@pytest.fixture
def gate_env(tmp_path, monkeypatch):
    """A fake machine + the shield path both launch modules resolve to."""
    binz = tmp_path / "bin"
    binz.mkdir()
    shield = _bin(binz, "cpu_shield.sh", _SHIELD_STUB)
    _bin(binz, "sudo", _FAKE_SUDO)
    _bin(binz, "cat", _FAKE_CAT)
    _bin(binz, "pgrep", _FAKE_PGREP)
    monkeypatch.setattr(cpu_shield, "cpu_shield_path", lambda: str(shield))
    monkeypatch.setattr(pinning, "cpu_shield_path", lambda: str(shield))
    return {
        "bin": binz,
        "shield": shield,
        "shield_log": tmp_path / "shield.log",
        "sudo_log": tmp_path / "sudo.log",
        "cat_log": tmp_path / "cat.log",
    }


def _run_action(action, gate_env, *, allowed, pid="", extra_env=None):
    import subprocess

    argv = [el[0].text for el in action.cmd]
    env = {
        "PATH": f"{gate_env['bin']}:/usr/bin:/bin",
        "ALLOWED_CMD": str(gate_env["shield"]) if allowed else "",
        "SHIELD_LOG": str(gate_env["shield_log"]),
        "FAKE_SUDO_LOG": str(gate_env["sudo_log"]),
        "FAKE_CAT_LOG": str(gate_env["cat_log"]),
        "FAKE_PGREP_PID": pid,
        **(extra_env or {}),
    }
    done = subprocess.run(argv, env=env, capture_output=True, text=True, timeout=30)
    log = gate_env["shield_log"]
    return done, (log.read_text() if log.exists() else "")


def test_gate_passes_with_only_the_sudoers_this_repo_installs(gate_env):
    action = cpu_shield.enable_cpu_shield("--robot", layout_profile="mpc_on")
    done, shield_log = _run_action(action, gate_env, allowed=True)

    assert done.returncode == 0, done.stderr
    assert "on --robot --profile mpc_on" in shield_log, (
        f"gate blocked the shield on a machine whose sudoers allows it: {done.stdout}{done.stderr}"
    )
    assert "WARNING" not in done.stdout
    # The fixture read the isolated file through the fake, so the branch this
    # test drives is the one the fixture controls — not whatever the host booted.
    assert "/sys/devices/system/cpu/isolated" in gate_env["cat_log"].read_text()
    # Regression pin: probing `true` is what made the gate unpassable.
    assert "-n true" not in gate_env["sudo_log"].read_text()


def test_gate_still_refuses_when_the_shield_is_not_permitted(gate_env):
    action = cpu_shield.enable_cpu_shield("--robot", layout_profile="mpc_on")
    done, shield_log = _run_action(action, gate_env, allowed=False)

    assert done.returncode == 0
    assert "on --robot" not in shield_log
    assert "WARNING" in done.stdout and "setup_rt_sudoers" in done.stdout


def test_adopt_runs_when_the_shield_is_permitted(gate_env):
    action = pinning.adopt_process_into_shield(label="CM", process_grep="integrated_rt_controller")
    done, shield_log = _run_action(action, gate_env, allowed=True, pid="4242")

    assert done.returncode == 0, done.stderr
    assert "adopt 4242" in shield_log


def test_adopt_fails_closed_when_a_live_shield_cannot_be_joined(gate_env):
    # sudo refuses AND a cset shield is up: the one branch that must NOT be a
    # benign skip, because the node would run outside the cpuset (#344, #151).
    _bin(gate_env["bin"], "cset", '#!/bin/bash\necho "  user cpuset"\n')
    action = pinning.adopt_process_into_shield(label="CM", process_grep="integrated_rt_controller")
    done, shield_log = _run_action(action, gate_env, allowed=False, pid="4242")

    assert done.returncode == 1, done.stdout
    assert "adopt" not in shield_log
    assert "ERROR" in done.stdout


# ── Which cpu_shield.sh runs as root, and what a live shield demands ─────────


@pytest.fixture
def copy_env(gate_env, tmp_path):
    """A root-owned copy beside the checkout's script, each with its own log.

    ``run(action, copy_state=…, sudo=…, live=…)`` -> (process, what the checkout's
    script was asked, what the copy was asked). ``live`` is where a shield shows:
    "cset", "mount" (cset fails, the cpuset mount has it) or "" (no shield).
    """
    copy = _bin(tmp_path, "copy.sh", _SHIELD_STUB.replace("$SHIELD_LOG", "$COPY_LOG"))
    copy_log = tmp_path / "copy.log"
    proc = tmp_path / "proc"
    proc.mkdir()

    def run(action, *, copy_state="current", sudo=True, live="", pid="4242", fails=""):
        cset = 'echo "user cpuset"' if live == "cset" else "exit 2"
        _bin(gate_env["bin"], "cset", f"#!/bin/bash\n{cset}\n")
        mounts = tmp_path / "cpusets"
        mounts.mkdir(exist_ok=True)
        if live == "mount":
            (mounts / "user").mkdir(exist_ok=True)
        (proc / "mounts").write_text(f"none {mounts} cpuset rw 0 0\n")
        for log in (gate_env["shield_log"], copy_log, gate_env["sudo_log"]):
            log.write_text("")
        # Without a current copy, sudo still allows the checkout's script: a host whose
        # sudoers predates the copy. What is not run there is the launch's own choice.
        allowed = copy if copy_state == "current" else gate_env["shield"]
        done, asked = _run_action(
            action,
            gate_env,
            allowed=sudo,
            pid=pid,
            extra_env={
                "ALLOWED_CMD": str(allowed) if sudo else "",
                "COPY_STATE": copy_state,
                "COPY_PATH": str(copy),
                "COPY_LOG": str(copy_log),
                "SHIELD_FAILS": fails,
                "RTC_PROC_ROOT": str(proc),
            },
        )
        # No terminal under launch: a sudo call that may prompt hangs it.
        assert all(
            line.startswith("-n ") for line in gate_env["sudo_log"].read_text().splitlines()
        )
        return done, asked, copy_log.read_text()

    return run


def _on():
    return cpu_shield.enable_cpu_shield("--robot", layout_profile="mpc_off")


def _adopt():
    return pinning.adopt_process_into_shield("CM", "integrated_rt_controller")


def test_root_runs_the_copy_when_it_is_current(copy_env):
    done, asked, copied = copy_env(_on())
    assert (done.returncode, copied) == (0, "on --robot --profile mpc_off\n")
    assert "on --robot" not in asked

    done, asked, copied = copy_env(_adopt(), live="cset")
    assert (done.returncode, copied) == (0, "adopt 4242\n")
    assert "adopt" not in asked


@pytest.mark.parametrize("copy_state", ["stale", ""])
def test_a_stale_copy_is_never_run(copy_env, copy_state):
    done, asked, copied = copy_env(_on(), copy_state=copy_state)
    assert (done.returncode, copied) == (0, "")
    assert "on --robot" not in asked
    assert "./install.sh robot --rt" in done.stdout

    done, asked, copied = copy_env(_adopt(), copy_state=copy_state, live="cset")
    assert (done.returncode, copied) == (1, "")
    assert "adopt" not in asked


def test_a_host_without_the_copy_keeps_the_old_path_and_says_so(copy_env):
    done, asked, _ = copy_env(_on(), copy_state="missing")
    assert done.returncode == 0
    assert "on --robot --profile mpc_off" in asked
    assert "WARNING" in done.stdout and "./install.sh robot --rt" in done.stdout

    done, asked, _ = copy_env(_adopt(), copy_state="missing", live="cset")
    assert done.returncode == 0
    assert "adopt 4242" in asked


@pytest.mark.parametrize(
    "case",
    [
        {"fails": "adopt"},  # sudo allowed, the move failed
        {"sudo": False},
        {"pid": ""},  # the controller was not found
        {"copy_state": "stale"},
    ],
)
def test_only_a_live_shield_makes_a_missed_adopt_fatal(copy_env, case):
    for live in ("cset", "mount"):
        done, _, _ = copy_env(_adopt(), live=live, **case)
        assert done.returncode == 1, (live, done.stdout)
        assert "ERROR" in done.stdout


@pytest.mark.parametrize("case", [{"fails": "adopt"}, {"sudo": False}, {"pid": ""}])
def test_without_a_shield_a_missed_adopt_only_warns(copy_env, case):
    done, _, _ = copy_env(_adopt(), **case)
    assert done.returncode == 0, done.stdout
    assert "WARNING" in done.stdout


@pytest.mark.parametrize("mode", ["--robot", "--sim"])
def test_shield_probe_carries_the_layout_profile(copy_env, mode):
    """Both the currency probe and the apply must name the profile (#350).

    They have to agree: a ``check`` that asks about the MPC-on mask while ``on``
    builds the MPC-off one would reconfigure the shield on every single launch,
    and the reverse would report a stale wide shield as current.
    """
    _, asked, copied = copy_env(cpu_shield.enable_cpu_shield(mode, layout_profile="mpc_off"))

    assert f"check {mode} --profile mpc_off" in asked.splitlines()
    assert copied == f"on {mode} --profile mpc_off\n"


def test_a_failed_shield_is_reported_and_does_not_stop_the_launch(copy_env):
    done, _, copied = copy_env(_on(), fails="on")
    assert done.returncode == 0
    assert "on --robot" in copied
    assert "WARNING" in done.stdout
