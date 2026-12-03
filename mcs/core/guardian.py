"""Link guardian — the station's model of it.

The guardian brings the boat back on its own when this laptop goes silent: an
ArduPilot Lua script on the autopilot (superproject ``link_guardian/``), switched
ON for every real-robot session by its laptop companion ``guardian.py watch``,
which the station starts with the launch (``launch_manager.guardian_command``).
The companion reports on ``/link_guardian/status`` (String JSON, 1 Hz) and obeys
``/link_guardian/command`` (``{cmd: on|off|check|setup|reclaim, seq}``). The
station adds no guardian logic of its own: this module only turns the companion's
report into what the GUARDIAN box shows and which of its buttons may act.

The script takes over after ``LGRD_TIMEOUT`` (15 s) and retraces the boat's own
trail in reverse. Since 2026-12-02 (owner) it drives home until the operator presses
Take back control (``reclaim``: the script hands back on ``LGRD_RTH = 3``; the boat
holds where it is, the run paused) or turns the guardian OFF; never at the first
laptop heartbeat (an older script still does).

Safety way back (2026-11-25): during a run of a GPS-anchored path that carries
one, the station sends it with ``safety_load`` at START RUN (``safety_clear`` at
STOP RUN); the companion uploads it to the autopilot and reports it in the
status ``safety`` block (``{state: none|loading|ready|failed, n, run, detail}``).
While it is ``ready`` a takeover follows it instead of the trail. The run is
never held back for it (owner): a failure is shown, the trail is the fallback.

Guardian Home (2026-11-26, owner order): where a trail retrace ends and the boat
holds (LOITER) — where the guardian came ON, until the operator presses **Set
Home** (``{cmd: set_home}``): the script restarts its trail at the boat's position.
The companion reports it as the status ``home`` (``{lat, lon, source: "guardian ON"
| "Set Home"}``; ``"autopilot HOME"`` from an older script, which has no Set Home);
the map draws it as "Guardian Home" (:func:`guardian_home_point`).

Weak link (2026-12-02, owner order): the status also carries ``link`` (the Base Station
router's view of the boat's WiFi, raw) and ``rth`` (the weak-link return:
``{state: idle|starting|returning|stopping|refused|failed, detail, seq, want}``); the
command adds ``rth_start`` / ``rth_stop``. The station's rules are ``core/link.py``; this
module only words the state line of a return.

Qt-free and rclpy-free, so the smoke test can pin every rule.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from mcs.core.clock import station_clock

#: Modes the guardian (or an ArduPilot failsafe) puts the boat in.
AUTONOMOUS_MODES = frozenset({"RTL", "SMART_RTL", "GUIDED", "LOITER", "HOLD"})
#: ``LGRD_TIMEOUT`` when the readiness report does not carry it (older companion).
DEFAULT_TIMEOUT_S = 15
#: A companion silent for longer than this is "not reporting".
STATUS_FRESH_S = 4.0
#: ``home.source`` values that are the script's own Guardian Home (2026-11-26).
GUARDIAN_HOME_SOURCES = frozenset({"guardian ON", "Set Home"})
#: (2026-12-03) The script's alive signal older than this, once seen: the script is not
#: running and the boat is NOT protected (ArduPilot's own failsafe cannot move or stop
#: thrusters on the laptop's passthrough mapping).
SCRIPT_SILENT_S = 5.0


@dataclass
class GuardianReadout:
    """One ``/link_guardian/status`` message."""

    received_t: float = 0.0
    connected: bool = False
    armed: bool = False
    mode: str = ""
    want_on: bool = True
    guardian_on: bool | None = None          # what the autopilot confirmed
    check: dict | None = None                # last readiness report
    home: dict | None = None                 # {lat, lon, source} (the Guardian Home)
    run_running: bool = False
    messages: list = field(default_factory=list)   # [{t, severity, text}]
    busy: str | None = None
    ack: dict | None = None                  # {seq, cmd, ok, detail, t}
    safety: dict | None = None               # {state, n, run, detail} (2026-11-25)
    link: dict | None = None                 # router's view of the WiFi (2026-12-02)
    rth: dict | None = None                  # weak-link return {state, detail, seq, want}
    #: (2026-12-03) the script's alive signal {seen, alive_age, state, estop_kept,
    #: stream_neutral}; None from an older companion.
    script: dict | None = None

    @classmethod
    def from_json(cls, payload: dict, received_mono: float | None = None
                  ) -> GuardianReadout | None:
        if not isinstance(payload, dict):
            return None
        on = payload.get("guardian_on")
        check = payload.get("check")
        home = payload.get("home")
        ack = payload.get("ack")
        msgs = payload.get("messages")
        return cls(
            received_t=station_clock().now() if received_mono is None else received_mono,
            connected=bool(payload.get("connected", False)),
            armed=bool(payload.get("armed", False)),
            mode=str(payload.get("mode") or ""),
            want_on=bool(payload.get("want_on", True)),
            guardian_on=None if on is None else bool(on),
            check=check if isinstance(check, dict) else None,
            home=home if isinstance(home, dict) else None,
            run_running=bool(payload.get("run_running", False)),
            messages=[m for m in msgs if isinstance(m, dict)] if isinstance(msgs, list) else [],
            busy=payload.get("busy") or None,
            ack=ack if isinstance(ack, dict) else None,
            safety=(payload.get("safety") if isinstance(payload.get("safety"), dict)
                    else None),
            link=payload.get("link") if isinstance(payload.get("link"), dict) else None,
            rth=payload.get("rth") if isinstance(payload.get("rth"), dict) else None,
            script=(payload.get("script") if isinstance(payload.get("script"), dict)
                    else None),
        )

    def fresh(self, now: float | None = None, max_age_s: float = STATUS_FRESH_S) -> bool:
        now = station_clock().now() if now is None else now
        return (now - self.received_t) <= max_age_s

    @property
    def script_installed(self) -> bool | None:
        return None if self.check is None else bool(self.check.get("script"))

    @property
    def ready(self) -> bool | None:
        return None if self.check is None else bool(self.check.get("ready"))

    @property
    def safety_state(self) -> str:
        """'none' | 'loading' | 'ready' | 'failed' ('none' from an older companion)."""
        return str((self.safety or {}).get("state") or "none")

    @property
    def rth_state(self) -> str:
        """The weak-link return: 'idle' | 'starting' | 'returning' | 'stopping' |
        'refused' | 'failed' ('idle' from an older companion)."""
        return str((self.rth or {}).get("state") or "idle")

    @property
    def rth_supported(self) -> bool:
        """The script on the autopilot has LGRD_RTH (the last check says so)."""
        return bool((self.check or {}).get("rth"))

    @property
    def script_seen(self) -> bool:
        """(2026-12-03) The script's alive signal arrived since the companion started
        (False: an older script, or the script not running)."""
        return bool((self.script or {}).get("seen"))

    @property
    def script_silent(self) -> bool:
        """The alive signal was seen and has stopped: the script is not running."""
        age = (self.script or {}).get("alive_age")
        return (self.script_seen and isinstance(age, (int, float))
                and age > SCRIPT_SILENT_S)

    @property
    def estop_kept(self) -> bool:
        """The script holds an operator's E-STOP: it will not arm or return the boat on
        a link loss (owner, 2026-12-03)."""
        return self.script_seen and not self.script_silent and bool(
            (self.script or {}).get("estop_kept"))

    def check_items(self) -> list[dict]:
        items = (self.check or {}).get("items") or []
        return [i for i in items if isinstance(i, dict)]


@dataclass
class Action:
    """One button: may it act now, and if not, why."""

    enabled: bool
    reason: str = ""


@dataclass
class GuardianView:
    """Everything the GUARDIAN box displays, derived from the readout."""

    state: str
    level: str                     # 'off' | 'ok' | 'info' | 'warn' | 'err'
    link: tuple[str, str]          # (text, level)
    autopilot: tuple[str, str]
    flag: tuple[str, str]
    setup: tuple[str, str]
    home: tuple[str, str]
    messages: list[str]
    check: Action
    setup_action: Action
    toggle: Action
    toggle_on: bool                # the toggle would turn the guardian ON
    rearm: Action
    reclaim: Action
    way_back: tuple[str, str] = ("—", "off")     # (2026-11-25) trail or safety way back
    set_home: Action = field(default_factory=lambda: Action(False, "real-robot sessions only"))
    home_point: tuple[float, float] | None = None    # (2026-11-26) Guardian Home (lat, lon)


def guardian_home_point(r: GuardianReadout | None) -> tuple[float, float] | None:
    """(lat, lon) of the Guardian Home to draw on the map, or None.

    Only while the guardian is ON and the home is the script's own (an older
    script's ArduPilot HOME is not where it returns). The last report is kept
    while the companion lags: the point does not move by itself."""
    if r is None or r.guardian_on is not True or not isinstance(r.home, dict):
        return None
    if r.home.get("source") not in GUARDIAN_HOME_SOURCES:
        return None
    try:
        return float(r.home["lat"]), float(r.home["lon"])
    except (KeyError, TypeError, ValueError):
        return None


def summarize(r: GuardianReadout | None, *, real_session: bool, companion_found: bool,
              fcu_connected: bool, armed: bool, mode: str, run_active: bool,
              estop_latched: bool, now: float | None = None) -> GuardianView:
    """Derive the box's state, rows and button availability.

    ``fcu_connected`` / ``armed`` / ``mode`` come from the station's own
    ``/mavros/state`` subscription (current even when the companion lags);
    the rest from the companion's report.
    """
    off = Action(False, "real-robot sessions only")
    if not real_session:
        return GuardianView(
            state="OFF — real-robot sessions only", level="off",
            link=("—", "off"), autopilot=("—", "off"), flag=("—", "off"),
            setup=("—", "off"), home=("—", "off"), messages=[],
            check=off, setup_action=off, toggle=off, toggle_on=False,
            rearm=off, reclaim=off)

    reporting = r is not None and r.fresh(now)
    busy = r.busy if reporting else None
    autonomous = mode in AUTONOMOUS_MODES

    # ---- rows -------------------------------------------------------------
    link = (("connected", "ok") if fcu_connected
            else ("LOST", "err"))
    autopilot = ((f"ARMED · {mode or '?'}", "err" if autonomous else "ok") if armed
                 else (f"disarmed · {mode or '?'}", "warn"))
    if not reporting:
        flag = ("companion not reporting", "warn")
    elif r.guardian_on is True:
        flag = ("ON", "ok")
    elif r.guardian_on is False:
        flag = ("OFF (operator)" if not r.want_on else "OFF", "warn")
    else:
        flag = ("switching on…" if r.want_on else "—", "info")
    if not reporting or r.check is None:
        setup = ("checking…" if reporting else "—", "info")
    elif not r.script_installed:
        setup = ("script NOT installed", "err")
    elif r.ready:
        warns = [i["name"] for i in r.check_items() if i.get("level") == "warn"]
        setup = (("READY" + (f" ({len(warns)} advice)" if warns else "")),
                 "warn" if warns else "ok")
    else:
        fails = [i["name"] for i in r.check_items() if i.get("level") == "fail"]
        setup = ("NOT READY: " + ", ".join(fails), "err")
    # (2026-12-03) The script's alive signal, beside Check's verdict.
    if reporting and r.check is not None and r.script_installed:
        if r.script_silent:
            setup = (setup[0] + " · SCRIPT SILENT", "err")
        elif r.script_seen:
            setup = (setup[0] + " · script alive", setup[1])
        elif r.script is not None:
            setup = (setup[0] + " · no alive signal (older script?)",
                     "warn" if setup[1] == "ok" else setup[1])
    if reporting and r.home and r.home.get("lat") is not None:
        src = r.home.get("source")
        home = ((f"{src} · " if src else "") + f"{r.home['lat']:.6f}, {r.home['lon']:.6f}",
                "ok")
    elif reporting and r.guardian_on:
        home = ("not known yet (the script announces it)", "warn")
    else:
        home = ("not set yet (where the guardian comes ON)", "warn")
    messages = [str(m.get("text", "")) for m in (r.messages if reporting else [])][-3:]
    safety = r.safety_state if r is not None else "none"
    sinfo = (r.safety or {}) if r is not None else {}
    # What a link loss makes the boat do (the state line's wording).
    way = "follows the safety way back" if safety == "ready" else "retraces its path"
    if not reporting:
        way_back = ("—", "off")
    elif safety == "ready":
        way_back = (f"safety way back ({sinfo.get('n', '?')} pts) until STOP RUN", "ok")
    elif safety == "loading":
        way_back = ("loading the safety way back…", "info")
    elif safety == "failed":
        way_back = ((f"safety way back NOT loaded: {sinfo.get('detail') or '?'} "
                     "— trail retrace instead"), "err")
    else:
        way_back = ("its own trail", "ok")

    # ---- state ------------------------------------------------------------
    if not companion_found:
        state, level = "UNAVAILABLE — guardian.py not found (see the config)", "err"
    elif not fcu_connected:
        if r is not None and r.guardian_on:
            state, level = f"LINK LOST — the boat {way} on its own", "err"
        else:
            state, level = "Waiting for the boat to connect…", "info"
    elif not reporting:
        state, level = "Starting the guardian companion…", "info"
    elif r.check is None:
        state, level = "Checking the guardian on the autopilot…", "info"
    elif not r.script_installed:
        state, level = "NOT INSTALLED — upload the script (README)", "err"
    elif r.script_silent:
        state, level = ("SCRIPT STOPPED — the boat is NOT protected (restart the "
                        "autopilot)"), "err"
    elif not r.ready:
        state, level = "NOT READY — see Setup", "err"
    elif r.guardian_on is False:
        state, level = "OFF — the boat will NOT return on link loss", "warn"
    elif r.guardian_on is None:
        state, level = "Switching the guardian ON…", "info"
    elif r.rth_state in ("starting", "returning") and (r.rth or {}).get("want"):
        # (2026-12-02) The station's weak-link return (core/link.py).
        state = (f"RETURNING — weak link: the boat {way}; Take back control when ready"
                 if r.rth_state == "returning" else "RETURNING — weak link: ordering the guardian…")
        level = "err"
    elif armed and autonomous:
        state = f"TAKEN OVER — boat in {mode}; drives home until Take back control"
        level = "err"
    elif armed and safety == "failed":
        state, level = ("ON — safety way back NOT loaded: retraces its trail instead",
                        "warn")
    elif armed:
        timeout = (r.check or {}).get("timeout") or DEFAULT_TIMEOUT_S
        state, level = f"ON — {way} after {timeout:g} s without this laptop", "ok"
    elif r.estop_kept or estop_latched:
        # (2026-12-03, owner) An operator's E-STOP is never undone by the guardian.
        state, level = ("ON — stopped by the operator: will NOT arm or return on link "
                        "loss (Arm again re-arms)"), "warn"
    else:
        state, level = "ON — autopilot disarmed: arms itself on link loss", "warn"

    # ---- buttons ----------------------------------------------------------
    def gate(*conds: tuple[bool, str]) -> Action:
        for ok, why in conds:
            if not ok:
                return Action(False, why)
        return Action(True)

    base = ((companion_found, "guardian.py not found"),
            (fcu_connected, "the boat is not connected"),
            (reporting, "the guardian companion is not reporting"),
            (busy is None, f"busy: {busy}"))
    check = gate(*base)
    setup_action = gate(*base, (not run_active, "a run is active"))
    toggle_on = bool(reporting and not r.want_on)
    toggle = gate(*base, (bool(reporting and r.script_installed), "the script is not installed"))
    # (2026-12-03) Never while the guardian (or a failsafe) holds the boat: rearm puts the
    # thrusters back on passthrough under it. Take back control first.
    rearm = gate((fcu_connected, "the boat is not connected"),
                 (not armed, "the autopilot is already armed"),
                 (not estop_latched, "E-STOP latched — release it first"),
                 (not run_active, "a run is active — stop it first"),
                 (not autonomous, (f"the boat is in {mode}: the guardian is in control — "
                                   "Take back control first")))
    # No run gate: the hand-back resumes the run on purpose, exactly as the
    # script's own does.
    reclaim = gate(*base, (autonomous, ("nothing to take back: the boat is not "
                                        "under guardian / failsafe control")))
    # (2026-11-26) Set Home: the script restarts its trail at the boat. No run gate:
    # moving the Guardian Home during a run is the point of it.
    set_home = gate(*base,
                    (bool(reporting and r.guardian_on), "the guardian is not ON"),
                    (bool(reporting and (r.check or {}).get("set_home")),
                     "the script on the autopilot has no Set Home (upload the current one)"),
                    (not autonomous, "the guardian / a failsafe is in control"))

    return GuardianView(state=state, level=level, link=link, autopilot=autopilot,
                        flag=flag, setup=setup, home=home, messages=messages,
                        check=check, setup_action=setup_action, toggle=toggle,
                        toggle_on=toggle_on, rearm=rearm, reclaim=reclaim,
                        way_back=way_back, set_home=set_home,
                        home_point=guardian_home_point(r))


def needs_turn_off_choice(r: GuardianReadout | None, *, real_session: bool,
                          now: float | None = None) -> bool:
    """Should Turn Off Connection / app exit ask what the guardian does?

    Always in a real-robot session, whatever the guardian reports: a stale or
    misread report must never let the boat see the laptop go silent and take
    over (HOLD / retrace) without the operator having chosen it. *r* and *now*
    are kept for the callers' signature.
    """
    return bool(real_session)


def command_json(cmd: str, seq: int, **extra) -> dict:
    """One ``/link_guardian/command`` payload (``set_home`` since 2026-11-26)."""
    payload = {"cmd": cmd, "seq": int(seq)}
    payload.update(extra)
    return payload
