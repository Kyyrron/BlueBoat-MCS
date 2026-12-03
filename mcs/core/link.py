"""Weak WiFi link — the station's model of it (owner order, 2026-12-02).

The boat is steered from this laptop over the Base Station WiFi; the link guardian
(superproject ``link_guardian/``) only acts once that link is gone. This module warns
*before*, and brings the boat back while the link still carries the order.

Source. The guardian companion (``guardian.py watch``, started with every real-robot
session) reads the boat's row in the Base Station router's registration table (RouterOS
API, ``link_radio.py``, the owner's POC ``link_monitor.py``) and reports it raw in
``/link_guardian/status`` ``"link"``: ``{state: ok|no_boat|unreachable|login_refused|
error|off, dbm, clients, mac, warning, detail, age_s, hb_age}``. The station measures the
autopilot's heartbeat itself (``/mavros/state`` with ``connected``: ``DataStore.
fcu_heartbeat_t``) and classifies with ``LinkConfig``:

* level (the POC's words): GOOD >= -65 dBm | FAIR >= -75 | WEAK - risky >= -82 |
  BAD - loss likely below; NO BOAT (the boat is not on the router's WiFi) counts as BAD;
  NO DATA (router not read: login refused, unreachable, stale) is never weak by itself;
* the heartbeat silent for more than 3 s is low and bad whatever the router says;
* **low** (red area, warning) = WEAK, BAD, NO BOAT or heartbeat silent;
  **bad** (counts towards the return) = a measured BAD signal with the heartbeat here
  (owner, 2026-12-02: in a full loss the station orders nothing, the guardian acts);
  **fine** (Take back control offered) = the heartbeat here and GOOD, FAIR or NO DATA.

Weak-link return (:class:`LinkSupervisor`), whenever the guardian is ON in a real-robot
session and the boat armed: 5 s continuously bad -> hold the boat where it is (a Manual
Target: a run is paused), close the motor gate (``disable``) and order ``rth_start`` (the
script takes over now and drives home: the safety way back or the trail, LOITER at the
end). It drives home **until the operator takes control back** (owner, 2026-12-02: never
at the first heartbeat): once the link is fine for 5 s the station warns (banner, sound,
**Take back control** in the SIGNAL STRENGTH box). The same offer follows a link-loss
takeover (the script's own timers: neutral 7 s, takeover 15 s). One press
(:meth:`LinkSupervisor.take_back`): hold target at the boat, the guardian ``reclaim``
(``LGRD_RTH = 3``: HOLD -> passthrough -> MANUAL), then ``enable`` once MANUAL (only in a
session launched with motors and without an E-STOP): the run stays paused, the operator
decides (Continue Original Mission / STOP RUN / arrows). Turn OFF does the same.

The operator wins: E-STOP latched or the boat disarmed -> no return (warning only); an
E-STOP during a return cancels it (the guardian gives the boat back) and the boat stays
stopped (**Motors back ON** re-opens the gate); the return is armed again after 5 s of
good link.

Alarm: a banner and a sound at every new low episode (low again after >= 30 s not low),
another banner and sound when a return starts.

Qt-free and rclpy-free, so the smoke test can pin every rule with a fake clock.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

# Levels (keys) and the POC's words for them.
GOOD, FAIR, WEAK, BAD, NO_BOAT, NO_DATA = "GOOD", "FAIR", "WEAK", "BAD", "NO BOAT", "NO DATA"
LABELS = {GOOD: "GOOD", FAIR: "FAIR", WEAK: "WEAK - risky", BAD: "BAD - loss likely",
          NO_BOAT: "NO BOAT on the WiFi", NO_DATA: "NO DATA"}
#: Ranks of the weak-link area's cells (the worst is kept).
AREA_WEAK, AREA_BAD = 1, 2

# Supervisor states.
WATCH, RETURNING, HANDBACK = "watch", "returning", "handback"


def pct(dbm: float) -> int:
    """The POC's percentage: -100 dBm = 0 %, -50 dBm or better = 100 %."""
    return int(max(0, min(100, round(2 * (dbm + 100)))))


def level_of(dbm: float, cfg) -> str:
    """GOOD / FAIR / WEAK / BAD for a signal strength (``cfg``: LinkConfig)."""
    if dbm >= cfg.good_dbm:
        return GOOD
    if dbm >= cfg.fair_dbm:
        return FAIR
    if dbm >= cfg.bad_dbm:
        return WEAK
    return BAD


@dataclass
class LinkSample:
    """The link at one station tick."""

    level: str = NO_DATA
    dbm: float | None = None
    pct: int | None = None
    hb_age: float | None = None       # s since the autopilot's last heartbeat
    hb_silent: bool = False
    router: str = ""                  # the companion's router state
    detail: str = ""                  # why NO DATA (operator text)
    warning: str = ""                 # e.g. several stations on the WiFi
    clients: int = 0
    valid: bool = False               # a link report and a first heartbeat were seen

    @property
    def low(self) -> bool:
        return self.valid and (self.level in (WEAK, BAD, NO_BOAT) or self.hb_silent)

    @property
    def bad(self) -> bool:
        """Counts towards the weak-link return: a measured BAD signal while the boat
        still hears us (2026-12-02: in a full loss - no heartbeat, the boat off the
        WiFi - the station orders nothing; the guardian's own timers act)."""
        return self.valid and self.level == BAD and not self.hb_silent

    @property
    def good(self) -> bool:
        return self.valid and self.level in (GOOD, FAIR) and not self.hb_silent

    @property
    def fine(self) -> bool:
        """The link carries: the heartbeat here and the signal not weak (or not read).
        Take back control is offered after ``release_s`` of it."""
        return (self.hb_age is not None and not self.hb_silent
                and self.level in (GOOD, FAIR, NO_DATA))

    @property
    def area_rank(self) -> int:
        """0 = not low; AREA_WEAK / AREA_BAD for the map's weak-link area."""
        if not self.low:
            return 0
        return AREA_BAD if (self.level in (BAD, NO_BOAT) or self.hb_silent) else AREA_WEAK

    @property
    def label(self) -> str:
        return LABELS.get(self.level, self.level)

    def text(self) -> str:
        """'-68 dBm · 64 % · FAIR' (the POC's line, station style)."""
        if self.dbm is not None:
            return f"{self.dbm:.0f} dBm · {self.pct} % · {self.label}"
        if self.level == NO_BOAT:
            return "0 % · NO BOAT on the WiFi"
        return "NO DATA"

    def heartbeat_text(self) -> str:
        if self.hb_age is None:
            return "none yet"
        return f"{self.hb_age:.1f} s ago" + ("  SILENT" if self.hb_silent else "")

    def colour_level(self) -> str:
        """'ok' | 'warn' | 'err' | 'off' for the bar and the level text."""
        if self.level == GOOD and not self.hb_silent:
            return "ok"
        if self.level == FAIR and not self.hb_silent:
            return "warn"
        if self.level == NO_DATA and not self.hb_silent:
            return "off"
        return "err"


def sample(readout, hb_t: float | None, now: float, cfg) -> LinkSample:
    """Classify the companion's last ``link`` report (``readout``: GuardianReadout or
    None) and the station's own heartbeat stamp ``hb_t`` at station time ``now``."""
    hb_age = None if hb_t is None else max(0.0, now - hb_t)
    hb_silent = hb_age is not None and hb_age > cfg.hb_silent_s
    link = getattr(readout, "link", None) if readout is not None else None
    s = LinkSample(hb_age=hb_age, hb_silent=hb_silent,
                   valid=isinstance(link, dict) and hb_age is not None)
    if readout is None or not readout.fresh(now):
        s.detail = "guardian companion not reporting"
        return s
    if not isinstance(link, dict):
        s.detail = "older guardian companion: no link report"
        return s
    state = str(link.get("state") or "")
    s.router = state
    s.warning = str(link.get("warning") or "")
    try:
        s.clients = int(link.get("clients") or 0)
    except (TypeError, ValueError):
        s.clients = 0
    age = link.get("age_s")
    reading_age = None
    if isinstance(age, (int, float)):
        reading_age = float(age) + max(0.0, now - readout.received_t)
    fresh = reading_age is not None and reading_age <= cfg.reading_fresh_s
    detail = str(link.get("detail") or "")
    if state in ("ok", "no_boat") and not fresh:
        s.detail = (f"router reading {reading_age:.0f} s old" if reading_age is not None
                    else "no router reading yet")
    elif state == "ok":
        try:
            dbm = float(link.get("dbm"))
        except (TypeError, ValueError):
            s.detail = "no signal strength in the router's report"
            return s
        if not math.isfinite(dbm):
            s.detail = "no signal strength in the router's report"
            return s
        s.dbm, s.pct, s.level = dbm, pct(dbm), level_of(dbm, cfg)
    elif state == "no_boat":
        s.level, s.pct = NO_BOAT, 0
    elif state == "login_refused":
        s.detail = 'router login refused: set "link": {"router_password": ...} in config.json'
    elif state == "unreachable":
        s.detail = "router unreachable" + (f" ({detail})" if detail else "")
    elif state == "off":
        s.detail = "router not polled (link.enabled / link.router_host)"
    else:
        s.detail = "router: " + (detail or state or "?")
    return s


@dataclass
class ReturnInputs:
    """What the supervisor needs besides the link sample (main window, each tick)."""

    real_session: bool = False
    companion_fresh: bool = False
    guardian_on: bool | None = None
    rth_supported: bool = False      # the script on the autopilot has LGRD_RTH
    rth: dict | None = None          # the companion's 'rth' report
    estop_latched: bool = False
    motors_enabled: bool = False     # the session was launched with motors enabled
    fcu_mode: str = ""
    has_position: bool = False       # odometry known: a hold target can be placed
    armed: bool = True               # the autopilot is armed (/mavros/state)
    guardian_in_charge: bool = False  # armed in an autonomous mode: the guardian drives


@dataclass
class Intent:
    """One thing the main window must do (in list order)."""

    kind: str          # alert_low | alert_return | alert_good | hold_here | disable |
    #                    enable | rth_start | rth_stop | banner | banner_clear
    text: str = ""
    level: str = ""    # banner: 'warn' | 'err' | 'ok'
    timeout_s: float = 0.0   # banner: 0 = until replaced, clicked or cleared


@dataclass
class LinkSupervisor:
    """Low-link alarm, weak-link return and the Take back control offer (module
    docstring). ``step`` once per tick; ``take_back`` when the operator takes control
    back (Take back control, Turn OFF); ``cancel`` at an E-STOP; ``motors_on`` /
    ``motors_released`` when the gate is re-opened by the operator. The caller records
    the seq of each rth order it sent in ``rth_seq``."""

    cfg: object
    state: str = WATCH
    bad_since: float | None = None
    good_since: float | None = None
    fine_since: float | None = None
    low_since: float | None = None
    low_ended: float | None = None
    suppressed: bool = False          # an operator cancelled a return: until good
    motors_held: bool = False         # 'disable' sent, 'enable' not yet
    rth_seq: int | None = None        # seq of the last rth order the caller sent
    rth_sent_t: float | None = None
    rth_confirmed: bool = False       # the companion reported 'returning' for our order
    handback_t: float | None = None
    blocked_said: bool = False
    offer: bool = False               # the link is fine: Take back control offered
    offer_said: bool = False
    note: str = ""                    # last operator-facing detail (box row tooltip)

    def reset(self) -> None:
        """A launch ended: forget everything but the configuration."""
        cfg = self.cfg
        self.__init__(cfg)

    # ---------------------------------------------------------------- rules
    def can_return(self, inp: ReturnInputs) -> tuple[bool, str]:
        cfg = self.cfg
        if not inp.real_session:
            return False, "real-robot sessions only"
        if not cfg.auto_return:
            return False, "auto-return off in the config (link.auto_return)"
        if not inp.companion_fresh:
            return False, "guardian companion not reporting"
        if inp.guardian_on is not True:
            return False, "guardian OFF"
        if not inp.rth_supported:
            return False, "old script on the autopilot (upload the current link_guardian.lua)"
        if inp.estop_latched:
            return False, "E-STOP latched"
        if not inp.armed:
            return False, "boat disarmed"
        if self.suppressed:
            return False, f"cancelled by the operator: armed again after {cfg.release_s:g} s of good link"
        return True, ""

    def _rth_mine(self, inp: ReturnInputs) -> dict:
        rth = inp.rth if isinstance(inp.rth, dict) else {}
        return rth if (self.rth_seq is not None and rth.get("seq") == self.rth_seq) else {}

    def _send(self, out: list, kind: str, now: float) -> None:
        out.append(Intent(kind))
        self.rth_sent_t = now
        self.rth_seq = None          # the caller fills it in

    def _offer(self, out: list, fine_for: float, what: str) -> None:
        """The link is fine (heartbeat here, signal not weak): offer Take back control
        (owner, 2026-12-02: warned, one press; the guardian never hands back alone)."""
        cfg = self.cfg
        if fine_for < cfg.release_s:
            if fine_for <= 0.0:
                self.offer = False
                self.offer_said = False
            return
        self.offer = True
        if not self.offer_said:
            self.offer_said = True
            out.append(Intent("alert_good"))
            out.append(Intent("banner", (
                f"LINK FINE AGAIN — {what}. Press Take back control (one press): the "
                "boat holds where it is, run paused."), "ok"))

    # ---------------------------------------------------------------- tick
    def step(self, now: float, s: LinkSample, inp: ReturnInputs) -> list[Intent]:
        cfg = self.cfg
        out: list[Intent] = []
        if not inp.real_session:
            if self.state != WATCH or self.motors_held or self.low_since is not None:
                self.reset()
            return out

        # Timers: continuously bad / good / fine / low.
        self.bad_since = (self.bad_since if self.bad_since is not None else now) if s.bad else None
        self.good_since = (self.good_since if self.good_since is not None else now) if s.good else None
        self.fine_since = (self.fine_since if self.fine_since is not None else now) if s.fine else None
        bad_for = now - self.bad_since if self.bad_since is not None else 0.0
        good_for = now - self.good_since if self.good_since is not None else 0.0
        fine_for = now - self.fine_since if self.fine_since is not None else 0.0

        # New low episode: banner + sound.
        if s.low:
            if self.low_since is None:
                self.low_since = now
                if self.low_ended is None or now - self.low_ended >= cfg.alert_rearm_s:
                    out.append(Intent("alert_low"))
                    out.append(Intent("banner", self._low_text(s), "err", 15.0))
        elif self.low_since is not None:
            self.low_since = None
            self.low_ended = now

        if self.suppressed and good_for >= cfg.release_s:
            self.suppressed = False
        if not s.bad:
            self.blocked_said = False

        # An E-STOP during a return: the operator's choice (the main window also
        # cancels at the E-STOP itself; this is the fallback).
        if self.state == RETURNING and inp.estop_latched:
            out += self.cancel(now, "E-STOP")
            return out
        # The guardian turned OFF during a return (the script gives the boat back at
        # OFF): the same as Take back control.
        if self.state == RETURNING and inp.guardian_on is False:
            out += self.take_back(now, inp, "guardian turned OFF")
            return out

        if self.state == WATCH:
            if bad_for >= cfg.trigger_s and not inp.guardian_in_charge:
                ok, why = self.can_return(inp)
                if ok:
                    self.state = RETURNING
                    self.rth_confirmed = False
                    self.offer = self.offer_said = False
                    self.note = ""
                    out.append(Intent("alert_return"))
                    out.append(Intent("banner", (
                        f"WEAK-LINK RETURN — signal {s.label} for {cfg.trigger_s:g} s: motors "
                        "stopped, the guardian brings the boat home. Take back control is "
                        "offered once the link is fine."), "err"))
                    if inp.has_position:
                        out.append(Intent("hold_here"))
                    out.append(Intent("disable"))
                    self.motors_held = True
                    self._send(out, "rth_start", now)
                elif not self.blocked_said:
                    self.blocked_said = True
                    self.note = why
                    out.append(Intent("alert_low"))
                    out.append(Intent("banner", (
                        f"SIGNAL BAD for {cfg.trigger_s:g} s — no auto-return ({why}). "
                        "Bring the boat back now."), "err", 20.0))
            elif inp.guardian_in_charge and inp.guardian_on is not False:
                # A link-loss takeover (the script's own timers): the boat drives home
                # until the operator takes control back.
                if not self.motors_held:
                    # (2026-12-03) Close the motor gate, as a weak-link return does: in
                    # GUIDED / RTL the laptop's RC throttle would raise the autopilot's
                    # speed (Rover Mode::calc_speed_nudge). Re-opened at the hand-back
                    # (``_reopen``) or by Motors back ON.
                    out.append(Intent("disable"))
                    self.motors_held = True
                self._offer(out, fine_for, "the guardian drives the boat home (link loss)")
            else:
                self.offer = self.offer_said = False
        elif self.state == RETURNING:
            mine = self._rth_mine(inp)
            st = mine.get("state")
            if st == "returning":
                self.rth_confirmed = True
                self.note = ""
            if st == "refused":
                # The script will not drive: the return is over and the operator gets
                # control back at once (owner, 2026-12-02: "we should be in control
                # whenever we can"): hold here, motors back on.
                self.state = WATCH
                self.suppressed = True
                self.offer = self.offer_said = False
                self.note = str(mine.get("detail") or "refused")
                out += self._reopen(inp, (
                    f"Auto-return REFUSED by the guardian ({self.note}). You have control: "
                    "the boat holds here (run paused) — bring it back yourself."), "err")
            elif self.rth_confirmed or inp.guardian_in_charge:
                self._offer(out, fine_for, "the guardian drives the boat home")
            elif fine_for >= cfg.release_s:
                # The order never reached the boat and the link is fine again: nothing
                # to hand back, the station has the boat.
                self.state = WATCH
                self.note = "the return order never reached the boat"
                out += self._reopen(inp, (
                    "The return order never reached the boat, and the link is fine again: "
                    "you have control; the boat holds here (run paused)."))
            elif (not s.hb_silent and s.level != NO_BOAT
                  and (self.rth_sent_t is None or now - self.rth_sent_t >= cfg.retry_s)):
                # Re-sent only while the boat hears us; in a full loss the script's own
                # timers decide (the station never orders anything then).
                if st == "failed":
                    self.note = str(mine.get("detail") or "")
                self._send(out, "rth_start", now)
        elif self.state == HANDBACK:
            if inp.fcu_mode == "MANUAL" and not inp.guardian_in_charge:
                self.state = WATCH
                out += self._reopen(inp, (
                    "Control is back — the boat holds here (run paused). Continue Original "
                    "Mission to go on."), "ok")
            elif now - (self.handback_t or now) > cfg.handback_timeout_s:
                self.state = WATCH
                self.offer_said = False
                self.note = "hand-back not confirmed"
                out.append(Intent("banner", (
                    f"Control not back after {cfg.handback_timeout_s:g} s (boat in "
                    f"{inp.fcu_mode or '?'}). Press Take back control again."), "err"))
        return out

    def _reopen(self, inp: ReturnInputs, text: str, level: str = "warn") -> list[Intent]:
        """Control back with the station: hold here and re-open the motor gate when
        allowed."""
        out: list[Intent] = []
        self.offer = self.offer_said = False
        if inp.has_position:
            out.append(Intent("hold_here"))
        if self.motors_held and inp.motors_enabled and not inp.estop_latched:
            out.append(Intent("enable"))
            self.motors_held = False
            out.append(Intent("banner", text, level, 20.0))
        elif self.motors_held:
            why = "E-STOP latched" if inp.estop_latched else "session launched without motors"
            out.append(Intent("banner", text + f" Motors stay off ({why}).", level, 20.0))
            if not inp.motors_enabled:
                self.motors_held = False     # nothing to re-open
        else:
            out.append(Intent("banner", text, level, 20.0))
        return out

    # ---------------------------------------------------------------- operator
    def takeover_active(self, inp: ReturnInputs) -> bool:
        """Something to take back: a weak-link return, or the guardian in charge."""
        return self.state in (RETURNING, HANDBACK) or bool(inp.guardian_in_charge)

    def take_back(self, now: float, inp: ReturnInputs, why: str = "Take back control"
                  ) -> list[Intent]:
        """Take back control / Turn OFF (owner, 2026-12-02: the only ways the guardian
        gives the boat back, besides an E-STOP): hold where the boat is (run paused);
        the main window sends the guardian ``reclaim`` (or ``off``). Once the autopilot
        is in MANUAL the motor gate re-opens (``step``). No new return until
        ``release_s`` of good link. Nothing when there is nothing to take back."""
        if not self.takeover_active(inp):
            return []
        self.state = HANDBACK
        self.handback_t = now
        self.suppressed = True
        self.good_since = None           # 'release_s of good link' counts from now
        self.offer = self.offer_said = False
        self.note = why
        out: list[Intent] = []
        if inp.has_position:
            out.append(Intent("hold_here"))
        out.append(Intent("banner", f"{why}: the guardian gives the boat back…", "warn"))
        return out

    def cancel(self, now: float, why: str, send_stop: bool = True) -> list[Intent]:
        """E-STOP: a return in progress ends (``rth_stop`` = the hand-back order), the
        boat stays stopped, no new return until ``release_s`` of good link. (2026-12-03)
        The main window sends ``rth_estop`` itself at every E-STOP (the guardian latches
        it and hands back, a link-loss takeover included) and calls this with
        ``send_stop=False``."""
        if self.state not in (RETURNING, HANDBACK):
            return []
        self.state = WATCH
        self.suppressed = True
        self.good_since = None
        self.offer = self.offer_said = False
        self.note = f"cancelled: {why}"
        out: list[Intent] = []
        if send_stop:
            self._send(out, "rth_stop", now)
        out.append(Intent("banner", (
            f"Weak-link return CANCELLED ({why}). The boat stays stopped: Motors back ON "
            "(SIGNAL STRENGTH box) when ready."), "warn", 20.0))
        return out

    def motors_on(self) -> None:
        """The operator re-opened the gate (Motors back ON)."""
        self.motors_held = False

    def motors_released(self) -> None:
        """Release E-STOP published 'enable': the gate is open again."""
        self.motors_held = False

    # ---------------------------------------------------------------- display
    def _low_text(self, s: LinkSample) -> str:
        if s.hb_silent and s.level not in (WEAK, BAD, NO_BOAT):
            what = f"NO HEARTBEAT from the boat for {s.hb_age:.0f} s"
        else:
            what = f"WEAK LINK — {s.text()}"
        tail = (f"Auto-return after {self.cfg.trigger_s:g} s BAD signal."
                if self.cfg.auto_return else "Auto-return is off.")
        return f"{what}. The boat may lose the Base Station: bring it closer. {tail}"

    def status(self, now: float, s: LinkSample, inp: ReturnInputs) -> tuple[str, str]:
        """(text, level) of the box's Auto-return row."""
        cfg = self.cfg
        if self.state == RETURNING:
            if self.offer:
                return "RETURNING — link fine: Take back control", "warn"
            if self.rth_confirmed:
                return "RETURNING — the guardian drives home", "err"
            return "RETURNING — ordering the guardian…", "err"
        if self.state == HANDBACK:
            return "taking back control…", "warn"
        if inp.guardian_in_charge:
            if self.offer:
                return "TAKEN OVER — link fine: Take back control", "warn"
            return "TAKEN OVER (link lost) — the guardian drives home", "err"
        if self.motors_held:
            return "motors held — Motors back ON", "warn"
        ok, why = self.can_return(inp)
        if not ok:
            return f"off: {why}", "warn" if inp.real_session else "off"
        if not s.valid:
            return "waiting for the link report and the heartbeat", "info"
        if self.bad_since is not None:
            left = max(0.0, cfg.trigger_s - (now - self.bad_since))
            return f"BAD — return in {left:.0f} s", "err"
        return f"armed — after {cfg.trigger_s:g} s BAD", "ok"

    @property
    def returning(self) -> bool:
        return self.state in (RETURNING, HANDBACK)


@dataclass
class LinkArea:
    """Where the link was low: square cells of ``cell_m`` in a lat/lon grid (the map's
    frame is reset at every launch; lat/lon survive it). Each cell keeps its worst rank.
    Cleared only by Clear Paths."""

    cell_m: float = 3.0
    lat0: float | None = None          # sets the longitude step (fixed at the first cell)
    cells: dict = field(default_factory=dict)    # (i, j) -> AREA_WEAK | AREA_BAD
    version: int = 0

    def _steps(self) -> tuple[float, float]:
        dlat = self.cell_m / 111_320.0
        dlon = self.cell_m / (111_320.0 * max(0.05, math.cos(math.radians(self.lat0 or 0.0))))
        return dlat, dlon

    def add(self, lat: float, lon: float, rank: int) -> bool:
        """Mark the cell under (lat, lon); True when the area changed."""
        if rank <= 0 or lat is None or lon is None:
            return False
        if not (math.isfinite(lat) and math.isfinite(lon)) or (lat == 0.0 and lon == 0.0):
            return False
        if self.lat0 is None:
            self.lat0 = float(lat)
        dlat, dlon = self._steps()
        key = (math.floor(lat / dlat), math.floor(lon / dlon))
        if self.cells.get(key, 0) >= rank:
            return False
        self.cells[key] = rank
        self.version += 1
        return True

    def cells_latlon(self) -> list[tuple[float, float, float, float, int]]:
        """[(lat_south, lon_west, lat_north, lon_east, rank), ...]."""
        dlat, dlon = self._steps()
        return [(i * dlat, j * dlon, (i + 1) * dlat, (j + 1) * dlon, r)
                for (i, j), r in self.cells.items()]

    def clear(self) -> None:
        if self.cells or self.lat0 is not None:
            self.cells = {}
            self.lat0 = None
            self.version += 1


# ------------------------------------------------------------------ the "?" window
# (owner order, 2026-12-02: a summary of every boat behaviour, and the laptop-side
# settings editable from the station; nothing here lives on the boat.)

#: The LinkConfig fields the "?" window edits: (field, label, unit, minimum, maximum,
#: step, decimals); unit "" = an on / off switch.
SETTINGS = (
    ("good_dbm", "GOOD from", "dBm", -100.0, -30.0, 1.0, 0),
    ("fair_dbm", "FAIR from (below: WEAK = warning, red area)", "dBm", -100.0, -30.0, 1.0, 0),
    ("bad_dbm", "WEAK from (below: BAD = counts towards the return)", "dBm",
     -100.0, -30.0, 1.0, 0),
    ("hb_silent_s", "No heartbeat counts as BAD after", "s", 1.0, 30.0, 0.5, 1),
    ("trigger_s", "Auto-return after BAD for", "s", 1.0, 60.0, 1.0, 1),
    ("release_s", "Take back control offered after a fine link for", "s",
     1.0, 60.0, 1.0, 1),
    ("alert_rearm_s", "A new warning only after this long without a weak link", "s",
     0.0, 600.0, 5.0, 0),
    ("retry_s", "Re-send an unanswered return order every", "s", 0.5, 10.0, 0.5, 1),
    ("handback_timeout_s", "Take back control must be confirmed within", "s",
     5.0, 60.0, 1.0, 0),
    ("reading_fresh_s", "A signal reading older than this is NO DATA", "s", 2.0, 30.0, 1.0, 0),
    ("auto_return", "Auto-return", "", 0, 1, 1, 0),
    ("sound", "Sounds", "", 0, 1, 1, 0),
)
SETTING_NAMES = tuple(s[0] for s in SETTINGS)


def settings_of(cfg) -> dict:
    """The editable values of ``cfg`` (LinkConfig)."""
    return {name: getattr(cfg, name) for name in SETTING_NAMES}


def validate_settings(values: dict) -> list[str]:
    """Operator-readable problems; empty = the values can be applied."""
    problems = []
    for name, label, unit, lo, hi, *_ in SETTINGS:
        if not unit:
            continue
        v = values.get(name)
        if not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
            problems.append(f"{label}: between {lo:g} and {hi:g} {unit}")
    if not problems and not values["good_dbm"] > values["fair_dbm"] > values["bad_dbm"]:
        problems.append("the levels must go down: GOOD above FAIR above WEAK")
    return problems


def apply_settings(cfg, values: dict) -> list[str]:
    """Set the values on ``cfg`` (they act at the next tick); the names that changed."""
    changed = []
    for name, _label, unit, *_ in SETTINGS:
        if name not in values:
            continue
        v = bool(values[name]) if not unit else float(values[name])
        if getattr(cfg, name) != v:
            setattr(cfg, name, v)
            changed.append(name)
    return changed


def behaviour_summary(cfg, neutral_s: float | None = None,
                      timeout_s: float | None = None,
                      fallback: tuple[float, float] = (7.0, 15.0)
                      ) -> list[tuple[str, list[tuple]]]:
    """Every boat behaviour in a few lines: [(section, [(when, what, control back)])].
    ``neutral_s`` / ``timeout_s``: the boat's LGRD_NEUTRAL / LGRD_TIMEOUT as Check read
    them; None: ``fallback`` (the values chosen on this laptop), starred."""
    n = f"{neutral_s:g} s" if neutral_s is not None else f"{fallback[0]:g} s*"
    t = f"{timeout_s:g} s" if timeout_s is not None else f"{fallback[1]:g} s*"
    back = (f"link fine for {cfg.release_s:g} s: warning + sound, then Take back control "
            "(one press): holds here, run paused")
    loss = [
        (f"no laptop for 0 – {n}", "keeps the last command", "—"),
        (f"no laptop for {n}", "thrusters neutral: the boat drifts",
         "the laptop is heard: released at once"),
        (f"no laptop for {t}",
         ("the guardian drives home: the run's safety way back, else its trail to the "
          "Guardian Home; waits there (LOITER). Once the link is back the station holds its motors off. "
          "Never after an E-STOP: that boat stays disarmed, thrusters neutral"), back),
        ("laptop heard, its thrust stream stopped for 2 s",
         "thrusters neutral (robot_interface not streaming)", "the stream resumes: released"),
        ("the guardian script stops (GUARDIAN box: SCRIPT STOPPED)",
         "NO protection: ArduPilot's own failsafe cannot move or stop the thrusters",
         "restart the autopilot"),
        ("guardian OFF", "none of this: the boat keeps its last command", "—"),
    ]
    weak = [((f"below {cfg.fair_dbm:g} dBm (WEAK), the boat off the WiFi, or no heartbeat "
              f"for {cfg.hb_silent_s:g} s"),
             (f"warning + sound (again after {cfg.alert_rearm_s:g} s without), red area "
              "on the map"), "—")]
    if cfg.auto_return:
        weak += [
            ((f"signal BAD (below {cfg.bad_dbm:g} dBm) for {cfg.trigger_s:g} s, the boat "
              "still heard, guardian ON, armed, no E-STOP"),
             "run paused, motors stopped, the guardian drives home now (same route)", back),
            ("the guardian refuses the order", "control back at once: the boat holds",
             "you drive"),
            ("the boat disarmed, E-STOP, guardian OFF", "warning only: no return", "—"),
        ]
    else:
        weak += [("BAD", "nothing more: auto-return is OFF (Settings)", "—")]
    buttons = [
        ("E-STOP", ("thrust 0, motors off, disarmed, latched; no auto-return; ends a "
                    "return or a takeover (the boat stays stopped); the guardian never "
                    "re-arms it, even on a link loss"), "Release E-STOP, then Arm again"),
        ("Take back control", ("the guardian gives the boat back now (MANUAL): it holds "
                               "where it is, run paused, motors on"),
         "Continue Original Mission"),
        ("Turn OFF (GUARDIAN)", ("no protection any more; gives the boat back like Take "
                                 "back control"), "Continue Original Mission"),
        ("Manual Target / arrows", ("pause the run (arrows: thrust 0 half a second after "
                                    "the last key)"), "Continue Original Mission"),
        ("START RUN", "waits while a return runs or the motors are held", "—"),
    ]
    return [("LINK LOST — the guardian on the boat (guardian ON)", loss),
            ("WEAK WIFI — this station (real-robot session)", weak),
            ("YOUR BUTTONS", buttons)]
