"""High-level operator commands, the **E-STOP** and the **safe-shutdown guarantee**.

Three operator actions, three separate jobs — deliberately NOT nested, so the
operator can cut the motors without giving the servo mapping back, and give the
mapping back without ending the mission:

===========================  =========================  ===========================
Action                       Publishes                  Terminates the launch?
===========================  =========================  ===========================
E-STOP                       ``stop``                   **no**
E-STOP + Stop Override       ``stop`` then ``default``  **no**
Release E-STOP               ``enable``                 **no**
Stop Mission / App Exit      ``default``                yes, after confirmation
(Turn Off Connection in a
real-robot run session)
===========================  =========================  ===========================

In a run session (every real-robot launch) the two terminating
paths first end a run that is still active (``stop`` on
``/blueboat/run_command``, so its CSV is closed and filed by the control stack
rather than by the teardown), then run the same sequence, unchanged.
``Release E-STOP`` exists because a session stays connected between runs: it
publishes ``enable``, the only token that clears ``robot_interface``'s latch --
which also re-opens the motor gate, so the station offers it only in a session
launched with motors enabled.

``stop`` is what an emergency stop should be: ``robot_interface`` zeroes the thrust,
disables the motor gate, disarms and **latches** until an explicit ``enable``, all
without leaving override. Leaving override is a *transfer* of authority — the RC
channels go back to whatever else is transmitting — so it is the operator's
separate, deliberate second action, not part of the panic button.

Its acknowledgement is ``/blueboat/controller_ready`` going ``False``, which
``robot_interface`` publishes the moment it latches.

Every path that terminates ROS2 nodes — Stop Mission and Application Exit —
funnels through one sequence, :meth:`CommandCenter.safe_shutdown`, which
guarantees that::

    ros2 topic pub --once /blueboat/input_str std_msgs/msg/String "data: default"

has actually been transmitted and received before anything is killed.

How the guarantee is implemented (layered, strongest evidence first)
--------------------------------------------------------------------
1. **Graph verification (delivery precondition).** Before publishing, the
   sequence queries ``publisher.get_subscription_count()`` — the ROS2 graph
   count of DDS subscriptions *matched* to our RELIABLE writer. A count > 0
   proves ``robot_interface``'s subscription has completed QoS discovery
   with this publisher: under DDS reliable QoS, a sample handed to the
   writer will then be delivered (with retransmission) as long as the writer
   stays alive. A count of 0 is reported to the operator (no subscriber
   in the control stack could receive the command) and the sequence still publishes
   and re-checks, in case discovery completes within the window.
2. **Publication.** ``publish()`` is synchronous into the DDS writer: when
   it returns, the sample is queued in the reliable send path. This is the
   "publication succeeded" check — an exception here aborts nothing silently;
   it is surfaced and the sequence falls back to step 4's grace delay.
3. **End-to-end application acknowledgement.** The strongest confirmation
   available in this stack: ``param_set`` echoes the applied mode on
   ``/blueboat/param_mode``. Receiving ``'default'`` back proves the command
   traversed publisher → robot_interface → param_set and was *acted on*, not
   merely delivered. The sequence waits for this echo up to
   ``shutdown_confirm_timeout_s`` (25 s: param_set's pull + writes + read-back
   over the WiFi link outlast a couple of seconds, and a launch killed
   mid-sequence leaves the thrusters on passthrough); at half the timeout it
   republishes once (idempotent — 'default' is a mode, not an increment).

   ``param_set`` now HEARTBEATS that topic at 1 Hz so a late station sees the
   mode without waiting for a transition. A heartbeat is not evidence that this
   command was acted on, so the sequence snapshots the last known mode before
   publishing and requires a *transition* into ``'default'``. The one case it
   accepts without a transition is a boat that was already in ``'default'`` when
   the operator asked — the state being demanded already holds, and that is
   reported as its own confirmation level rather than dressed up as an echo.
4. **Reliable-writer flush fallback.** If no echo arrives (e.g. ``param_set``
   not running) and the sequence would **terminate**, nothing is killed yet:
   ``SignalBus.shutdown_unconfirmed`` asks the operator, who either waits
   again (:meth:`shutdown_retry`, 'default' republished) or terminates
   anyway (:meth:`shutdown_force`); a late echo meanwhile still confirms. A
   non-terminating sequence (Stop Override) and the operator's "terminate
   anyway" fall back to the matched-subscription evidence from step 1 plus a
   ``estop_flush_delay_s`` grace period — during which the process, node and
   writer are deliberately kept alive so the reliable protocol can complete
   its handshake/retransmissions — is accepted as transmission confirmation,
   and the operator is told which level of confirmation was obtained.
4b. **MANUAL (guardian OFF only).** When the operator turned the link guardian
   OFF first (:meth:`guardian_off_and_disarm` succeeded) and 'default' is
   confirmed, a terminating sequence publishes ``manual`` (robot_interface
   sets the autopilot's MANUAL mode) unless ``/mavros/state`` already reads
   MANUAL, and waits up to ``guardian.manual_confirm_timeout_s`` for it, so the
   boat is left in the mode BlueOS / QGC drive it in. Never after "Keep ON":
   there the guardian is meant to take the boat HOME.
5. **Only after 3 or 4 completes** does node termination begin
   (:meth:`LaunchManager.stop`, itself SIGINT-first). The ordering is
   enforced structurally: termination lives in :meth:`_finish`, reachable
   only from the confirmation slots. Nothing in the application calls
   ``LaunchManager.stop`` directly except this class and the launch
   manager's own idle finalisation.

On completion the sequence emits ``SignalBus.shutdown_sequence_finished`` so
asynchronous callers (Application Exit) can proceed.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Callable
from enum import Enum, auto

from PySide6.QtCore import QObject, QTimer

from mcs.config.settings import AppConfig
from mcs.core.signals import SignalBus
from mcs.ros.launch_manager import LaunchManager
from mcs.ros.ros_manager import RosManager

_LOG = logging.getLogger(__name__)


class _Phase(Enum):
    IDLE = auto()
    WAIT_CONFIRM = auto()
    WAIT_OPERATOR = auto()   # no echo in time; the operator decides
    WAIT_MANUAL = auto()     # 'manual' published, waiting for /mavros/state
    FLUSHING = auto()


class CommandCenter(QObject):
    """Publishes operator commands; owns the safe-shutdown sequence."""

    def __init__(
        self,
        cfg: AppConfig,
        bus: SignalBus,
        ros: RosManager,
        launcher: LaunchManager,
    ) -> None:
        super().__init__()
        self._cfg = cfg
        self._bus = bus
        self._ros = ros
        self._launcher = launcher
        self._phase = _Phase.IDLE
        self._terminate_after = False
        self._republished = False
        self._simulation = False
        self._reason = ""
        # Set when the guardian was confirmed OFF for this turn-off: the
        # terminating sequence then also returns the autopilot to MANUAL.
        self._restore_manual = False
        self._manual_deadline = 0.0
        self._manual_timer = QTimer(self)
        self._manual_timer.setInterval(100)
        self._manual_timer.timeout.connect(self._poll_manual)
        self._mode_toggle_next = "default"  # state of the Default/Override button
        # Last mode seen on /blueboat/param_mode. param_set heartbeats that topic,
        # so a repeat is not evidence of anything; the sequence needs a
        # transition, and this is what a transition is measured against.
        self._last_param_mode: str | None = None
        self._mode_before: str | None = None   # snapshot taken per sequence
        self._confirm_timer = QTimer(self)
        self._confirm_timer.setSingleShot(True)
        self._confirm_timer.timeout.connect(self._on_confirm_timeout)
        self._retry_timer = QTimer(self)
        self._retry_timer.setSingleShot(True)
        self._retry_timer.timeout.connect(self._on_retry)
        bus.param_mode_received.connect(self._on_param_mode)

        # E-STOP acknowledgement, kept in its own tiny state machine rather than
        # in _phase: the panic button must never be blocked by, and must never
        # block, an in-flight 'default' sequence.
        self._estop_pending = False
        # Latched since the last 'stop' this station published, until it
        # publishes 'enable' (Release E-STOP). What the robot really holds is
        # confirmed by controller_ready; this is the station's own record.
        self._estop_latched = False
        self._estop_timer = QTimer(self)
        self._estop_timer.setSingleShot(True)
        self._estop_timer.timeout.connect(self._on_estop_timeout)
        bus.controller_ready_received.connect(self._on_controller_ready)

        # Run sessions: called before a terminating sequence so an active run
        # is stopped (and filed) first. Set by RunSession; None outside one.
        self._before_terminate: Callable[[], None] | None = None

        # Link guardian: commands to its companion are seq-numbered; the
        # turn-off pre-step watches the companion's report and /mavros/state.
        self._guardian_seq = 0
        self._guardian = None               # last GuardianReadout
        self._fcu_armed = False
        self._fcu_mode = ""
        self._goff_done: Callable[[bool, str], None] | None = None
        self._goff_phase = ""               # '' | 'off' | 'disarm'
        self._goff_seq = -1
        self._goff_deadline = 0.0
        self._goff_timer = QTimer(self)
        self._goff_timer.setInterval(100)
        self._goff_timer.timeout.connect(self._poll_guardian_off)
        bus.guardian_status_received.connect(self._on_guardian_status)
        bus.mavros_state_received.connect(self._on_mavros_state)

    # ------------------------------------------------------------- commands
    def _node(self):
        node = self._ros.node
        if node is None:
            self._bus.ros_log.emit("Cannot publish: ROS layer not running.")
        return node

    def publish_manual_target(self, x: float, y: float) -> None:
        node = self._node()
        if node:
            node.publish_manual_target(x, y)

    def resume_original_mission(self) -> None:
        """Publish the [0.0, 0.0] manual target that hands control back."""
        node = self._node()
        if node:
            node.publish_manual_target(0.0, 0.0)

    def publish_mode_toggle(self) -> str:
        """'Publish Default/Override Control Mode' button: alternates the two.

        Returns the command that was just published (for button relabelling).
        """
        node = self._node()
        if node is None:
            return self._mode_toggle_next
        cmd = self._mode_toggle_next
        node.publish_input_str(cmd)
        self._mode_toggle_next = "override" if cmd == "default" else "default"
        return cmd

    @property
    def next_mode_command(self) -> str:
        return self._mode_toggle_next

    def request_mission_path(self, total_time: float = 120.0, dt: float = 0.5) -> None:
        node = self._node()
        if node:
            node.request_mission_path(total_time, dt)

    def cancel_mission_path_request(self) -> None:
        """Drop any pending/in-flight /path_request. Silent when ROS is down —
        this is idle-path cleanup and must never complain during shutdown."""
        node = self._ros.node
        if node is not None:
            node.cancel_mission_path_request()

    def arm_sim_gps(self, model) -> None:
        """Point the bridge's simulated-GPS timer at a SimGpsModel."""
        node = self._node()
        if node:
            node.set_sim_gps(model)

    def disarm_sim_gps(self) -> None:
        """Stop the simulated GPS feed. Silent when ROS is down — this is
        idle-path cleanup and must never complain during shutdown."""
        node = self._ros.node
        if node is not None:
            node.set_sim_gps(None)

    def send_sea_state(self, payload: str) -> bool:
        """Forward a sea-state JSON command to the simulator (sim runs)."""
        node = self._ros.node
        if node is None:
            return False
        node.publish_sea_state_command(payload)
        return True

    def send_replay_command(self, cmd: str, rate: float | None = None) -> bool:
        """Pause / resume / re-rate the Gazebo replay of a recorded run."""
        from mcs.core.replay import command_json
        node = self._ros.node
        if node is None:
            return False
        node.publish_replay_command(command_json(cmd, rate))
        return True

    # ---------------------------------------------------------- run sessions
    def send_run_command(self, payload: dict) -> bool:
        """Publish one run-session command on /blueboat/run_command."""
        node = self._node()
        if node is None:
            return False
        try:
            node.publish_run_command(payload)
        except Exception as exc:  # noqa: BLE001 - surfaced to the operator
            _LOG.error("run_command publish raised: %s", exc)
            self._bus.ros_log.emit(f"Run command not sent: {exc}")
            return False
        return True

    def run_command_subscriber_count(self) -> int:
        """Matched master_control subscriptions; -1 when unknown."""
        node = self._ros.node
        if node is None:
            return -1
        try:
            return int(node.run_command_subscriber_count())
        except Exception:  # noqa: BLE001 - graph query is diagnostic only
            return -1

    # ---------------------------------------------------------- link guardian
    def _on_guardian_status(self, t: float, payload: dict) -> None:
        from mcs.core.guardian import GuardianReadout
        r = GuardianReadout.from_json(payload, received_mono=t)
        if r is not None:
            self._guardian = r

    def _on_mavros_state(self, _t: float, _connected: bool, armed: bool, mode: str) -> None:
        self._fcu_armed = armed
        self._fcu_mode = mode

    def send_guardian_command(self, cmd: str, **extra) -> int | None:
        """One command to the guardian companion; returns its seq (None = not sent)."""
        from mcs.core.guardian import command_json
        node = self._node()
        if node is None:
            return None
        self._guardian_seq += 1
        try:
            node.publish_guardian_command(command_json(cmd, self._guardian_seq, **extra))
        except Exception as exc:  # noqa: BLE001 - surfaced to the operator
            _LOG.error("guardian command publish raised: %s", exc)
            self._bus.ros_log.emit(f"Guardian command not sent: {exc}")
            return None
        return self._guardian_seq

    def rearm(self) -> None:
        """'rearm': robot_interface re-runs its arm-before-override sequence
        (normal mapping -> arm -> override; refused during a run or E-STOP)."""
        node = self._node()
        if node is not None:
            node.publish_input_str("rearm")

    # (2026-12-02) The weak-link return (core/link.py) holds the thrusters at neutral
    # while the guardian drives the boat home: in GUIDED, RC throttle would nudge the
    # autopilot's speed. 'disable' closes robot_interface's motor gate (1500/1500 in
    # override, no disarm, no latch); 'enable' re-opens it - and clears an E-STOP
    # latch, so it is refused while one is latched or in a session launched without
    # motors (it would turn them on).
    def link_motors_off(self) -> bool:
        node = self._node()
        if node is None:
            return False
        _LOG.warning("Weak-link return: publishing 'disable' (motor gate closed)")
        node.publish_input_str("disable")
        return True

    def link_motors_on(self, motors_enabled: bool) -> tuple[bool, str]:
        if self._estop_latched:
            return False, "E-STOP latched: Release E-STOP re-opens the motors"
        if not motors_enabled:
            return False, "the session was launched without motors"
        node = self._node()
        if node is None:
            return False, "ROS layer not running"
        _LOG.warning("Weak-link return over: publishing 'enable' (motor gate open)")
        node.publish_input_str("enable")
        return True, ""

    def guardian_off_and_disarm(self, done: Callable[[bool, str], None]) -> None:
        """Turn Off Connection / exit, "turn the guardian off first".

        Sends ``off`` and waits for the companion to report the autopilot's
        confirmation (its ack, or ``guardian_on`` False), then publishes
        ``disarm`` and waits for ``/mavros/state`` to show it. ``done(ok,
        detail)`` is called once: ``ok`` False means the guardian may still be
        ON and the caller must not terminate. A disarm that is not confirmed
        does not fail the step - with the guardian OFF the boat stays put.
        """
        if self._goff_done is not None:
            done(False, "already turning the guardian off")
            return
        seq = self.send_guardian_command("off")
        if seq is None:
            done(False, "the guardian companion could not be reached")
            return
        self._goff_done = done
        self._goff_phase = "off"
        self._goff_seq = seq
        self._goff_deadline = time.monotonic() + self._cfg.guardian.off_confirm_timeout_s
        self._goff_timer.start()

    def _poll_guardian_off(self) -> None:
        now = time.monotonic()
        if self._goff_phase == "off":
            r = self._guardian
            ack = r.ack if r is not None else None
            if ack and ack.get("seq") == self._goff_seq:
                if not ack.get("ok"):
                    self._goff_finish(False, f"the autopilot refused: {ack.get('detail', '?')}")
                    return
                self._goff_phase = "disarm"
            elif now > self._goff_deadline:
                self._goff_finish(False, "no confirmation that the guardian is OFF")
                return
            else:
                return
            # Guardian confirmed OFF: disarm (skipped when already disarmed).
            if not self._fcu_armed:
                self._goff_finish(True, "guardian OFF, autopilot disarmed")
                return
            node = self._node()
            if node is not None:
                node.publish_input_str("disarm")
            self._goff_deadline = now + self._cfg.guardian.disarm_confirm_timeout_s
            return
        if self._goff_phase == "disarm":
            if not self._fcu_armed:
                self._goff_finish(True, "guardian OFF, autopilot disarmed")
            elif now > self._goff_deadline:
                self._goff_finish(True, "guardian OFF (disarm not confirmed)")

    def _goff_finish(self, ok: bool, detail: str) -> None:
        self._goff_timer.stop()
        done, self._goff_done = self._goff_done, None
        self._goff_phase = ""
        _LOG.info("guardian off-and-disarm: %s (%s)", "ok" if ok else "FAILED", detail)
        self._bus.ros_log.emit(f"Link guardian: {detail}.")
        # Guardian OFF: nothing will bring the boat home, so the shutdown that
        # follows leaves it in MANUAL for BlueOS / QGC (step 4b).
        self._restore_manual = ok
        if done is not None:
            done(ok, detail)

    def publish_arrow_thrust(self, right: float, left: float) -> None:
        """Arrow-key stream tick: [right, left] N (silent when ROS is down)."""
        node = self._ros.node
        if node is not None:
            node.publish_arrow_thrust([right, left])

    def release_arrows(self) -> None:
        """Release arrow control in master_control (an empty array)."""
        node = self._ros.node
        if node is not None:
            node.publish_arrow_thrust([])

    def set_before_terminate(self, hook: Callable[[], None] | None) -> None:
        """Run-session hook called by the terminating paths before 'default'."""
        self._before_terminate = hook

    def set_simulation_mode(self, simulation: bool) -> None:
        """Adapt the safe-shutdown sequence to the running graph.

        ``Sim_launch.py`` starts neither ``robot_interface`` nor ``param_set``:
        nothing subscribes to ``/blueboat/input_str`` and no ``param_mode``
        echo can ever arrive. In that mode the sequence still publishes the
        command (harmless, and correct should a hybrid graph ever exist) but
        skips the acknowledgement wait — waiting the full timeout for an echo
        that structurally cannot come would only delay the operator without
        adding any safety, since there is no physical robot to protect.
        """
        self._simulation = simulation

    # ----------------------------------------------------------- emergency
    def emergency_stop(self) -> None:
        """E-STOP button: cut the motors and nothing else.

        Publishes ``stop``. Does NOT change the parameter mode and does NOT
        terminate the launch — both are separate operator actions. Safe to
        press repeatedly and safe to press while a 'default' sequence is in
        flight; it shares no state with it.
        """
        _LOG.warning("EMERGENCY STOP triggered")
        node = self._node()
        if node is None:
            self._bus.ros_log.emit("E-STOP: ROS layer unavailable — nothing published.")
            return
        try:
            node.publish_input_str("stop")
        except Exception as exc:  # noqa: BLE001
            _LOG.error("publish('stop') raised: %s", exc)
            self._bus.ros_log.emit(f"E-STOP: publish failed ({exc}).")
            return

        if self._simulation:
            # Sim_launch.py starts neither robot_interface nor param_set, and
            # simulation_interface latches controller_ready True forever, so no
            # acknowledgement can structurally arrive.
            self._bus.estop_state_changed.emit("estop-sim")
            return

        self._estop_pending = True
        self._estop_latched = True
        self._bus.estop_state_changed.emit("estop")
        self._estop_timer.start(int(self._cfg.estop_confirm_timeout_s * 1000))

    def stop_override(self) -> None:
        """E-STOP + Stop Override: cut the motors, THEN hand the mapping back.

        The order is the point. ``stop`` first, so thrust is already zero and
        the gate latched before the servo functions leave RC passthrough; only
        then ``default``, through the full confirmation sequence. Still does not
        terminate anything — that is Stop Mission.
        """
        _LOG.warning("E-STOP + Stop Override triggered")
        self.emergency_stop()
        self.safe_shutdown(terminate_nodes=False, reason="Stop Override")

    @property
    def estop_latched(self) -> bool:
        """True from a published 'stop' until 'enable' is published."""
        return self._estop_latched

    def release_estop(self) -> None:
        """Release E-STOP: publish 'enable', the only token that clears
        robot_interface's latch. It ALSO turns the motor gate back on
        (release_estop -> set_motors(True)), so the GUI only offers it in a
        session launched with motors enabled. It does not touch the parameter
        mode: after E-STOP + Stop Override the boat is in 'default' and the
        operator publishes 'override' again with the mode button."""
        node = self._node()
        if node is None:
            return
        _LOG.warning("Release E-STOP: publishing 'enable'")
        node.publish_input_str("enable")
        self._estop_latched = False
        self._estop_pending = False
        self._estop_timer.stop()
        self._bus.estop_state_changed.emit("estop-released")

    def _on_controller_ready(self, _t: float, ready: bool) -> None:
        """robot_interface withdraws readiness the instant it latches the stop."""
        if self._estop_pending and not ready:
            self._estop_timer.stop()
            self._estop_pending = False
            _LOG.info("E-STOP confirmed by controller_ready=False")
            self._bus.estop_state_changed.emit("estop-confirmed")

    def _on_estop_timeout(self) -> None:
        if not self._estop_pending:
            return
        self._estop_pending = False
        self._bus.estop_state_changed.emit("estop-timeout")
        self._bus.ros_log.emit(
            "E-STOP: 'stop' was published on a reliable writer but no "
            "controller_ready=False came back. Check that robot_interface is "
            "running and current; use Stop Mission if the boat is still moving.")

    # ------------------------------------------------------- shutdown paths

    def safe_stop_mission(self) -> None:
        """Stop Mission / Turn Off Connection: guarantee 'default' before
        graceful teardown (an active run is stopped first, in a session)."""
        _LOG.info("Stop Mission requested — running safe-shutdown sequence")
        self._stop_active_run()
        self.safe_shutdown(terminate_nodes=True, reason="Stop Mission")

    def safe_app_exit(self) -> None:
        """Application Exit with a mission running: same guarantee."""
        _LOG.info("Application exit requested — running safe-shutdown sequence")
        self._stop_active_run()
        self.safe_shutdown(terminate_nodes=True, reason="Application Exit")

    def _stop_active_run(self) -> None:
        hook = self._before_terminate
        if hook is None:
            return
        try:
            hook()
        except Exception as exc:  # noqa: BLE001 - never blocks the shutdown
            _LOG.error("stopping the active run before shutdown failed: %s", exc)

    # ------------------------------------------------------------- sequence
    def safe_shutdown(self, terminate_nodes: bool, reason: str) -> None:
        """Publish → verify → confirm → (only then) terminate. See module doc."""
        if self._phase is not _Phase.IDLE:
            # A stronger request supersedes a weaker one in flight: pressing
            # Stop Mission while a Stop Override sequence is confirming must
            # still terminate. The publish already happened and the ordering
            # guarantee is unaffected — only the post-confirmation action is
            # upgraded, never downgraded.
            if terminate_nodes and not self._terminate_after:
                self._terminate_after = True
                _LOG.info("%s during %s — upgraded to terminate on confirmation",
                          reason, self._phase)
                self._bus.ros_log.emit(
                    f"{reason}: a shutdown sequence is already confirming; it "
                    "will terminate the launch when it completes.")
            else:
                _LOG.info("safe_shutdown re-entered during %s — ignored", self._phase)
                self._bus.ros_log.emit(
                    f"{reason}: a shutdown sequence is already in progress.")
            return
        node = self._ros.node
        if node is None:
            # Degraded mode: nothing can be published, but no control-stack
            # node is reachable either. Tear the launch down if asked and finish.
            self._bus.ros_log.emit(
                f"{reason}: ROS layer unavailable — skipping publish, "
                "stopping launch process only.")
            if terminate_nodes:
                self._launcher.stop()
            self._bus.shutdown_sequence_finished.emit()
            return

        self._terminate_after = terminate_nodes
        self._republished = False
        self._reason = reason
        self._phase = _Phase.WAIT_CONFIRM
        # Snapshot BEFORE publishing: the echo that confirms this command must
        # be a transition into 'default', not param_set's 1 Hz heartbeat.
        self._mode_before = self._last_param_mode
        # Keep the Default/Override toggle truthful. Set before the state emit,
        # because the toolbar refreshes that button's label on this very signal
        # and would otherwise read the stale value for up to a full timeout.
        self._mode_toggle_next = "override"
        self._bus.estop_state_changed.emit("publishing")

        # (1) Graph verification: matched reliable subscription = delivery
        #     precondition satisfied (DDS will deliver/retransmit).
        try:
            matched = node.input_str_subscriber_count()
        except Exception as exc:  # noqa: BLE001 - graph query never fatal here
            matched = -1
            _LOG.warning("Graph query failed: %s", exc)
        if matched == 0 and not self._simulation:
            self._bus.ros_log.emit(
                f"{reason}: WARNING — no subscriber matched on "
                f"{self._cfg.topics.input_str}; publishing anyway and holding "
                "the writer alive for late discovery.")
        elif matched == 0:
            _LOG.info("%s: no input_str subscriber (expected in simulation)", reason)
        elif matched < 0:
            # The graph query itself failed; -1 is a sentinel, not a count.
            _LOG.warning("%s: subscriber count unavailable — publishing anyway", reason)
        else:
            _LOG.info("%s: %s matched subscriber(s) on input_str", reason, matched)

        # (2) Publication — synchronous into the reliable DDS writer.
        try:
            node.publish_input_str("default")
        except Exception as exc:  # noqa: BLE001
            _LOG.error("publish('default') raised: %s — retrying once", exc)
            QTimer.singleShot(100, lambda: self._safe_republish())

        if self._simulation:
            # Simulation graph: no robot_interface/param_set → no subscriber,
            # no echo. Skip straight to the flush-then-terminate step; the
            # ordering guarantee (publish before any kill) is preserved.
            self._phase = _Phase.FLUSHING
            self._bus.estop_state_changed.emit("sim")
            _LOG.info("%s: simulation graph — ack skipped, flushing", reason)
            QTimer.singleShot(
                int(self._cfg.estop_flush_delay_s * 1000), self._finish)
            return

        # (3a) The boat was already in 'default' when the operator asked. The
        #      state being demanded holds; say so as its own confirmation level
        #      rather than waiting for a transition that will never come (and
        #      rather than letting the heartbeat impersonate an echo).
        if self._mode_before == "default":
            self._phase = _Phase.FLUSHING
            self._bus.estop_state_changed.emit("already-default")
            _LOG.info("%s: boat already in 'default' — no transition to wait for",
                      reason)
            QTimer.singleShot(
                int(self._cfg.estop_flush_delay_s * 1000), self._after_default)
            return

        # (3) Wait for the end-to-end param_mode echo; republish once at T/2.
        self._start_confirm_wait()

    def _start_confirm_wait(self) -> None:
        timeout_ms = int(self._cfg.shutdown_confirm_timeout_s * 1000)
        self._confirm_timer.start(timeout_ms)
        self._retry_timer.start(timeout_ms // 2)

    def _safe_republish(self) -> None:
        node = self._ros.node
        if node is not None and self._phase is _Phase.WAIT_CONFIRM:
            try:
                node.publish_input_str("default")
            except Exception as exc:  # noqa: BLE001
                _LOG.error("republish('default') raised: %s", exc)

    def _on_retry(self) -> None:
        if self._phase is _Phase.WAIT_CONFIRM and not self._republished:
            self._republished = True
            _LOG.info("No param_mode echo yet — republishing 'default' once")
            self._safe_republish()

    def _on_param_mode(self, _t: float, mode: str) -> None:
        self._last_param_mode = mode
        # A late echo still confirms while the operator is being asked.
        if (self._phase in (_Phase.WAIT_CONFIRM, _Phase.WAIT_OPERATOR)
                and mode == "default" and self._mode_before != "default"):
            # (3) succeeded: full-chain, acted-upon confirmation.
            self._confirm_timer.stop()
            self._retry_timer.stop()
            _LOG.info("safe-shutdown: 'default' confirmed by param_mode echo")
            self._bus.estop_state_changed.emit("confirmed")
            self._after_default()

    def _on_confirm_timeout(self) -> None:
        if self._phase is not _Phase.WAIT_CONFIRM:
            return
        if self._terminate_after:
            # Terminating now would very likely kill param_set mid-sequence,
            # leaving SERVO1/3 on passthrough and the GCS sysid on mavros: the
            # boat then answers no other ground station. Ask instead.
            self._phase = _Phase.WAIT_OPERATOR
            self._bus.estop_state_changed.emit("unconfirmed")
            self._bus.ros_log.emit(
                f"{self._reason}: 'default' not confirmed by the boat after "
                f"{self._cfg.shutdown_confirm_timeout_s:.0f} s — nothing terminated.")
            self._bus.shutdown_unconfirmed.emit(self._reason)
            return
        self._flush_unconfirmed()

    def _flush_unconfirmed(self) -> None:
        # (4) Fallback: no application echo. The command was handed to a
        # reliable writer with (normally) a matched subscription; keep the
        # writer alive for the flush delay so DDS can complete delivery,
        # then — and only then — allow termination.
        self._phase = _Phase.FLUSHING
        self._bus.estop_state_changed.emit("timeout")
        self._bus.ros_log.emit(
            "safe-shutdown: no param_mode echo — 'default' was published on a "
            "reliable writer; flushing before any node termination.")
        QTimer.singleShot(int(self._cfg.estop_flush_delay_s * 1000), self._finish)

    def shutdown_retry(self) -> None:
        """Operator: "Wait again" — republish 'default' and wait once more."""
        if self._phase is not _Phase.WAIT_OPERATOR:
            return
        _LOG.info("safe-shutdown: operator waits again for 'default'")
        self._phase = _Phase.WAIT_CONFIRM
        self._republished = False
        self._bus.estop_state_changed.emit("publishing")
        self._safe_republish()
        self._start_confirm_wait()

    def shutdown_force(self) -> None:
        """Operator: "Terminate anyway" — the step-4 flush, then terminate."""
        if self._phase is not _Phase.WAIT_OPERATOR:
            return
        _LOG.warning("safe-shutdown: operator terminates without a 'default' echo")
        self._flush_unconfirmed()

    def _after_default(self) -> None:
        """'default' holds: return the autopilot to MANUAL first when the
        guardian was turned OFF for this turn-off (step 4b), then finish."""
        if not (self._terminate_after and self._restore_manual
                and not self._simulation and self._fcu_mode != "MANUAL"):
            self._finish()
            return
        node = self._ros.node
        if node is None:
            self._finish()
            return
        try:
            node.publish_input_str("manual")
        except Exception as exc:  # noqa: BLE001 - never blocks the shutdown
            _LOG.error("publish('manual') raised: %s", exc)
            self._finish()
            return
        _LOG.info("safe-shutdown: guardian OFF — 'manual' published (mode %s)",
                  self._fcu_mode or "unknown")
        self._phase = _Phase.WAIT_MANUAL
        self._bus.estop_state_changed.emit("manual")
        self._manual_deadline = (time.monotonic()
                                 + self._cfg.guardian.manual_confirm_timeout_s)
        self._manual_timer.start()

    def _poll_manual(self) -> None:
        if self._phase is not _Phase.WAIT_MANUAL:
            self._manual_timer.stop()
            return
        if self._fcu_mode == "MANUAL":
            _LOG.info("safe-shutdown: autopilot in MANUAL")
        elif time.monotonic() > self._manual_deadline:
            self._bus.ros_log.emit(
                f"safe-shutdown: the autopilot did not report MANUAL (still "
                f"'{self._fcu_mode or '?'}') — set it from BlueOS / QGC.")
        else:
            return
        self._manual_timer.stop()
        self._phase = _Phase.FLUSHING
        QTimer.singleShot(int(self._cfg.estop_flush_delay_s * 1000), self._finish)

    def _finish(self) -> None:
        """(5) Termination — structurally reachable only after 3 or 4."""
        self._phase = _Phase.IDLE
        terminate = self._terminate_after
        self._terminate_after = False
        if terminate:
            self._restore_manual = False
            self._launcher.stop()
        # Return the toolbar's status label to blank. Without this the last
        # phase text ("no echo — check chain") stuck for the rest of the
        # session, long after the condition it described was over.
        self._bus.estop_state_changed.emit("idle")
        self._bus.shutdown_sequence_finished.emit()
