"""Typed application configuration.

Every ROS topic name, monitoring threshold, controller-approximation gain and
visual parameter used anywhere in the application is defined here and can be
overridden from a JSON file (``~/.config/blueboat_mcs/config.json`` by default,
or a path given on the command line).

Nothing else in the code base hard-codes a topic name.
"""

from __future__ import annotations

import dataclasses
import json
import logging
import os
import stat
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from mcs.core import pinger_filter as pf

_LOG = logging.getLogger(__name__)

DEFAULT_CONFIG_DIR = Path.home() / ".config" / "blueboat_mcs"
DEFAULT_CONFIG_FILE = DEFAULT_CONFIG_DIR / "config.json"


@dataclass
class TopicsConfig:
    """Names of every ROS2 topic / service the station talks to."""

    # --- Subscriptions (data produced by the existing stack) ---
    odom: str = "/blueboat/odom"
    gps: str = "/mavros/global_position/global"
    compass_hdg: str = "/mavros/global_position/compass_hdg"
    mavros_state: str = "/mavros/state"
    battery: str = "/mavros/battery"
    pinger_body: str = "/blueboat/pinger_coordinates"
    uw_gps_raw: str = "/uw_gps_data"
    # The pinger pipeline (2026-11-24, BlueBoat-Control pinger_estimator):
    # the legacy algorithm's body vector (always published, the LEGACY map
    # layer), the filter's estimate (String JSON blueboat_pinger_estimate/1,
    # WORLD frame, per fix + ~1 Hz heartbeat), every processed fix with the
    # filter's decision (String JSON blueboat_pinger_fix/1, reliable depth 50)
    # and the applied parameter set (String JSON, latched TRANSIENT_LOCAL
    # depth 1, echoing the configure seq it answers).
    pinger_legacy_body: str = "/blueboat/pinger/legacy_body"
    pinger_estimate: str = "/blueboat/pinger/estimate"
    pinger_fix: str = "/blueboat/pinger/fix"
    pinger_filter_config: str = "/blueboat/pinger/filter_config"
    monitoring: str = "/monitoring_data"
    thruster_input: str = "/thruster_input"
    controller_ready: str = "/blueboat/controller_ready"
    param_mode: str = "/blueboat/param_mode"
    # Run sessions (real-robot launches only): master_control's run state
    # (String JSON, heartbeated 1 Hz) and robot_interface's per-run log state.
    run_state: str = "/blueboat/run_state"
    run_log: str = "/blueboat/run_log"
    # Link guardian (real-robot sessions): the report of its laptop
    # companion guardian.py watch (String JSON, 1 Hz).
    guardian_status: str = "/link_guardian/status"

    # --- Simulation only (BlueBoat-SSS-Sim sea_state_node): the live sea
    # state (String JSON, latched, 2 Hz) and the command that changes it.
    sea_state: str = "/sim/sea_state"
    # --- Bag replay only (blueboat_control bag_replay): the replay's
    # state (String JSON, latched, 2 Hz) and its pause / rate command.
    replay_state: str = "/replay/state"
    # --- Simulation only: Gazebo's sim clock (rosgraph_msgs/Clock), the
    # station clock's pace in every simulation launch (core/clock.py).
    clock: str = "/clock"

    # --- Publications (commands consumed by the existing stack) ---
    input_str: str = "/blueboat/input_str"
    manual_target: str = "/blueboat/manual_target"
    sea_state_command: str = "/sim/sea_state/command"
    replay_command: str = "/replay/command"
    # Run-session commands to master_control (String JSON: configure / start /
    # stop) and the arrow-key thrust stream ([right, left] N, [] = release).
    run_command: str = "/blueboat/run_command"
    arrow_thrust: str = "/blueboat/arrow_thrust"
    # Link guardian commands to guardian.py watch (String JSON:
    # {cmd: on|off|check|setup|reclaim, seq}).
    guardian_command: str = "/link_guardian/command"

    # --- Services ---
    path_request: str = "/path_request"


@dataclass
class DiagnosticsConfig:
    """Health thresholds for the topic monitor.

    A topic is *OK* (green) while its message age is below ``warn_age_s``,
    *WARN* (orange) below ``stale_age_s`` and *STALE* (red) beyond that.
    ``expected_hz`` is informative only (shown next to the measured rate).
    """

    warn_age_s: dict[str, float] = field(default_factory=lambda: {
        "/blueboat/odom": 0.5,
        "/mavros/state": 2.0,
        "/mavros/global_position/global": 2.0,
        "/mavros/global_position/compass_hdg": 2.0,
        "/mavros/battery": 5.0,
        "/blueboat/pinger_coordinates": 1.0,
        "/uw_gps_data": 3.0,
        "/blueboat/pinger/legacy_body": 1.0,
        # The estimate is re-published at the filter's heartbeat_hz (1 Hz by
        # default) between fixes: older than 3 s = the estimator is not
        # answering (the PINGER panel says so too).
        "/blueboat/pinger/estimate": 3.0,
        "/blueboat/pinger/fix": 3.0,
        # Latched, published once per change: a large age is normal.
        "/blueboat/pinger/filter_config": 1.0e6,
        "/monitoring_data": 0.5,
        "/thruster_input": 0.5,
        "/blueboat/controller_ready": 30.0,
        "/blueboat/param_mode": 60.0,
        "/sim/sea_state": 3.0,
        "/blueboat/run_state": 3.0,
        "/blueboat/run_log": 3.0,
        "/link_guardian/status": 3.0,
    })
    stale_age_multiplier: float = 4.0
    expected_hz: dict[str, float] = field(default_factory=lambda: {
        "/blueboat/odom": 20.0,
        "/mavros/state": 1.0,
        "/mavros/global_position/global": 5.0,
        "/mavros/global_position/compass_hdg": 5.0,
        "/mavros/battery": 1.0,
        "/blueboat/pinger_coordinates": 20.0,
        "/uw_gps_data": 2.0,
        "/blueboat/pinger/legacy_body": 20.0,
        "/blueboat/pinger/estimate": 1.0,
        "/blueboat/pinger/fix": 2.0,
        "/monitoring_data": 20.0,
        "/thruster_input": 20.0,
        "/sim/sea_state": 2.0,
        "/blueboat/run_state": 1.0,
        "/blueboat/run_log": 1.0,
        "/link_guardian/status": 1.0,
    })
    rate_window_s: float = 5.0
    update_period_s: float = 1.0


@dataclass
class LaunchConfig:
    """Defaults for the mission launch dialog and the launch subprocess."""

    package: str = "blueboat_control"
    launch_file: str = "BlueBoat_launch.py"
    # Gazebo simulation alternative (Sim_launch.py): declares
    # robot_file / trajectory / controller_type / data_dir / spawn_yaw and
    # always starts master_control + path_generation + path_publisher +
    # simulation_interface — no MAVROS, no robot_interface/param_set,
    # no pinger.
    sim_launch_file: str = "Sim_launch.py"
    # Personalized Gazebo worlds (BlueBoat-SSS-Sim, ~/worlds/<path>/<world>/):
    # full_mission_launch.py declares world_dir / with_control /
    # trajectory_file / controller_type (+ use_stock_world, quiet,
    # with_mavros_shim, sim_origin_*, acquisition args) and NO spawn_yaw.
    # Its mavros shim publishes the GPS fixes from the world's own anchor,
    # so the station's SimGps stays disarmed in this mode.
    sim_world_package: str = "blueboat_sss_sim"
    sim_world_launch_file: str = "full_mission_launch.py"
    # Gazebo replay of a recorded real-robot run (blueboat_control):
    # declares bag / world_dir / rate / heave / start_paused / gui. The boat
    # is moved kinematically from the bag; no controller, no sea state.
    replay_launch_file: str = "Replay_launch.py"
    worlds_root: str = str(Path.home() / "worlds")
    sim_robot_files: list[str] = field(default_factory=lambda: ["thrusters_ur"])
    sim_default_controller: str = "MPC"
    # Gazebo spawn heading, DEGREES ENU (0 = east), emitted as Sim_launch.py's
    # spawn_yaw:= (radians) for a simulated GPS-anchored mission. The boat
    # always spawns at world (0, 0); this is the only spawn degree of freedom
    # the station controls, and it is FIXED rather than random so two runs of
    # the same mission start identically. full_mission_launch.py declares no
    # spawn_yaw (world (0, 0), heading east). To start from another heading
    # for one run, pass spawn_yaw:=<radians> in Extra args — it is appended
    # after this one and ros2 launch takes the last occurrence.
    sim_spawn_yaw_deg: float = 0.0
    # Controller choices. Every launch needs a controller (manual target and
    # arrow keys go through master_control), so the dialogs never offer the
    # empty entry; it stays only so an old config.json naming it still loads.
    controllers: list[str] = field(default_factory=lambda: ["", "PID", "LoS", "MPC"])
    trajectories: list[str] = field(default_factory=lambda: [
        "station_keeping", "circle", "straight_line", "sin",
        "fsin", "square", "kin_square", "seabed_scanning",
    ])
    sigint_timeout_s: float = 8.0
    sigterm_timeout_s: float = 4.0
    # Mission-path preview: the station requests the whole path from the
    # path_generation SERVICE (/path_request) — never via path_publisher —
    # over this horizon. For from_yaml trajectories the YAML's own
    # duration_s overrides it automatically.
    path_preview_total_time_s: float = 120.0
    path_preview_dt_s: float = 0.5
    # An in-flight /path_request with no reply after this long is dropped
    # (path_generation died mid-call, e.g. Stop/E-STOP while requesting) —
    # without the deadline the stuck future would block every later request
    # for the rest of the app session. A dropped or failed request is
    # re-armed up to max_retries times, spaced by retry_delay.
    path_request_timeout_s: float = 10.0
    path_request_max_retries: int = 3
    path_request_retry_delay_s: float = 2.0
    # Run sessions. The ONE trajectory file path_generation watches in a
    # real-robot session (trajectory:=from_yaml:<this>): the station writes
    # each run's path here -- GPS-deployed, or placed at the boat when the run
    # starts. A hidden directory, so it never collides with a designer mission
    # name and the mission lists never show it.
    session_trajectory_file: str = str(
        DEFAULT_CONFIG_DIR / "trajectories" / ".session" / "run.yaml")


@dataclass
class RunConfig:
    """Run-session behaviour (real-robot launches)."""

    # master_control's /blueboat/run_state older than this = not connected
    # (it heartbeats at 1 Hz).
    state_fresh_s: float = 3.0
    # A configure / start / stop not acknowledged within this is reported.
    ack_timeout_s: float = 3.0
    # A started run whose position log robot_interface has not confirmed by
    # then is flagged in the RUN box (field data would be missing).
    log_confirm_timeout_s: float = 3.0


def _default_pinger_schema_checkout() -> str:
    # BlueBoat-Control beside this repository in the superproject
    # (<superproject>/BlueBoat-MCS/mcs/config/settings.py).
    return str(Path(__file__).resolve().parents[3] / "BlueBoat-Control"
               / "blueboat_control" / "config" / "pinger_filter.yaml")


@dataclass
class PingerConfig:
    """USBL pinger (2026-11-24): the filter's parameter schema, saved
    parameter sets and the dialogs' defaults.

    The schema is DATA published by BlueBoat-Control
    (``config/pinger_filter.yaml``, ``blueboat_pinger_filter/1``); the station
    reads it with PyYAML and imports nothing from Control (N9). Located in
    order: ``schema_file`` when set, the installed share of
    ``blueboat_control`` (ament index), then ``schema_checkout`` (the
    superproject's source tree)."""

    schema_file: str = ""
    schema_checkout: str = field(default_factory=_default_pinger_schema_checkout)
    # Save / load directory of the Advanced panel's parameter files (created
    # on demand); the launch writes a customised set here as last_launch.yaml
    # for pinger_filter_yaml:=.
    filter_dir: str = str(DEFAULT_CONFIG_DIR / "pinger_filter")
    default_preset: str = pf.DEFAULT_PRESET
    default_source: str = pf.SOURCE_FILTER


@dataclass
class ReplayConfig:
    """Gazebo replay of a recorded run ("From a ros2bag")."""

    # Where the launch dialog's folder picker opens: the run folders that
    # robot_interface files a bag into (Robot_data/<stem>/<..>-bag/).
    bag_root: str = str(Path.home() / "ros2_ws" / "data" / "Robot_data")
    rates: list[float] = field(default_factory=lambda: [0.25, 0.5, 1.0, 2.0, 4.0])
    default_rate: float = 1.0
    # /replay/state older than this = the replay node is not answering.
    state_fresh_s: float = 3.0
    # GPS points sampled from the bag to choose eligible worlds.
    world_track_points: int = 400


def _default_guardian_script() -> str:
    # The superproject's link_guardian/ sits beside this repository
    # (<superproject>/BlueBoat-MCS/mcs/config/settings.py).
    return str(Path(__file__).resolve().parents[3]
               / "link_guardian" / "laptop" / "guardian.py")


@dataclass
class GuardianConfig:
    """Link guardian: its laptop companion, started with every real-robot
    session (``launch_manager.guardian_command``)."""

    enabled: bool = True
    # guardian.py of the superproject's link_guardian/ (absent in a standalone
    # clone of this repository: the GUARDIAN box then says so).
    script: str = field(default_factory=_default_guardian_script)
    # Turn Off Connection / exit, "turn the guardian off first": how long to
    # wait for the autopilot to confirm LGRD_ON = 0, then for the disarm.
    off_confirm_timeout_s: float = 6.0
    disarm_confirm_timeout_s: float = 4.0
    # After 'default' is confirmed with the guardian OFF: how long to wait for
    # /mavros/state to report MANUAL (the 'manual' token) before terminating.
    manual_confirm_timeout_s: float = 4.0
    # (2026-12-02) The boat's own delays (the script's LGRD_NEUTRAL / LGRD_TIMEOUT), as
    # chosen on this laptop (the SIGNAL STRENGTH box's "?" window: Apply guardian
    # settings). The companion's Check compares with them and Apply settings writes them.
    neutral_s: float = 7.0
    timeout_s: float = 15.0


@dataclass
class BatteryConfig:
    """The left panel's Battery row (owner order, 2026-12-03): a charge estimated from
    the pack voltage, never the autopilot's percentage (``mcs/core/battery.py`` says why).

    The estimate is taken from the highest pack voltage of the last ``peak_window_s``
    seconds (thrust sag) through a typical Li-ion curve, not one measured on the boat's
    pack: tune the levels in ``config.json`` (``"battery": {...}``)."""

    cells: int = 4                        # the BlueBoat's 14.8 V Li-ion pack is 4S
    low_pct: float = 30.0                 # amber: plan the return (about 14.9 V on 4S)
    critical_pct: float = 15.0            # red "RETURN": come back now (about 14.4 V on 4S)
    peak_window_s: float = 30.0           # thrust sag: judge on the recent peak
    # The row's ±: this voltage error per cell pushed through the curve (±10 % mid-range).
    cell_v_uncertainty: float = 0.05
    stale_s: float = 15.0                 # older than this: greyed, not trusted


@dataclass
class LinkConfig:
    """Weak-link alarm and return (owner order, 2026-12-02), real-robot sessions only.

    The guardian companion (``guardian.py watch``) reads the boat's WiFi signal from the
    Base Station's router (MikroTik, RouterOS API) and reports it raw in
    ``/link_guardian/status`` ("link"); the station classifies it with the thresholds
    below (the owner's POC ``link_monitor.py`` rule of thumb, not yet checked on the boat:
    tune them here, in ``config.json`` ``"link": {...}``), draws the SIGNAL STRENGTH box,
    the red weak-link area of the map, alarms, and orders the weak-link return.

    ``router_password`` is never in the repository: put it in
    ``~/.config/blueboat_mcs/config.json`` (``"link": {"router_password": "..."}``). It
    reaches the companion in its environment, never on a command line. (``save()`` would
    write it back in plain text; nothing in the station calls it.)"""

    enabled: bool = True
    router_host: str = "192.168.2.3"      # Base Station WiFi router; "" = not polled
    router_port: int = 8728               # RouterOS API (plain)
    router_user: str = "admin"
    router_password: str = ""
    boat_mac: str = ""                    # the boat radio's MAC, if several stations
    poll_s: float = 1.0
    # Levels: GOOD >= good_dbm | FAIR >= fair_dbm | WEAK >= bad_dbm | BAD below.
    good_dbm: float = -65.0
    fair_dbm: float = -75.0
    bad_dbm: float = -82.0
    # The autopilot's heartbeat (/mavros/state, connected) older than this = silent:
    # low (the POC's "SILENT"); never a reason for a return (a full loss: the guardian's).
    hb_silent_s: float = 3.0
    # A router reading older than this (the companion's age_s) counts as no data.
    reading_fresh_s: float = 4.0
    # Weak-link return: this long continuously BAD (measured, the boat still heard) ->
    # the guardian brings the boat home; the link fine (heartbeat, not WEAK) this long
    # -> warning + Take back control offered (2026-12-02: never handed back alone).
    auto_return: bool = True
    trigger_s: float = 5.0
    release_s: float = 5.0
    # rth_start re-sent at most this often while it has not been answered.
    retry_s: float = 2.0
    # After Take back control: wait this long for the script's hand-back (MANUAL)
    # before the banner asks to press it again.
    handback_timeout_s: float = 15.0
    # A new low-link episode alarms (banner + sound) after this long not low.
    alert_rearm_s: float = 30.0
    sound: bool = True
    # The weak-link area: square cells of this side (metres), worst level kept.
    area_cell_m: float = 3.0


@dataclass
class PerceptionConfig:
    """BlueBoat-Perception companion:
    ``ros2 launch <package> <launch_file> mode:=...`` started with every
    personalized-world Gazebo run (the launch dialog's Session row: normal
    session or dataset creation) and every real-robot launch (normal),
    never for the empty world (no sonar) or a bag replay
    (``launch_manager.perception_command``)."""

    enabled: bool = True
    package: str = "blueboat_perception"
    launch_file: str = "perception_launch.py"


@dataclass
class SimSpeedConfig:
    """Simulated sonar model and the ray-cast slow-down (owner, 2026-11-07).

    The ray-cast sonar renders a ping in far more than its 50 ms period, so a
    ray-cast run is slowed down as a whole: Gazebo's real-time factor
    ``rtf`` (``full_mission_launch.py real_time_factor:=``), every node on
    the one sim clock, so it pings at 20 Hz in sim time and records exactly
    what a real-speed run does. The station's displays follow the sim clock
    in every simulation launch (``core/clock.StationClock``)."""

    rtf_min: float = 0.010
    # Owner order 2026-11-10: up to x4. With the ray-cast's hold (the sonar
    # pauses Gazebo while a slow ping renders), above x1 only the time between
    # pings runs faster than real time; the control stack must keep up.
    rtf_max: float = 4.000
    rtf_step: float = 0.005
    rtf_default: float = 0.100
    # /clock silent this long (wall s): the station clock falls back to the
    # wall pace and the SIM badge says "sim clock stopped".
    clock_stall_s: float = 3.0
    # The badge turns amber when the measured factor is this far (relative)
    # from the requested one.
    rtf_warn_rel: float = 0.20
    # Extra folders searched first for ray-cast variant profiles (owner,
    # 2026-11-09; mcs/core/sonar_variants.py); the simulator's installed
    # config/ and the superproject checkout are always searched after them.
    variant_dirs: list[str] = field(default_factory=list)
    # Owner order 2026-11-24: every remaining run uses the production profile
    # raycast_harbour_fast_sonar.yaml. Variant profile file names left out of
    # the Sonar model menu (the harbour-fast bracket ends; a bracket run still
    # passes sonar_config:=<file> in Extra args), and the variant a fresh
    # dialog preselects ("" = Geometric, the pre-2026-11-24 default; a
    # remembered last launch still wins).
    hidden_variants: list[str] = field(default_factory=lambda: [
        "raycast_harbour_fast_flash_narrow_sonar.yaml",
        "raycast_harbour_fast_flash_wide_sonar.yaml",
        "raycast_harbour_fast_shell_opaque_sonar.yaml",
        "raycast_harbour_fast_corner_low_sonar.yaml",
        "raycast_harbour_fast_corner_high_sonar.yaml",
    ])
    default_variant: str = "raycast_harbour_fast_sonar.yaml"


@dataclass
class ArrowConfig:
    """Arrow-key thrust control (the floating box at the map's bottom-right)."""

    max_power_n: float = 20.0       # slider range 0..max (master_control's
                                    # thrust_limit saturates above 20 N anyway)
    default_power_n: float = 10.0
    turn_n: float = 5.0             # default Rotation: +/- added per side by
                                    # Left / Right (the name predates the slider)
    min_turn_n: float = 3.0         # Rotation slider range
    max_turn_n: float = 15.0
    publish_hz: float = 20.0        # stream rate; master_control's dead-man
                                    # (arrow_timeout, 0.5 s) zeroes a gap


@dataclass
class SeaConfig:
    """Sea state (current + waves) for simulated missions.

    The physics and the preset table live in BlueBoat-SSS-Sim
    (``sea_state_node``, ``config/sea_states.yaml``); the station reads the
    installed table (``presets_file`` "" = auto-locate through
    ``$AMENT_PREFIX_PATH`` / ``~/ros2_ws/install``) and passes the choice as
    ``sea_*`` launch arguments — to ``full_mission_launch.py`` directly in a
    personalized world, and through a companion
    ``ros2 launch blueboat_sss_sim sea_state_launch.py world_name:=ocean``
    process next to ``Sim_launch.py`` in the empty Gazebo world (that
    launch file declares no sea arguments). The companion runs for every
    empty-world launch, a null choice (no current, calm) included — with no
    sea argument then — because the simulator's catamaran hydrostatics carry
    the hull in every run.
    """

    presets_file: str = ""
    schedules_dir: str = str(Path.home() / ".config" / "blueboat_mcs" / "sea_states")
    default_current: str = "none"
    default_waves: str = "calm"
    companion_package: str = "blueboat_sss_sim"
    companion_launch_file: str = "sea_state_launch.py"
    stock_world_name: str = "ocean"
    ramp_s: float = 20.0          # live changes ramp over this many seconds
    # The simulator's sea situation files (CR-03-3): "" = auto-locate the
    # installed share/blueboat_sss_sim/config/sea_situations (then the
    # superproject checkout). Offered by the sea-state dialog.
    situations_dir: str = ""


@dataclass
class LosApproximation:
    """Parameters of the *display-only* LoS future-path approximation.

    These mirror the constants in ``master_control.solve_LoS`` and translate
    the thrust law into an approximate kinematic response.  They influence
    nothing but the dashed prediction line on the map.
    """

    k_v: float = 0.15               # same as master_control
    v_max: float = 1.2              # m/s, saturation of the boat response
    thrust_to_speed: float = 0.35   # m/s per Newton of common-mode thrust
    k_psi: float = 10.0             # same as master_control
    r_max: float = 0.8              # rad/s, saturation of the yaw response
    thrust_to_yaw_rate: float = 0.08  # rad/s per Newton of differential thrust
    sim_dt: float = 0.25            # s, integration step
    horizon_s: float = 120.0        # s, max simulated duration
    reached_distance_m: float = 1.0  # popup + prediction stop threshold


@dataclass
class MapConfig:
    """Map rendering configuration."""

    tile_url: str = (
        "https://server.arcgisonline.com/ArcGIS/rest/services/"
        "World_Imagery/MapServer/tile/{z}/{y}/{x}"
    )
    tile_cache_dir: str = str(DEFAULT_CONFIG_DIR / "tile_cache")
    tile_max_zoom: int = 19
    trajectory_max_points_drawn: int = 20_000  # decimation limit per repaint
    ui_refresh_hz: float = 10.0


@dataclass
class GeoConfig:
    """Online odom<->GPS georeferencing parameters (translation-only:
    /blueboat/odom is local ENU, so no rotation is estimated and no vehicle
    motion is needed — the anchor converges from the first few fixes)."""

    fit_window_s: float = 180.0     # use pairs from the last N seconds
    min_pairs: int = 5              # ~1 s of GPS before the anchor is trusted
    refit_period_s: float = 5.0     # throttle once the anchor is supported
    max_residual_m: float = 6.0     # above this the fit is flagged low-quality


@dataclass
class SimGpsConfig:
    """Simulated robot GPS for Gazebo runs of GPS-anchored missions.

    The bridge node synthesises NavSatFix messages from the sim odom (world
    metres -> lat/lon about the receiver origin, pure translation). The
    receiver origin — the boat's FIRST fix — is placed ``offset_north_m``
    north of the mission's first point, so the anchor/deferred-deploy
    pipeline runs exactly as on real water. Non-anchored sim runs simulate
    no GPS at all."""

    offset_north_m: float = 10.0   # first fix this far north of the path start
    noise_sigma_m: float = 0.4     # Gaussian noise per EN axis, metres
    rate_hz: float = 5.0           # matches the real MAVROS fix rate
    # Seed of that noise. FIXED, never None: the fix noise feeds the anchor
    # estimate, which is where the deployed path lands relative to the boat,
    # so an unseeded generator would make the same mission start a metre or
    # so away from one run to the next. Change it to draw a different (still
    # repeatable) realisation.
    noise_seed: int = 20260913


@dataclass
class DesignerConfig:
    """Survey Pattern Designer settings."""

    trajectories_dir: str = str(DEFAULT_CONFIG_DIR / "trajectories")
    grid_snap_m: float = 1.0          # Ctrl-drag / fixed-distance creation step
    waypoint_snap_px: float = 12.0    # snap-to-waypoint radius (screen px)
    sample_ds_m: float = 0.25         # spatial resolution of exported samples
    default_speed_mps: float = 0.5    # time-parameterization cruise speed
    preview_arrow_every_m: float = 8.0
    undo_depth: int = 100
    # "Does the mission start at the world origin, heading +x?" — the world
    # frame is local ENU (origin = launch point, +x = East), so an aligned
    # mission starts at the boat's launch position heading EAST. Shared by
    # the designer's Align to Start and by the launch dialog's badge, so the
    # two can never disagree about the same file. GPS-anchored missions are
    # geographically fixed and exempt.
    start_align_tol_m: float = 0.05
    start_align_tol_deg: float = 2.0


@dataclass
class AppConfig:
    """Root configuration object."""

    topics: TopicsConfig = field(default_factory=TopicsConfig)
    diagnostics: DiagnosticsConfig = field(default_factory=DiagnosticsConfig)
    launch: LaunchConfig = field(default_factory=LaunchConfig)
    los: LosApproximation = field(default_factory=LosApproximation)
    map: MapConfig = field(default_factory=MapConfig)
    geo: GeoConfig = field(default_factory=GeoConfig)
    sim_gps: SimGpsConfig = field(default_factory=SimGpsConfig)
    designer: DesignerConfig = field(default_factory=DesignerConfig)
    sea: SeaConfig = field(default_factory=SeaConfig)
    run: RunConfig = field(default_factory=RunConfig)
    arrows: ArrowConfig = field(default_factory=ArrowConfig)
    replay: ReplayConfig = field(default_factory=ReplayConfig)
    guardian: GuardianConfig = field(default_factory=GuardianConfig)
    link: LinkConfig = field(default_factory=LinkConfig)
    battery: BatteryConfig = field(default_factory=BatteryConfig)
    perception: PerceptionConfig = field(default_factory=PerceptionConfig)
    sim_speed: SimSpeedConfig = field(default_factory=SimSpeedConfig)
    pinger: PingerConfig = field(default_factory=PingerConfig)
    estop_confirm_timeout_s: float = 2.0
    estop_flush_delay_s: float = 0.3
    # Safe shutdown: how long to wait for param_set's 'default' echo. Its
    # sequence (pull, three writes, read-back over the WiFi link) routinely
    # outlasts the E-STOP's 2 s, and a launch torn down mid-sequence leaves
    # SERVO1/3 on passthrough and the GCS sysid on mavros. Above param_set's
    # own give-up bound (param_sequence_timeout_s, 20 s). A terminating
    # sequence still unconfirmed then asks the operator; nothing is killed
    # before they choose.
    shutdown_confirm_timeout_s: float = 25.0

    # ------------------------------------------------------------------ I/O
    @classmethod
    def load(cls, path: Path | None = None) -> AppConfig:
        """Load the configuration, merging a JSON override file if present."""
        cfg = cls()
        path = path or DEFAULT_CONFIG_FILE
        if path.exists():
            try:
                overrides = json.loads(path.read_text())
                _merge_dataclass(cfg, overrides)
                _LOG.info("Loaded configuration overrides from %s", path)
            except (json.JSONDecodeError, OSError) as exc:
                _LOG.warning("Could not read config %s: %s — using defaults", path, exc)
        # (2026-12-02) Where a settings window saves to (``save_section``); not a field,
        # so ``save()`` / ``asdict`` never see it. ``AppConfig()`` alone has none.
        cfg.source_path = path
        return cfg

    def save(self, path: Path | None = None) -> None:
        path = path or DEFAULT_CONFIG_FILE
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(dataclasses.asdict(self), indent=2))


def save_section(section: str, values: dict[str, Any], path: Path) -> None:
    """(2026-12-02) Write ``values`` into the ``section`` of the JSON override file at
    ``path`` and keep everything else in it (other sections, other keys of the section,
    the router password). A file that does not parse is never overwritten (raises
    ``ValueError``); the file keeps its permissions; written atomically."""
    data: dict[str, Any] = {}
    if path.exists():
        try:
            data = json.loads(path.read_text())
        except json.JSONDecodeError as exc:
            raise ValueError(f"{path} does not parse ({exc}); not overwritten") from exc
        if not isinstance(data, dict):
            raise ValueError(f"{path} is not a JSON object; not overwritten")
    sec = data.get(section)
    if not isinstance(sec, dict):
        sec = {}
    sec.update(values)
    data[section] = sec
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    if path.exists():
        os.chmod(tmp, stat.S_IMODE(path.stat().st_mode))
    os.replace(tmp, path)


def _merge_dataclass(obj: Any, overrides: dict[str, Any]) -> None:
    """Recursively apply a dict of overrides onto a dataclass instance."""
    for key, value in overrides.items():
        if not hasattr(obj, key):
            _LOG.warning("Unknown config key ignored: %s", key)
            continue
        current = getattr(obj, key)
        if dataclasses.is_dataclass(current) and isinstance(value, dict):
            _merge_dataclass(current, value)
        else:
            setattr(obj, key, value)
