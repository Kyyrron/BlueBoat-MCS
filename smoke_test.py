"""Offline smoke test: imports every module, instantiates the full window with
QT_QPA_PLATFORM=offscreen, feeds synthetic telemetry through the SignalBus and
exercises store/geo/predictor/designer logic plus the N1/N2/N4/N8 guarantees.

With a sourced ROS the window brings up a real bridge node, without rclpy it
degrades to GUI-only; the blocks that assert what was published substitute
their own node stub, so the result does not depend on which. Three blocks do
need the environment (see .claude/CLAUDE.md §7): the simulator's installed
sea_states.yaml, the ROS message packages bridge_node imports, and the
superproject's link_guardian/ beside this repository.
"""
import itertools
import math
import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtWidgets import QApplication

from mcs.config.settings import AppConfig
from mcs.core.geo import GeoReferencer
from mcs.core.los_predictor import predict_los_path
from mcs.core.series import TimeSeries

cfg = AppConfig()

# --- TimeSeries ---
ts = TimeSeries(dim=2)
for i in range(10000):
    ts.append(i * 0.1, (i, -i))
a, b = ts.window(10.0, 20.0)
assert len(a) == 101, len(a)
a, b = ts.decimated_window(0, 1000, 100)
assert len(a) <= 101
assert ts.last()[0] == 9999 * 0.1
print("TimeSeries ok")

# --- GeoReferencer: translation-only anchor, EN = world + t ---
# /blueboat/odom is local ENU (axes East/North, origin = launch point), so the
# only unknown between world and GPS is the translation t = EN(world origin).
# No motion is required: a stationary boat's fixes anchor the frame too.
geo = GeoReferencer(cfg.geo)
lat0, lon0 = 43.10, 5.90
# The boat launches at world (0,0) and GPS starts reporting once it has
# reached world (37, -23): the referencer latches its projection origin at
# that FIRST fix, so its t = EN(world origin) = (-37, +23) in its own frame
# — a non-trivial anchor, as in the field (odom starts before GPS).
_t_true = (-37.0, 23.0)
from mcs.core.geo import local_en_to_latlon

t = 0.0
for i in range(300):
    t += 1.0
    x, y = 37.0 + 0.05 * i, -23.0 + 0.03 * i      # world pose (= true EN
    lat, lon = local_en_to_latlon(x, y, lat0, lon0)  # about the launch point)
    geo.add_pair(t, x, y, lat, lon)
assert geo.fit is not None, "geo fit missing"
assert geo.is_valid, f"geo rms {geo.fit.rms_m}"
assert abs(geo.fit.tx - _t_true[0]) < 1e-3 and abs(geo.fit.ty - _t_true[1]) < 1e-3, \
    (geo.fit.tx, geo.fit.ty)
for _p in ((0.0, 0.0), (13.5, -7.25), (-40.0, 60.0)):
    _rt = geo.fit.latlon_to_world(*geo.fit.world_to_latlon(*_p))
    assert math.hypot(_rt[0] - _p[0], _rt[1] - _p[1]) < 1e-6, (_p, _rt)
# world_to_latlon must reproduce the true GPS of a world point.
_lat_w, _lon_w = geo.fit.world_to_latlon(50.0, -15.0)
_lat_t, _lon_t = local_en_to_latlon(50.0, -15.0, lat0, lon0)
assert abs(_lat_w - _lat_t) < 1e-8 and abs(_lon_w - _lon_t) < 1e-8

# Anchors within a couple of fixes, boat stationary — no motion needed.
_g_still = GeoReferencer(cfg.geo)
for _i in range(cfg.geo.min_pairs):
    _g_still.add_pair(float(_i), 7.0, -4.0,
                      *local_en_to_latlon(7.0, -4.0, lat0, lon0))
assert _g_still.is_valid and _g_still.fit.n_pairs == cfg.geo.min_pairs
assert abs(_g_still.fit.tx + 7.0) < 1e-6 and abs(_g_still.fit.ty - 4.0) < 1e-6

# Robustness: one GPS glitch must not drag the median anchor nor flip
# is_valid; a *sustained* odom/GPS inconsistency must flag the fit invalid.
_g2 = GeoReferencer(cfg.geo)
t2 = 0.0
for _i in range(50):
    t2 += 1.0
    _e, _n = 100.0 + 0.1 * _i, -50.0 + 0.05 * _i
    _g2.add_pair(t2, _e - 100.0, _n + 50.0, *local_en_to_latlon(_e, _n, lat0, lon0))
_g2.add_pair(t2 + 1.0, 5.0, 2.5, *local_en_to_latlon(400.0, 300.0, lat0, lon0))
for _i in range(50, 55):
    t2 += cfg.geo.refit_period_s + 1.0
    _e, _n = 100.0 + 0.1 * _i, -50.0 + 0.05 * _i
    _g2.add_pair(t2, _e - 100.0, _n + 50.0, *local_en_to_latlon(_e, _n, lat0, lon0))
assert _g2.is_valid, f"glitch broke the fit (rms {_g2.fit.rms_m})"
assert abs(_g2.fit.tx) < 0.5 and abs(_g2.fit.ty) < 0.5, (_g2.fit.tx, _g2.fit.ty)

import random as _random

_g3 = GeoReferencer(cfg.geo)
_rng = _random.Random(7)
t3 = 0.0
for _i in range(40):
    t3 += cfg.geo.refit_period_s + 0.1
    _e, _n = _rng.uniform(-200, 200), _rng.uniform(-200, 200)
    _g3.add_pair(t3, 0.0, 0.0, *local_en_to_latlon(_e, _n, lat0, lon0))
assert _g3.fit is not None and not _g3.is_valid, f"rms {_g3.fit.rms_m}"
print(f"GeoReferencer ok (t=({geo.fit.tx:.2f}, {geo.fit.ty:.2f}) m, "
      f"rms={geo.fit.rms_m:.3f} m)")

# --- Simulated GPS receiver: pure world -> lat/lon translation model ---
# The exact inverse of what GeoReferencer estimates back from the fixes.
from mcs.core.geo import latlon_to_local_en
from mcs.core.sim_gps import SimGpsModel

_sg = SimGpsModel(43.15, 5.95, 0.0)
_lt, _ln = _sg.fix_for(123.4, -56.7)      # first call latches the origin...
assert _lt == 43.15 and _ln == 5.95
for _dx, _dy in ((3.0, 4.0), (-20.5, 12.25), (0.0, -7.0)):
    _lt, _ln = _sg.fix_for(123.4 + _dx, -56.7 + _dy)
    _want = local_en_to_latlon(_dx, _dy, 43.15, 5.95)
    assert abs(_lt - _want[0]) < 1e-12 and abs(_ln - _want[1]) < 1e-12
# ...at first CALL, not at construction.
_sg2 = SimGpsModel(43.15, 5.95, 0.0)
assert _sg2.fix_for(1000.0, 1000.0) == (43.15, 5.95)
# Seeded noise: reproducible per seed, differs across seeds, sane magnitude.
_na = SimGpsModel(43.15, 5.95, 0.4, seed=42)
_nb = SimGpsModel(43.15, 5.95, 0.4, seed=42)
_nc = SimGpsModel(43.15, 5.95, 0.4, seed=43)
_seq_a = [_na.fix_for(0.1 * _i, 0.05 * _i) for _i in range(20)]
_seq_b = [_nb.fix_for(0.1 * _i, 0.05 * _i) for _i in range(20)]
_seq_c = [_nc.fix_for(0.1 * _i, 0.05 * _i) for _i in range(20)]
assert _seq_a == _seq_b and _seq_a != _seq_c
for _i, (_lt, _ln) in enumerate(_seq_a):
    _e, _n = latlon_to_local_en(_lt, _ln, 43.15, 5.95)
    assert math.hypot(_e - 0.1 * _i, _n - 0.05 * _i) < 5 * 0.4 * math.sqrt(2)
print("sim gps model ok")

# --- LoS predictor converges to target ---
pts = predict_los_path((0, 0, 0), (20, 10), cfg.los)
end = pts[-1]
assert math.hypot(end[0] - 20, end[1] - 10) <= cfg.los.reached_distance_m * 1.5, end
print(f"LoS predictor ok ({len(pts)} pts, end={end})")

# --- Start alignment: the launch dialog's badge, checked at file level ---
# Deliberately placed BEFORE any mcs.gui import: the designer helpers the
# launch dialog calls must stay free of the GUI package (and of Qt widgets),
# which is only assertable while nothing has pulled mcs.gui in yet.
app = QApplication(sys.argv)

import shutil
import tempfile
from pathlib import Path

import yaml as _yaml

from mcs.designer import io_yaml
from mcs.designer.model import MissionModel
from mcs.designer.sampling import sample_mission, start_misalignment

assert not any(m.startswith("mcs.gui") for m in sys.modules), \
    "mcs.designer must not import mcs.gui"

_tol = (cfg.designer.start_align_tol_m, cfg.designer.start_align_tol_deg)
_dir = Path(tempfile.mkdtemp())
try:
    # A mission that starts away from the origin, heading +y: the boat would
    # cut across to it, so both the model and the saved file must say so.
    _m = MissionModel()
    _m.from_dict({"name": "legacy", "speed": 0.6, "loop": False, "items": []})
    for _x, _y in ((12.0, -7.0), (12.0, 3.0), (22.0, 3.0)):
        _m.add_waypoint(_x, _y)
    _s = sample_mission(_m, cfg.designer.sample_ds_m)
    _rt = io_yaml.save_mission(_dir, "legacy", _m, _s)

    _model_side = start_misalignment(_s.xy, *_tol)
    _disk_side = io_yaml.read_start_misalignment(_rt, *_tol)
    assert _model_side is not None and _disk_side is not None
    # The designer and the launch dialog must never disagree about one file.
    assert math.hypot(_model_side[0][0] - _disk_side[0][0],
                      _model_side[0][1] - _disk_side[0][1]) < 1e-3, \
        (_model_side, _disk_side)
    assert abs(_model_side[1] - _disk_side[1]) < 1e-4

    # After Align to Start both report "aligned", and the rigid transform
    # leaves the path geometry alone.
    _m.align_to_start(*_model_side)
    _s2 = sample_mission(_m, cfg.designer.sample_ds_m)
    _rt = io_yaml.save_mission(_dir, "legacy", _m, _s2)
    assert start_misalignment(_s2.xy, *_tol) is None
    assert io_yaml.read_start_misalignment(_rt, *_tol) is None
    assert abs(_s2.length_m - _s.length_m) < 1e-6

    # Malformed / short files degrade to "no badge" — they must never raise
    # out of the launch dialog's combo construction.
    for _n, _raw in (("one", "points: [[0.0, 5.0, 5.0, 0.0]]"),
                     ("none", "speed: 0.5"),
                     ("empty", "points: []"),
                     ("ragged", "points: [[0.0, 1.0], [1.0, 2.0]]"),
                     ("garbage", "points: [[[unclosed\n\t: :")):
        _p = _dir / f"{_n}.yaml"
        _p.write_text(_raw)
        assert io_yaml.read_start_misalignment(_p, *_tol) is None, _n
    assert io_yaml.read_start_misalignment(_dir / "absent.yaml", *_tol) is None

    # GPS-anchored missions are exempt: geographically fixed, never realigned.
    _g = _dir / "anchored.yaml"
    _g.write_text(_yaml.safe_dump(
        {"format": io_yaml.FORMAT, "speed": 0.5, "loop": False,
         "geo_anchor": {"lat0": 43.1, "lon0": 5.9, "theta_deg": 0.0},
         "points": [[0.0, 12.0, -7.0, 0.0], [1.0, 13.0, -7.0, 0.0]]}))
    assert io_yaml.read_geo_anchor(_g) is not None
finally:
    shutil.rmtree(_dir, ignore_errors=True)
print("start alignment ok")

# --- Designer core: the Qt-free layer and its two extension registries ---
# model/sampling/interpolation/patterns/io_yaml are deliberately widget-free so
# they can be exercised without the designer UI; nothing did until now. Still
# before the mcs.gui import, so the layering assertion above covers this too.
import numpy as _np

from mcs.designer import interpolation as _interp_mod
from mcs.designer import patterns as _pat_mod
from mcs.designer.model import SegmentSpec

_dsn_dir = Path(tempfile.mkdtemp())
_saved_interp = dict(_interp_mod.REGISTRY)
_saved_pat = dict(_pat_mod.REGISTRY)
try:
    # Every stock generator must produce a usable path from its OWN schema
    # defaults: the schema is what the editor builds its forms from, so a key
    # the generator reads but the schema omits is a crash in the dialog.
    for _key, _gen in _pat_mod.REGISTRY.items():
        _params = {_row[0]: _row[3] for _row in _gen.schema}
        _params.update({"x0": 3.0, "y0": -1.5})
        _pts = _gen.generate(_params)
        assert len(_pts) >= 1, _key
        assert all(len(_q) == 2 and all(map(math.isfinite, _q)) for _q in _pts), _key

    # Same for every interpolation model, over a non-degenerate segment.
    for _key, _ip in _interp_mod.REGISTRY.items():
        _seg = _ip.sample((-4.0, 0.0), (0.0, 0.0), (10.0, 4.0), (14.0, 4.0),
                          _ip.defaults(), 0.25)
        _seg = _np.asarray(_seg)
        assert _seg.ndim == 2 and _seg.shape[1] == 2 and len(_seg) >= 1, _key
        assert bool(_np.isfinite(_seg).all()), _key
        assert _ip.defaults() == {_row[0]: _row[3] for _row in _ip.schema}, _key

    # A mission mixing a pattern group with hand-placed waypoints, and using
    # a non-straight interpolation on one segment.
    _dsn = MissionModel()
    _dsn.from_dict({"name": "designer", "speed": 0.8, "loop": False, "items": []})
    _dsn.add_group("lawn", "lawnmower",
                   {"width": 12.0, "height": 6.0, "spacing": 3.0,
                    "orientation_deg": 0.0, "start_corner": "SW",
                    "x0": 0.0, "y0": 0.0},
                   _pat_mod.REGISTRY["lawnmower"].generate(
                       {"width": 12.0, "height": 6.0, "spacing": 3.0,
                        "orientation_deg": 0.0, "start_corner": "SW",
                        "x0": 0.0, "y0": 0.0}))
    _dsn.add_waypoint(20.0, 10.0)
    _dsn.add_waypoint(30.0, 10.0)
    _flat_wps = _dsn.flatten()
    assert len(_flat_wps) > 3
    _flat_wps[-2].seg_out = SegmentSpec(kind="arc",
                                        params={"deflection_deg": 80.0})

    _dsn_s = sample_mission(_dsn, cfg.designer.sample_ds_m)
    assert len(_dsn_s.t) > len(_flat_wps)
    assert bool((_np.diff(_dsn_s.t) > 0).all()), "sample times must increase"
    assert bool(_np.isfinite(_dsn_s.yaw).all())
    # With every segment at cruise speed, time is arc length over speed.
    assert abs(_dsn_s.duration_s - _dsn_s.length_m / _dsn.speed) < 1e-6, _dsn_s
    # The arc segment is genuinely curved: a straight chord would be shorter.
    _straight = SegmentSpec(kind="straight")
    _arc_spec = _flat_wps[-2].seg_out
    _flat_wps[-2].seg_out = _straight
    _dsn_straight = sample_mission(_dsn, cfg.designer.sample_ds_m)
    assert _dsn_s.length_m > _dsn_straight.length_m + 1.0, \
        (_dsn_s.length_m, _dsn_straight.length_m)
    _flat_wps[-2].seg_out = _arc_spec

    # Per-segment speed overrides the cruise speed for that segment only.
    _flat_wps[0].seg_out = SegmentSpec(kind="straight", speed=_dsn.speed * 4.0)
    _dsn_fast = sample_mission(_dsn, cfg.designer.sample_ds_m)
    assert _dsn_fast.duration_s < _dsn_s.duration_s
    assert abs(_dsn_fast.length_m - _dsn_s.length_m) < 1e-9  # geometry unchanged
    _flat_wps[0].seg_out = SegmentSpec(kind="straight")

    # Save -> load -> resample must reproduce the mission exactly (the editor
    # model round-trips through <name>.meta.yaml; the runtime file carries the
    # samples path_generation actually executes).
    _dsn_rt = io_yaml.save_mission(_dsn_dir, "designer", _dsn, _dsn_s)
    _dsn_back = MissionModel()
    io_yaml.load_mission(_dsn_dir, "designer", _dsn_back)
    _dsn_s2 = sample_mission(_dsn_back, cfg.designer.sample_ds_m)
    assert len(_dsn_s2.t) == len(_dsn_s.t)
    assert abs(_dsn_s2.length_m - _dsn_s.length_m) < 1e-9
    assert abs(_dsn_s2.duration_s - _dsn_s.duration_s) < 1e-9
    _dsn_raw = _yaml.safe_load(_dsn_rt.read_text())
    assert _dsn_raw["format"] == io_yaml.FORMAT
    assert len(_dsn_raw["points"]) == len(_dsn_s.t)
    assert abs(_dsn_raw["length_m"] - _dsn_s.length_m) < 5e-4
    assert abs(_dsn_raw["duration_s"] - _dsn_s.duration_s) < 5e-4
    assert "geo_anchor" not in _dsn_raw
    assert io_yaml.list_missions(_dsn_dir) == ["designer"]

    # Extension contract: subclass + register is the whole story, for both
    # registries. The sampler must route through a newly registered model.
    class _TestJog(_interp_mod.Interpolation):
        key = "_test_jog"
        label = "Test jog"
        schema = [("offset", "Offset (m)", "float", 3.0, 0.0, 10.0)]

        def sample(self, prev, a, b, nxt, params, ds):
            off = float(params.get("offset", 3.0))
            mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0 + off)
            return _np.asarray([[a[0], a[1]], [mid[0], mid[1]]])

    class _TestDot(_pat_mod.Pattern):
        key = "_test_dot"
        label = "Test dot"
        schema = [("count", "Count", "int", 4, 1, 10)]

        def generate(self, p):
            n = int(p["count"])
            return [(float(p["x0"]) + i, float(p["y0"])) for i in range(n)]

    _interp_mod.REGISTRY[_TestJog.key] = _TestJog()
    _pat_mod.REGISTRY[_TestDot.key] = _TestDot()
    assert _interp_mod.REGISTRY[_TestJog.key].defaults() == {"offset": 3.0}
    assert len(_pat_mod.REGISTRY[_TestDot.key].generate(
        {"count": 4, "x0": 0.0, "y0": 0.0})) == 4

    _ext = MissionModel()
    _ext.from_dict({"name": "ext", "speed": 1.0, "loop": False, "items": []})
    _ext.add_waypoint(0.0, 0.0)
    _ext.add_waypoint(10.0, 0.0)
    _ext.flatten()[0].seg_out = SegmentSpec(kind=_TestJog.key,
                                            params={"offset": 4.0})
    _ext_s = sample_mission(_ext, cfg.designer.sample_ds_m)
    # 4 m off a 10 m chord: a straight segment could never be this long.
    assert _ext_s.length_m > 12.0, _ext_s.length_m
    assert bool((_np.abs(_ext_s.xy[:, 1]) > 1e-9).any()), "new model not used"
finally:
    _interp_mod.REGISTRY.clear(); _interp_mod.REGISTRY.update(_saved_interp)
    _pat_mod.REGISTRY.clear(); _pat_mod.REGISTRY.update(_saved_pat)
    shutil.rmtree(_dsn_dir, ignore_errors=True)
print("designer ok")

# --- N8: deploy_mission needs a geo_anchor and a usable translation fit ---
# The world frame is local ENU, so deployment is a pure translation: a plain
# translation fit (no motion, no rotation) is the HAPPY path now. The guard
# still refuses a missing fit or a source without an anchor, writing nothing.
_dep_dir = Path(tempfile.mkdtemp())
try:
    _dep_m = MissionModel()
    _dep_m.from_dict({"name": "anchored", "speed": 0.5, "loop": False,
                      "items": []})
    for _x, _y in ((0.0, 0.0), (10.0, 0.0), (10.0, 8.0)):
        _dep_m.add_waypoint(_x, _y)
    _dep_s = sample_mission(_dep_m, cfg.designer.sample_ds_m)
    # Anchor the design 120 m east / 80 m north of the launch point, so the
    # deployment visibly relocates the mission (a launch-point anchor would
    # deploy to the identity and prove nothing).
    _anch_lat, _anch_lon = local_en_to_latlon(120.0, 80.0, lat0, lon0)
    _dep_src = io_yaml.save_mission(
        _dep_dir, "anchored", _dep_m, _dep_s,
        geo_anchor={"lat0": _anch_lat, "lon0": _anch_lon, "theta_deg": 0.0})
    _dep_n = len(_yaml.safe_load(_dep_src.read_text())["points"])

    _dep_dst = io_yaml.deployed_path(_dep_dir, "anchored")
    assert _dep_dst == _dep_dir / ".deployed" / "anchored.yaml", _dep_dst

    # No fit at all -> refuse, and write nothing.
    try:
        io_yaml.deploy_mission(_dep_src, None, _dep_dst)
        raise AssertionError("deploy_mission accepted a missing fit")
    except ValueError:
        pass
    assert not _dep_dst.exists(), "guard must precede every write"

    # A source without a geo_anchor is not a deployable mission.
    _dep_plain = io_yaml.save_mission(_dep_dir, "plain", _dep_m, _dep_s)
    try:
        io_yaml.deploy_mission(_dep_plain, geo.fit,
                               io_yaml.deployed_path(_dep_dir, "plain"))
        raise AssertionError("deploy_mission accepted a file with no geo_anchor")
    except ValueError:
        pass

    # Translation fit -> deploy into THIS run's world frame.
    io_yaml.deploy_mission(_dep_src, geo.fit, _dep_dst)
    _dep_out = _yaml.safe_load(_dep_dst.read_text())
    assert "geo_anchor" not in _dep_out, "deployed file must not stay anchored"
    assert _dep_out["deployed_from"] == str(_dep_src)
    assert abs(_dep_out["deployed_fit_rms_m"] - round(geo.fit.rms_m, 3)) < 1e-9
    assert len(_dep_out["points"]) == _dep_n
    assert _dep_out["speed"] == _dep_m.speed and _dep_out["loop"] is False
    # Non-vacuous: the anchor sits 120/80 m from the launch point, so the
    # deployed coordinates cannot be the design-frame ones.
    _dep_in_pts = _yaml.safe_load(_dep_src.read_text())["points"]
    assert max(math.hypot(_o[1] - _i[1], _o[2] - _i[2])
               for _i, _o in zip(_dep_in_pts, _dep_out["points"])) > 1.0
    # ...they are exactly what the design->GPS->world chain produces, and
    # yaw passes through untouched (theta_deg == 0: design frame IS ENU).
    for _i, _o in zip(_dep_in_pts, _dep_out["points"]):
        _wx, _wy = geo.fit.latlon_to_world(
            *local_en_to_latlon(_i[1], _i[2], _anch_lat, _anch_lon))
        assert math.hypot(_o[1] - _wx, _o[2] - _wy) < 1e-3, (_i, _o)
        assert abs(_o[3] - round(float(_i[3]), 5)) < 1e-6, (_i, _o)

    # Legacy anchor (theta_deg != 0): points rotated into ENU, yaw by -theta.
    _leg_src = io_yaml.save_mission(
        _dep_dir, "legacy_anchor", _dep_m, _dep_s,
        geo_anchor={"lat0": _anch_lat, "lon0": _anch_lon, "theta_deg": 30.0})
    _leg_dst = io_yaml.deployed_path(_dep_dir, "legacy_anchor")
    io_yaml.deploy_mission(_leg_src, geo.fit, _leg_dst)
    _leg_out = _yaml.safe_load(_leg_dst.read_text())
    _th = math.radians(30.0)
    _c30, _s30 = math.cos(_th), math.sin(_th)
    for _i, _o in zip(_yaml.safe_load(_leg_src.read_text())["points"],
                      _leg_out["points"]):
        _e = _c30 * _i[1] + _s30 * _i[2]
        _n = -_s30 * _i[1] + _c30 * _i[2]
        _wx, _wy = geo.fit.latlon_to_world(
            *local_en_to_latlon(_e, _n, _anch_lat, _anch_lon))
        assert math.hypot(_o[1] - _wx, _o[2] - _wy) < 1e-3, (_i, _o)
        _dy = math.atan2(math.sin(_i[3] - _th - _o[3]),
                         math.cos(_i[3] - _th - _o[3]))
        assert abs(_dy) < 1e-4, (_i, _o)
finally:
    shutil.rmtree(_dep_dir, ignore_errors=True)
print("deploy guard ok")

# --- Gazebo world folders: listing, containment filter, duplication ---
# mcs.core.worlds mirrors the simulator's ~/worlds/<path>/<world>/ contract
# (CM-3: reimplemented, never imported). Still before the mcs.gui import,
# so the module is provably Qt-free.
from mcs.core import worlds as _worlds

assert not any(m.startswith("mcs.gui") for m in sys.modules), \
    "mcs.core.worlds must not import mcs.gui"

_w_root = Path(tempfile.mkdtemp(prefix="mcs_smoke_worlds_"))
try:
    _w_lat, _w_lon = 43.30, 5.70          # world anchor == mission anchor

    def _mk_world(path_name, world_name, meta):
        d = _w_root / path_name / world_name
        d.mkdir(parents=True)
        (d / "metadata.yaml").write_text(_yaml.safe_dump(
            meta, sort_keys=False, default_flow_style=None))
        return d

    _lim50 = {"local": {"x_min": -50.0, "y_min": -50.0,
                        "x_max": 50.0, "y_max": 50.0},
              "corners_gps": [
                  list(local_en_to_latlon(-50, -50, _w_lat, _w_lon)),
                  list(local_en_to_latlon(50, -50, _w_lat, _w_lon)),
                  list(local_en_to_latlon(50, 50, _w_lat, _w_lon)),
                  list(local_en_to_latlon(-50, 50, _w_lat, _w_lon))]}
    _w_in = _mk_world("pA", "w_in", {
        "format": "blueboat_world_meta/1", "world_name": "w_in",
        "created": "2026-09-01T10:00:00",
        "source_path": {"name": "pA", "file": "/orig/pA.yaml",
                        "design_offset": [1.0, 2.0]},
        "geo_anchor": {"lat0": _w_lat, "lon0": _w_lon, "theta_deg": 0.0},
        "limits": _lim50, "objects": [{"object_id": 1, "type": "tire"}]})
    # Same limits but anchored 10 km east: the mission cannot touch it.
    _far_lat, _far_lon = local_en_to_latlon(10_000.0, 0.0, _w_lat, _w_lon)
    _mk_world("pB", "w_out", {
        "format": "blueboat_world_meta/1", "world_name": "w_out",
        "created": "2026-09-02T10:00:00",
        "geo_anchor": {"lat0": _far_lat, "lon0": _far_lon, "theta_deg": 0.0},
        "limits": _lim50, "objects": []})
    (_w_root / "pC" / "w_bad").mkdir(parents=True)
    (_w_root / "pC" / "w_bad" / "metadata.yaml").write_text("{{{not yaml")
    _mk_world("pC2", "w_wrong", {"format": "something_else/9",
                                 "geo_anchor": {"lat0": 0, "lon0": 0},
                                 "limits": _lim50})
    # Extra world-folder payload for the duplication checks below.
    (_w_in / "world.sdf").write_text("<sdf><uri>seabed.stl</uri></sdf>")
    (_w_in / "seabed.stl").write_bytes(b"\x00solid\x00")
    (_w_in / "source_path_world.yaml").write_text(
        "format: blueboat_trajectory/1\nname: pA\npoints: [[0, 0, 0, 0]]\n")
    _bs_points = [[0.0, 1.0, 2.0, 0.0], [1.0, 3.0, 4.0, 0.0]]
    (_w_in / "builder_state.yaml").write_text(_yaml.safe_dump(
        {"format": "blueboat_world_builder_state/1",
         "path": {"name": "pA", "file": "/orig/pA.yaml",
                  "geo_anchor": {"lat0": _w_lat, "lon0": _w_lon,
                                 "theta_deg": 0.0},
                  "points": _bs_points},
         "world_name": "w_in"}, sort_keys=False))

    assert _worlds.read_world_meta(
        _w_root / "pC" / "w_bad" / "metadata.yaml") is None
    assert _worlds.read_world_meta(
        _w_root / "pC2" / "w_wrong" / "metadata.yaml") is None
    _wl = _worlds.list_worlds(_w_root)
    assert [(w_["path_name"], w_["world_name"]) for w_ in _wl] == \
        [("pB", "w_out"), ("pA", "w_in")], _wl     # newest first, dir names
    assert _worlds.list_worlds(_w_root / "absent") == []

    # Containment filter: mission design points (0..10, 0..8) about the
    # world's own anchor fall inside w_in's ±50 m limits and 10 km outside
    # w_out's. One point inside is enough by contract.
    _wm_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_wmission_"))
    try:
        _wm = MissionModel()
        _wm.from_dict({"name": "wm", "speed": 0.5, "loop": False,
                       "items": []})
        for _x, _y in ((0.0, 0.0), (10.0, 0.0), (10.0, 8.0)):
            _wm.add_waypoint(_x, _y)
        _wm_s = sample_mission(_wm, cfg.designer.sample_ds_m)
        _wm_src = io_yaml.save_mission(
            _wm_dir, "wm", _wm, _wm_s,
            geo_anchor={"lat0": _w_lat, "lon0": _w_lon, "theta_deg": 0.0})
        _el = _worlds.eligible_worlds(_w_root, _wm_src)
        assert [w_["world_name"] for w_ in _el] == ["w_in"], _el
        # Unanchored mission / unreadable file -> no worlds, never a raise.
        _wm_plain = io_yaml.save_mission(_wm_dir, "wm_plain", _wm, _wm_s)
        assert _worlds.eligible_worlds(_w_root, _wm_plain) == []
        assert _worlds.eligible_worlds(_w_root,
                                       _wm_dir / "absent.yaml") == []

        # Legacy theta anchor: the containment must honour deploy_mission's
        # design->EN rotation. Points near (55, 0) sit OUTSIDE the ±50 m box
        # unrotated, INSIDE it once rotated by theta = 45°.
        _th_m = MissionModel()
        _th_m.from_dict({"name": "th", "speed": 0.5, "loop": False,
                         "items": []})
        for _x, _y in ((55.0, 0.0), (56.0, 0.0)):
            _th_m.add_waypoint(_x, _y)
        _th_s = sample_mission(_th_m, cfg.designer.sample_ds_m)
        _th_rot = io_yaml.save_mission(
            _wm_dir, "th_rot", _th_m, _th_s,
            geo_anchor={"lat0": _w_lat, "lon0": _w_lon, "theta_deg": 45.0})
        _th_flat = io_yaml.save_mission(
            _wm_dir, "th_flat", _th_m, _th_s,
            geo_anchor={"lat0": _w_lat, "lon0": _w_lon, "theta_deg": 0.0})
        assert [w_["world_name"] for w_ in
                _worlds.eligible_worlds(_w_root, _th_rot)] == ["w_in"]
        assert _worlds.eligible_worlds(_w_root, _th_flat) == []

        # Duplication: copy for a NEW path anchored 100 m E / 40 m S of the
        # world origin -> design_offset = EN of the world origin in the new
        # path's frame = (-100, +40).
        _np_lat, _np_lon = local_en_to_latlon(100.0, -40.0, _w_lat, _w_lon)
        _np_anchor = {"lat0": _np_lat, "lon0": _np_lon, "theta_deg": 0.0}
        _np_yaml = _wm_dir / "newpath.yaml"
        _np_yaml.write_text("format: blueboat_trajectory/1\n")
        _note = _worlds.duplicate_world_for_path(
            _w_in, _w_root, "newpath", _np_yaml, _np_anchor)
        _dup = _w_root / "newpath" / "w_in"
        assert _dup.is_dir(), _note
        assert (_dup / "world.sdf").read_bytes() == \
            (_w_in / "world.sdf").read_bytes()
        assert (_dup / "source_path_world.yaml").read_bytes() == \
            (_w_in / "source_path_world.yaml").read_bytes()
        _dup_meta = _yaml.safe_load((_dup / "metadata.yaml").read_text())
        assert _dup_meta["source_path"]["name"] == "newpath"
        assert _dup_meta["source_path"]["file"] == str(_np_yaml)
        _off = _dup_meta["source_path"]["design_offset"]
        assert abs(_off[0] + 100.0) < 2e-2 and abs(_off[1] - 40.0) < 2e-2, \
            _off
        assert _dup_meta["geo_anchor"]["lat0"] == _w_lat  # world not moved
        _dup_bs = _yaml.safe_load((_dup / "builder_state.yaml").read_text())
        assert _dup_bs["path"]["name"] == "newpath"
        assert _dup_bs["path"]["file"] == str(_np_yaml)
        assert _dup_bs["path"]["points"] == _bs_points    # geometry frozen
        assert _dup_bs["path"]["geo_anchor"]["lat0"] == _w_lat
        # Write-once: a second save never touches the existing copy.
        (_dup / "sentinel").write_text("x")
        _note2 = _worlds.duplicate_world_for_path(
            _w_in, _w_root, "newpath", _np_yaml, _np_anchor)
        assert "not copied" in _note2, _note2
        assert (_dup / "sentinel").exists()
        assert _yaml.safe_load((_dup / "metadata.yaml").read_text()) == \
            _dup_meta
    finally:
        shutil.rmtree(_wm_dir, ignore_errors=True)
finally:
    shutil.rmtree(_w_root, ignore_errors=True)
print("worlds ok")

# --- Launch dialog: sim + GPS-anchored path arms the simulated-GPS flow ---
# In simulation an anchored mission takes the SAME deferred-deploy branch as
# on real water, plus gps_simulated and a FIXED spawn heading (two runs of one
# mission must start identically); non-anchored paths change nothing. The log
# note reaches every branch, sanitised, 'sim'-tagged in simulation.
from mcs.gui.dialogs.launch_dialog import LaunchDialog

_ld_dir = Path(tempfile.mkdtemp())
try:
    _cfg2 = AppConfig()
    _cfg2.designer.trajectories_dir = str(_ld_dir)
    _ld_m = MissionModel()
    _ld_m.from_dict({"name": "m", "speed": 0.5, "loop": False, "items": []})
    for _x, _y in ((0.0, 0.0), (8.0, 0.0)):
        _ld_m.add_waypoint(_x, _y)
    _ld_s = sample_mission(_ld_m, cfg.designer.sample_ds_m)
    _ld_anch = io_yaml.save_mission(
        _ld_dir, "anchored_sim", _ld_m, _ld_s,
        geo_anchor={"lat0": 43.2, "lon0": 5.8, "theta_deg": 0.0})
    _ld_plain = io_yaml.save_mission(_ld_dir, "plain_sim", _ld_m, _ld_s)

    _dlg = LaunchDialog(_cfg2, None)
    _dlg._mode.setCurrentText("Gazebo simulation")
    _i = _dlg._trajectory.findData(str(_ld_anch))
    assert _i >= 0, "anchored mission not listed"
    _dlg._trajectory.setCurrentIndex(_i)
    _p = _dlg.parameters()
    assert _p.simulation and _p.gps_simulated
    assert _p.gps_anchored_source == str(_ld_anch)
    assert _p.trajectory == \
        f"from_yaml:{io_yaml.deployed_path(_ld_dir, 'anchored_sim')}"
    assert _p.spawn_yaw_rad is not None
    assert -math.pi <= _p.spawn_yaw_rad <= math.pi
    # Deterministic spawn: the configured heading, and the same every call.
    assert abs(_p.spawn_yaw_rad
               - math.radians(_cfg2.launch.sim_spawn_yaw_deg)) < 1e-12
    assert _dlg.parameters().spawn_yaw_rad == _p.spawn_yaw_rad
    # The personalized-world choice happens AFTER the dialog (bottom
    # toolbar); parameters() itself never sets it.
    assert _p.world_dir == ""
    _cli = " ".join(_p.to_cli())
    assert "spawn_yaw:=" in _cli and "robot_file:=" in _cli \
        and "controller_type:=" in _cli, _cli
    # Log note: simulation carries the 'sim' marker with no operator note...
    assert "note:=sim" in _cli, _cli
    _dlg._note.setText("dam run/2")
    _pn = _dlg.parameters()
    assert _pn.note == "dam run/2"                      # raw text is kept
    assert _pn.wire_note() == "sim-dam-run-2"           # one safe CLI token
    assert f"note:={_pn.wire_note()}" in _pn.to_cli()
    _dlg._note.clear()

    _i = _dlg._trajectory.findData(str(_ld_plain))
    _dlg._trajectory.setCurrentIndex(_i)
    _p2 = _dlg.parameters()
    assert not _p2.gps_simulated and _p2.spawn_yaw_rad is None
    assert _p2.gps_anchored_source == ""
    assert _p2.trajectory == f"from_yaml:{_ld_plain}"
    assert "spawn_yaw:=" not in " ".join(_p2.to_cli())
    # Thrust gain row (CR-03-3): empty by default, canonicalised, refused
    # when malformed, hidden on the real robot.
    assert _p2.thrust_gain == "" and _dlg._thrust_gain.isVisibleTo(_dlg)
    _dlg._thrust_gain.setText("0.3805, 0.6055")
    assert _dlg.parameters().thrust_gain == "[0.3805,0.6055]"
    assert _dlg.thrust_gain_problem() == ""
    _dlg._thrust_gain.setText("0.38")
    assert _dlg.thrust_gain_problem() != ""
    _dlg._thrust_gain.clear()

    _dlg._mode.setCurrentText("Real robot")
    assert not _dlg._thrust_gain.isVisibleTo(_dlg)
    # The log note exists in both modes (simulation_interface names its poslog
    # from it exactly as robot_interface does), so the field stays visible.
    assert _dlg._note.isVisibleTo(_dlg) and _dlg._note_label.isVisibleTo(_dlg)
    _i = _dlg._trajectory.findData(str(_ld_anch))
    _dlg._trajectory.setCurrentIndex(_i)
    _p3 = _dlg.parameters()
    assert not _p3.simulation and not _p3.gps_simulated
    assert _p3.spawn_yaw_rad is None
    assert "note:=" not in " ".join(_p3.to_cli())   # empty note: no argument
    _dlg._note.setText(" field test ")
    _p3n = _dlg.parameters()
    assert _p3n.wire_note() == "field-test"        # no 'sim' tag on real water
    assert "note:=field-test" in _p3n.to_cli()
    _dlg._note.clear()
    assert _p3.gps_anchored_source == str(_ld_anch)   # real branch unchanged
    _dlg.deleteLater()
finally:
    shutil.rmtree(_ld_dir, ignore_errors=True)
print("launch dialog sim-gps ok")

# --- Personalized-world launch: CLI branch, target choice, choice dialog ---
# world_dir set -> blueboat_sss_sim full_mission_launch.py with EXACTLY the
# arguments it declares (an undeclared argument aborts ros2 launch, so
# robot_file/trajectory/spawn_yaw must not leak into this branch).
from mcs.core.geo import GeoFit as _GeoFit
from mcs.designer.designer_map import DesignerMapView as _DMV
from mcs.gui.dialogs.world_dialog import WorldChoiceDialog
from mcs.ros.launch_manager import LaunchParameters as _WLP
from mcs.ros.launch_manager import launch_target as _launch_target

_wp = _WLP(simulation=True, gps_simulated=True, controller_type="PID",
           world_dir="/w/pA/w1", gps_deployed_target="/tmp/d.yaml",
           extra_args={"with_mavros_shim": "false"})
_wcli = _wp.to_cli()
_wjoin = " ".join(_wcli)
assert "world_dir:=/w/pA/w1" in _wjoin and "with_control:=true" in _wjoin
assert "trajectory_file:=/tmp/d.yaml" in _wjoin
assert "controller_type:=PID" in _wjoin
assert "note:=sim" in _wjoin          # full_mission_launch.py declares it too
assert "robot_file:=" not in _wjoin and "spawn_yaw:=" not in _wjoin
assert "trajectory:=" not in _wjoin      # trajectory_file:= only
assert _wcli[-1] == "with_mavros_shim:=false"   # extra args stay last
assert _launch_target(cfg.launch, _wp) == \
    (cfg.launch.sim_world_package, cfg.launch.sim_world_launch_file)
assert _launch_target(cfg.launch, _WLP(simulation=True)) == \
    (cfg.launch.package, cfg.launch.sim_launch_file)
assert _launch_target(cfg.launch, _WLP()) == \
    (cfg.launch.package, cfg.launch.launch_file)

# The choice dialog, driven headless: it renders the list it is given and
# reports either a world dir or None ("Empty Gazebo").
_fake_worlds = [
    {"path_name": "pA", "world_name": "w1", "dir": Path("/w/pA/w1"),
     "meta": {"created": "2026-09-01T10:00:00", "objects": [],
              "geo_anchor": {"lat0": 43.1, "lon0": 5.9},
              "limits": {"local": {"x_min": -50.0, "y_min": -50.0,
                                   "x_max": 50.0, "y_max": 50.0}}}},
    {"path_name": "pB", "world_name": "w2", "dir": Path("/w/pB/w2"),
     "meta": {"created": "2026-08-30T10:00:00", "objects": [{}, {}],
              "geo_anchor": {"lat0": 43.2, "lon0": 5.8},
              "limits": {"local": {"x_min": 0.0, "y_min": 0.0,
                                   "x_max": 10.0, "y_max": 10.0}}}},
]
_wd = WorldChoiceDialog(_fake_worlds)
assert _wd._list.count() == 2
_wd._list.setCurrentRow(1)
_wd._accept_world()
assert _wd.selected_world_dir == str(Path("/w/pB/w2"))
assert _wd.result() == _wd.DialogCode.Accepted
_wd.deleteLater()
_wd2 = WorldChoiceDialog(_fake_worlds)
_wd2._accept_empty()
assert _wd2.selected_world_dir is None
assert _wd2.result() == _wd2.DialogCode.Accepted
_wd2.deleteLater()

# Designer overlay: the world-limits rectangle is drawn only once an anchor
# exists, repositions with the fit, and hides on request.
_dmv = _DMV(cfg, MissionModel())
_dmv_corners = [[43.0995, 5.8994], [43.0995, 5.9006],
                [43.1005, 5.9006], [43.1005, 5.8994]]
_dmv.set_world_limits(_dmv_corners, "pA/w1")
assert not _dmv._world_rect.isVisible()          # no geo fit yet
_dmv.set_geo_fit(_GeoFit(tx=0.0, ty=0.0, lat0=43.1, lon0=5.9,
                         rms_m=0.0, n_pairs=0))
assert _dmv._world_rect.isVisible() and _dmv._world_marker.isVisible()
_dmv.set_world_limits(None)
assert not _dmv._world_rect.isVisible()
assert not _dmv._world_marker.isVisible()
_dmv.deleteLater()
print("world launch ok")

# --- Sea state (simulator current + waves) ---
# The operator's model (2026-10-08): a Current card (mean speed, from,
# variation level) and a Waves card (strength, from, period, crest, wakes),
# carried to the simulator as its own schedule format with plain keys -- a
# scenario file at launch (sea_schedule:=), a JSON command live. Changes
# over time are timeline segments (hold keyframes + per-keyframe ramp_s).
import json as _json_sea

from mcs.core.sea import (
    CurrentSetting,
    SeaCatalog,
    SeaChoice,
    SeaTimeline,
    Segment,
    WaveSetting,
    clock_text,
    compass_name,
    direction_text,
    find_presets_file,
    list_schedules,
    parse_direction,
    parse_readback,
    read_schedule,
)
from mcs.gui.dialogs.sea_state_dialog import SeaStateDialog
from mcs.gui.dialogs.sea_timeline_dialog import SeaTimelineDialog
from mcs.ros.launch_manager import companion_command as _companion

_cat_fb = SeaCatalog.load(None)
assert next(iter(_cat_fb.current)) == "none" and next(iter(_cat_fb.waves)) == "calm"
assert _cat_fb.source == "" and set(_cat_fb.variation) == {"steady", "natural", "strong"}
_cat_bad = SeaCatalog.load(Path(tempfile.mkdtemp()) / "missing.yaml")
assert _cat_bad.source == ""                       # never raises
_pf = find_presets_file(cfg.sea.presets_file)
_cat = SeaCatalog.load(_pf)
if _pf is not None and "current_variation" in _pf.read_text():   # simulator built
    assert _cat.source and _cat.description("variation", "natural")
    assert _cat.variation_text("natural").startswith("±")
    assert "[" not in _cat.description("current", "weak")      # no references shown
    _tp = [_cat.auto_tp(h) for h in (0.05, 0.1, 0.15, 0.25, 0.35, 0.6, 1.0)]
    assert all(b2 >= a2 for a2, b2 in itertools.pairwise(_tp))
    assert abs(_cat.auto_tp(_cat.wave_hs("smooth")) - _cat.number("waves", "smooth", "tp_s")) < 1e-9
assert compass_name(0) == "N" and compass_name(225) == "SW" and compass_name(359) == "N"
assert parse_direction("NE") == 45.0 and parse_direction("270") == 270.0
assert parse_direction("nonsense") is None
assert direction_text(0.0).startswith("from N (→ S")
assert clock_text(305) == "5:05" and clock_text(3725) == "1:02:05"
# Plain blocks: what the simulator's sea/presets.py resolves on its side.
_null = SeaChoice()
assert _null.is_null and _null.current.block() == {"preset": "none"}
assert _null.waves.block() == {"preset": "calm"}
_sea = SeaChoice(current=CurrentSetting(True, 0.3, 45.0, "natural"),
                 waves=WaveSetting(True, "slight", 0.2, 90.0, True, 3.0, "long", "frequent"),
                 seed=3)
assert not _sea.is_null
assert _sea.current.block() == {"speed_mps": 0.3, "from_deg": 45.0, "variation": "natural"}
assert _sea.waves.block() == {"preset": "slight", "from_deg": 90.0, "crest": "long",
                              "wakes": "frequent"}                # preset period kept
_cw = WaveSetting(True, "custom", 0.25, 10.0, True, 3.0, "short", "none").block()
assert _cw["hs_m"] == 0.25 and _cw["tp_s"] == "auto" and "preset" not in _cw
assert WaveSetting(True, "smooth", 0.2, 0.0, False, 4.5).block()["tp_s"] == 4.5
# A launch always carries its sea as a scenario file + the seed.
_sea_dir = Path(tempfile.mkdtemp())
_scfg = cfg.sea.__class__(schedules_dir=str(_sea_dir))
_f = _sea.write_scenario(_sea_dir)
assert _sea.launch_args() == [f"sea_schedule:={_f}", "sea_seed:=3"]
_doc = read_schedule(_f)
assert _doc["format"] == "blueboat_sea_schedule/1" and _doc["interpolation"] == "hold"
assert _doc["keyframes"][0]["current"]["variation"] == "natural"
assert list_schedules(_sea_dir) == []              # the launch scenario is not "saved"
_cmd = _json_sea.loads(_sea.command_json(12.0))
assert _cmd["ramp_s"] == 12.0 and _cmd["current"]["speed_mps"] == 0.3
assert _cmd["waves"]["crest"] == "long"
# World branch: sea args ride full_mission_launch.py, before the extras.
_wps = _WLP(simulation=True, gps_simulated=True, controller_type="PID",
            world_dir="/w/pA/w1", gps_deployed_target="/tmp/d.yaml", sea=_sea,
            extra_args={"with_mavros_shim": "false"})
_wcs = _wps.to_cli()
assert f"sea_schedule:={_f}" in _wcs and "sea_seed:=3" in _wcs
assert _wcs.index("sea_seed:=3") < _wcs.index("with_mavros_shim:=false")
assert _wcs[-1] == "with_mavros_shim:=false"
assert _companion(cfg, _wps) is None                # world mode: no companion
# Stock branch: Sim_launch.py gets no sea args; a companion carries them.
_sps = _WLP(simulation=True, controller_type="PID", sea=_sea)
assert not any(a.startswith("sea_") for a in _sps.to_cli())
_cc = _companion(cfg, _sps)
assert _cc[:4] == ["ros2", "launch", "blueboat_sss_sim", "sea_state_launch.py"]
assert "world_name:=ocean" in _cc and f"sea_schedule:={_f}" in _cc
# A null (or absent) choice still starts the companion -- it carries the
# simulator's catamaran hull in every run -- with no sea_ argument at all.
for _null in (SeaChoice(), None):
    _nc = _companion(cfg, _WLP(simulation=True, sea=_null))
    assert _nc == ["ros2", "launch", "blueboat_sss_sim", "sea_state_launch.py",
                   "world_name:=ocean"], _nc
assert _companion(cfg, _WLP(simulation=False, sea=_sea)) is None       # real
# Timeline: segments -> hold keyframes with per-keyframe ramp_s; an older
# linear timeline opens as segments whose change takes the whole gap.
_tl = SeaTimeline([Segment(0.0, 60.0, CurrentSetting(), WaveSetting()),
                   Segment(300.0, 90.0, CurrentSetting(True, 0.25, 0.0),
                           WaveSetting(True, "smooth", from_deg=90.0)),
                   Segment(900.0, 120.0, CurrentSetting(True, 0.5, 30.0, "strong"),
                           WaveSetting(True, "slight", from_deg=90.0))], "build")
_td = _tl.to_doc(seed=7)
assert [k["t_s"] for k in _td["keyframes"]] == [0.0, 300.0, 900.0]
assert "ramp_s" not in _td["keyframes"][0] and _td["keyframes"][2]["ramp_s"] == 120.0
assert SeaTimeline.from_doc(_td, _cat).to_doc(7) == _td      # exact round-trip
_old = {"format": "blueboat_sea_schedule/1", "interpolation": "linear", "keyframes": [
    {"t_s": 0, "current": {"preset": "weak", "from": "NE"}, "waves": {"preset": "rippled"}},
    {"t_s": 300, "current": {"preset": "moderate", "from": "NE"},
     "waves": {"hs_m": 0.3, "tp_s": 4.0, "events": {"rate_per_hour": 0}}}]}
_otl = SeaTimeline.from_doc(_old, _cat)
assert _otl.segments[1].start_s == 0.0 and _otl.segments[1].transition_s == 300.0
assert _otl.segments[0].current.active and _otl.segments[0].current.from_deg == 45.0
assert _otl.segments[1].waves.level == "custom" and _otl.segments[1].waves.hs_m == 0.3
assert not _otl.segments[1].waves.period_auto and _otl.segments[1].waves.wakes == "none"
_tlc = SeaChoice(timeline=_tl, seed=7)
assert not _tlc.is_null and "3 segments" in _tlc.summary(_cat)
assert _json_sea.loads(_tlc.command_json())["schedule"]["keyframes"][1]["ramp_s"] == 90.0
# Dialog, headless: defaults are null; a choice round-trips; a launch
# writes the scenario; a plan greys the cards out and replaces them.
_sd = SeaStateDialog(_cat, _scfg, None)
assert _sd.choice().is_null and not _sd.current_card.isChecked()
_sd.set_choice(_sea)
_c2 = _sd.choice()
assert _c2.current == _sea.current and _c2.waves == _sea.waves and _c2.seed == 3
_sd._accept()
assert _sd.choice().scenario_file and read_schedule(_sd.choice().scenario_file)
_sd.set_timeline(_tl)
assert not _sd.current_card.isEnabled() and _sd._clear_btn.isVisibleTo(_sd)
assert _sd.choice().timeline is _tl
_sd.set_timeline(None)
assert _sd.current_card.isEnabled() and _sd.choice().timeline is None
_sd.waves_card.level.setCurrentIndex(_sd.waves_card.level.findData("custom"))
assert _sd.waves_card.custom_hs.isVisibleTo(_sd.waves_card)
_sd.deleteLater()
_sdl = SeaStateDialog(_cat, _scfg, _sea, live=True)
_sdl._accept()                                     # live: no file written
assert _sdl.choice().scenario_file == "" and _sdl.ramp_s() == cfg.sea.ramp_s
_sdl.deleteLater()
# Timeline editor, headless: seeded from the basic choice, segments added,
# edited through the same cards, the strip draws blends.
_te = SeaTimelineDialog(_cat, _scfg, None, first=_sea, seed=3)
assert len(_te.timeline().segments) == 1 and _te.timeline().segments[0].current.speed_mps == 0.3
_te.add_segment()
assert len(_te.timeline().segments) == 2 and _te.timeline().sorted()[1].start_s == 300.0
_te._waves.setChecked(False)                       # edit the selected (2nd) segment
assert not _te.timeline().sorted()[1].waves.enabled
_ser = _te.strip.series("waves")
assert _ser[0][1] > 0.0 and _ser[-1][1] == 0.0     # waves ramp down at 5:00
_te.remove_selected()
assert len(_te.timeline().segments) == 1
_te.deleteLater()
# Readback parse (fields added after 2026-09 are optional).
_rb = parse_readback({"t_sim": 12.5, "current": {"preset": "custom", "label": "Custom",
                      "mean_speed_mps": 0.5, "from_deg": 90.0, "variation": "natural",
                      "instant": {"speed_mps": 0.47, "from_deg": 84.0}},
                      "waves": {"preset": "slight", "label": "Choppy (0.35 m)", "hs_m": 0.35,
                                "tp_s": 3.6, "from_deg": 45.0, "status": "active"},
                      "boat": {"roll_std_deg": 1.4, "pitch_std_deg": 1.1, "heave_std_m": 0.04},
                      "blend": 1.0,
                      "schedule": {"name": "x", "next_t_sim": 300.0, "next": "rough"},
                      "summary": "s"}, received_mono=1.0)
assert _rb is not None and _rb.current_instant_mps == 0.47
assert _rb.current_text == "0.47 m/s from E · mean 0.50 from E (natural)"
assert _rb.waves_text == "Choppy (0.35 m), every 3.6 s, from NE"
assert _rb.boat_text == "roll ±1.4°, pitch ±1.1°, heave ±4 cm"
assert "in 4:48" in _rb.next_change_text
_rb2 = parse_readback({"waves": {"label": "Light chop", "hs_m": 0.15, "tp_s": 2.8,
                                 "status": "active", "events_per_hour": 12,
                                 "event": {"hs_m": 0.14, "tp_s": 5.5,
                                           "from_deg": 70, "t_remaining_s": 18}},
                       "blend": 0.4})
assert _rb2.waves_text.startswith("Light chop 0.15 m, every 2.8 s")
assert "passing wake 0.14 m from ENE, 18 s left" in _rb2.waves_text
assert _rb2.boat_text == "—" and _rb2.next_change_text == "changing now (40 %)"
assert parse_readback({"boat": {"roll_std_deg": 0.0, "pitch_std_deg": 0.01,
                                "heave_std_m": 0.0}}).boat_text == "level and steady"
assert parse_readback("not json") is None
assert _rb.hull_model == ""                                   # older simulators
assert parse_readback({"hull": {"model": "catamaran", "active": True}}
                      ).hull_model == "catamaran"
print("sea state ok")

# --- Sea situation file (CR-03-3, 2026-11-16) ---
# One of the simulator's fitted schedule files (wind / yaw_moment blocks the
# cards do not offer) travels as is: sea_schedule:=<that file>, nothing
# written; live, its document as {"schedule": ...}. Without one: as before.
from mcs.core.sea import find_situations_dir, list_situations, situation_description

_sit_dir = Path(tempfile.mkdtemp())
_sit = _sit_dir / "field_matched.yaml"
_sit.write_text("# Sea situation `field_matched` (test copy).\n# second line\n"
                "format: blueboat_sea_schedule/1\nname: field_matched\nseed: 0\n"
                "interpolation: hold\nkeyframes:\n- t_s: 0.0\n  current: {preset: none}\n"
                "  wind: {speed_mps: 4.476, from_deg: 30.0}\n"
                "  yaw_moment: {std_nm: 0.9914, tau_s: 0.434}\n")
(_sit_dir / "not_a_schedule.yaml").write_text("format: something_else\n")
assert list_situations(_sit_dir) == [_sit] and list_situations("") == []
assert situation_description(_sit).startswith("Sea situation `field_matched`")
assert find_situations_dir(str(_sit_dir)) == _sit_dir
assert find_situations_dir(str(_sit_dir / "missing")) is None
assert SeaChoice().situation_file == "" and SeaChoice().is_null       # default unchanged
_sc = SeaChoice(seed=5, situation_file=str(_sit))
assert not _sc.is_null and _sc.summary() == "sea situation field_matched"
assert _sc.launch_args() == [f"sea_schedule:={_sit}", "sea_seed:=5"]
assert _sc.scenario_file == ""                                        # nothing written
_scmd = _json_sea.loads(_sc.command_json())
assert _scmd["t0"] == "now" and _scmd["schedule"]["keyframes"][0]["wind"]["speed_mps"] == 4.476
_scw = _WLP(simulation=True, controller_type="PID", world_dir="/w/pA/w1",
            gps_deployed_target="/tmp/d.yaml", sea=_sc).to_cli()
assert f"sea_schedule:={_sit}" in _scw and "sea_seed:=5" in _scw
assert f"sea_schedule:={_sit}" in _companion(cfg, _WLP(simulation=True, sea=_sc))
# Dialog, headless: "None" by default; a situation greys the cards and the
# plan out, round-trips, and a launch writes no scenario for it.
_sscfg = cfg.sea.__class__(schedules_dir=str(_sea_dir), situations_dir=str(_sit_dir))
_sds = SeaStateDialog(_cat, _sscfg, None)
assert _sds.situation_file() == "" and _sds.current_card.isEnabled()
assert _sds._situation.findData(str(_sit)) >= 0                       # listed
assert _sds._situation.findData(str(_sit_dir / "not_a_schedule.yaml")) < 0
_sds.set_situation(str(_sit))
assert not _sds.current_card.isEnabled() and not _sds._plan_btn.isEnabled()
_sds._accept()
_scd = _sds.choice()
assert _scd.situation_file == str(_sit) and _scd.scenario_file == ""
assert _scd.launch_args()[0] == f"sea_schedule:={_sit}"
_sds.set_situation("")
assert _sds.current_card.isEnabled() and _sds.choice().situation_file == ""
_sds.deleteLater()
_sdr = SeaStateDialog(_cat, _sscfg, _sc, live=True)                   # restored, live
assert _sdr.situation_file() == str(_sit)
_sdr.deleteLater()
print("sea situation ok")

# --- Plant thrust gain (CR-03-3, 2026-11-16) ---
# thrust_gain:=[r,l] rides full_mission_launch.py only (after the sonar
# arguments, before the extras); "" emits nothing; the empty world drops it.
from mcs.ros.launch_manager import drop_thrust_gain_without_world, parse_thrust_gain

assert parse_thrust_gain("") == "" and parse_thrust_gain("  ") == ""
assert parse_thrust_gain("[0.3805,0.6055]") == "[0.3805,0.6055]"
assert parse_thrust_gain("0.3805, 0.6055") == "[0.3805,0.6055]"
assert parse_thrust_gain("0.3805 0.6055") == "[0.3805,0.6055]"
for _bad in ("0.38", "[1,2,3]", "a,b", "0,0.5", "-1,1", "nan,1"):
    try:
        parse_thrust_gain(_bad)
        raise AssertionError(f"accepted {_bad!r}")
    except ValueError:
        pass
assert _WLP().thrust_gain == ""
_tgw = _WLP(simulation=True, controller_type="PID", world_dir="/w/pA/w1",
            gps_deployed_target="/tmp/d.yaml", sea=_sc, sonar_renderer="raycast",
            real_time_factor=0.1, thrust_gain="[0.3805,0.6055]",
            extra_args={"headless": "true"}).to_cli()
assert "thrust_gain:=[0.3805,0.6055]" in _tgw and _tgw[-1] == "headless:=true"
assert _tgw.index("real_time_factor:=0.100") < _tgw.index("thrust_gain:=[0.3805,0.6055]")
assert not any(a.startswith("thrust_gain") for a in _WLP(
    simulation=True, controller_type="PID", world_dir="/w/pA/w1",
    gps_deployed_target="/tmp/d.yaml").to_cli())
_tgs = _WLP(simulation=True, controller_type="PID", thrust_gain="[0.3805,0.6055]")
assert drop_thrust_gain_without_world(_tgs) and _tgs.thrust_gain == ""
assert not any(a.startswith("thrust_gain") for a in _tgs.to_cli())
_tgr = _WLP(thrust_gain="[0.3805,0.6055]")                            # real robot
assert not drop_thrust_gain_without_world(_tgr)
assert not any(a.startswith("thrust_gain") for a in _tgr.to_cli())
assert not drop_thrust_gain_without_world(_WLP(
    simulation=True, world_dir="/w", thrust_gain="[1,1]"))             # world: kept
print("thrust gain ok")

# --- Full window in offscreen mode, synthetic telemetry ---
from mcs.gui.main_window import MainWindow

w = MainWindow(cfg)  # RosManager connects, or degrades if rclpy is absent
# Construction must succeed in both regimes: with rclpy present
# RosManager connects, without it the app degrades GUI-only. Assert the
# flag is a real bool either way — `not available or True` was a
# tautology that could never fail.
assert w.ros.available in (True, False)

# Battery: nothing has arrived yet, so the row must say so rather than
# render a number. /mavros/battery exists only on the real boat.
w._on_tick(); app.processEvents()
assert w.store.robot.battery_pct is None
assert w.left_panel.robot_grid._values["Battery"].text() == "no data"

t0 = time.monotonic()
for i in range(200):
    tm = t0 + i * 0.05
    x, y, yaw = 0.1 * i, 0.05 * i, 0.01 * i
    w.bus.odom_received.emit(tm, [x, y, 0, 0, 0, yaw], [0.5, 0.1, 0, 0, 0, 0.02])
    w.bus.pinger_body_received.emit(tm, [3.0, 1.0, -2.0])
    w.bus.monitoring_received.emit(tm, [i*0.05, x, y, yaw, x+2, y+1, 0, 1.0, 1.2])
    w.bus.thruster_received.emit(tm, 1.0, 1.2)
    # GPS consistent with the local-ENU odom (world = EN about the origin
    # fix): on_gps pairs each fix with the concurrent odom pose.
    w.bus.gps_received.emit(tm, *local_en_to_latlon(x, y, 43.1, 5.9))
app.processEvents()

# --- Battery read-out (/mavros/battery, sensor_msgs/BatteryState) ---
# (2026-12-03, owner order) One number, the charge estimated from the VOLTAGE. The
# autopilot's percentage is a coulomb count since ITS boot (read 98 % on a pack at
# 13 %): stored, never shown.
_bt = time.monotonic()
w.bus.battery_received.emit(_bt, 15.62, 0.98)       # 3.905 V/cell
w._on_tick(); app.processEvents()
assert w.store.robot.battery_pct == 0.98 and w.store.robot.battery_v == 15.62
_batt_txt = w.left_panel.robot_grid._values["Battery"].text()
assert _batt_txt == "65 ± 10 %", _batt_txt
_batt_tip = w.left_panel.robot_grid._values["Battery"].toolTip()
assert "15.62 V" in _batt_tip and "Not the autopilot's %" in _batt_tip, _batt_tip
# A field the FCU does not report arrives as None and must not wipe the
# last good reading -- only the stamp advances.
w.bus.battery_received.emit(time.monotonic(), None, None)
w._on_tick(); app.processEvents()
assert w.store.robot.battery_pct == 0.98 and w.store.robot.battery_v == 15.62
# Thrust sag: the estimate follows the recent PEAK, so a sag under load does not
# turn the row red; the voltage now is in the tooltip.
w.bus.battery_received.emit(time.monotonic(), 13.0, 0.97)
w._on_tick(); app.processEvents()
assert w.store.robot.battery_v == 13.0 and w.store.robot.battery_v_peak == 15.62
assert w.left_panel.robot_grid._values["Battery"].text() == "65 ± 10 %"
assert "13.00 V" in w.left_panel.robot_grid._values["Battery"].toolTip()
from itertools import pairwise as _pairwise

from mcs.core import battery as _bat
from mcs.gui import theme
from mcs.gui.left_panel import _battery_text as _bat_txt
from mcs.models.store import RobotState as _RS

_bc = cfg.battery
assert _bc.cells == 4
_pw = _bat.PeakWindow(30.0)
assert _pw.add(0.0, 15.0) == 15.0 and _pw.add(10.0, 13.0) == 15.0
assert _pw.add(31.0, 13.5) == 13.5          # the 15.0 V sample left the window
assert _bat.percent(None, _bc) is None
assert _bat.percent(16.8, _bc) == 100.0 and _bat.percent(17.5, _bc) == 100.0
assert _bat.percent(13.2, _bc) == 0.0 and _bat.percent(12.0, _bc) == 0.0
assert abs(_bat.percent(4 * 3.83, _bc) - 50.0) < 1e-9
_p = [_bat.percent(v / 100.0, _bc) for v in range(1300, 1700, 5)]
assert all(a <= b for a, b in _pairwise(_p))         # monotonic in voltage
# The 2026-10-28 bag: the autopilot said 57 % at ~14.0 V resting -- nearly empty.
assert _bat.percent(14.0, _bc) < 10.0
# The ± : the voltage uncertainty through the curve, 5 % steps, wide where it is flat.
assert _bat.uncertainty(None, _bc) is None
assert _bat.uncertainty(15.3, _bc) == 10            # 3.83 V/cell, mid-curve
assert _bat.uncertainty(16.8, _bc) == 5             # full
assert _bat.uncertainty(14.0, _bc) == 5             # steep low end
assert _bat.text(52.0, _bat.LEVEL_OK, 10) == "50 ± 10 %"
assert _bat.text(8.0, _bat.LEVEL_CRITICAL, 5) == "10 ± 5 % RETURN"
assert _bat.level(50.0, _bc) == _bat.LEVEL_OK
assert _bat.level(20.0, _bc) == _bat.LEVEL_LOW
assert _bat.level(10.0, _bc) == _bat.LEVEL_CRITICAL
_now = time.monotonic()
assert _bat_txt(_RS(battery_v=16.0, battery_v_peak=16.0, battery_t=_now), _bc) == (
    "80 ± 10 %", theme.OK)
assert _bat_txt(_RS(battery_v=14.6, battery_v_peak=14.6, battery_t=_now), _bc)[1] == theme.WARN
_crit = _bat_txt(_RS(battery_v=13.2, battery_v_peak=14.0, battery_t=_now), _bc)
assert _crit[1] == theme.ERR and _crit[0].endswith("RETURN"), _crit
# A 98 % from the autopilot changes nothing: the estimate is the voltage's.
assert _bat_txt(_RS(battery_v=14.0, battery_v_peak=14.0, battery_pct=0.98,
                    battery_t=_now), _bc)[1] == theme.ERR
assert _bat_txt(_RS(battery_v=16.0, battery_v_peak=16.0,
                    battery_t=_now - 60.0), _bc)[1] == theme.TEXT_DIM
assert _bat_txt(_RS(), _bc)[0] == "no data"
# A percentage without a voltage is not a reading.
assert _bat_txt(_RS(battery_pct=0.98, battery_t=_now), _bc)[0] == "no data"
# The topic is registered for diagnostics purely by living in TopicsConfig.
assert cfg.topics.battery == "/mavros/battery"
assert cfg.topics.battery in cfg.diagnostics.warn_age_s
print("battery ok")

assert w.store.robot.has_odom
assert len(w.store.robot_track) == 200
assert w.store.pinger.seen and w.store.pinger.world is not None
assert w.store.pinger.distance_m is not None
d = w.store.active_target_distance()
print(f"store ok (pinger world={w.store.pinger.world}, robot travelled={w.store.robot.travelled_m:.2f} m)")

# manual target flow
w.store.mission.launch_running = True
w.store.mission.controller_type = "LoS"
w.store.mission.manual_target = (15.0, 5.0)
from mcs.models.store import TargetMode

assert w.store.mission.target_mode is TargetMode.MANUAL
assert w.store.active_target_world() == (15.0, 5.0)

# tick everything a few times (repaints offscreen)
for _ in range(5):
    w._on_tick()
    app.processEvents()

stats = w.store.statistics(0.0, 100.0)
assert stats.travelled_m > 0 and stats.max_speed > 0
print(f"stats ok ({stats})")

# --- N4: the pinger world position is anchored, not re-derived ---
# It is computed ONLY inside the pinger callback, with the pose concurrent
# with that message. Composing a stale body vector with each new odom pose
# made the marker trail the robot around the map.
_pa_t = t0 + 100.0
_pa_pose_a = (40.0, 20.0, 0.3)
w.bus.odom_received.emit(_pa_t, [_pa_pose_a[0], _pa_pose_a[1], 0, 0, 0,
                                 _pa_pose_a[2]], [0.0, 0.0, 0, 0, 0, 0.0])
w.bus.pinger_body_received.emit(_pa_t, [6.0, -2.0, -3.0])
_pa_anchored = w.store.pinger.world
assert _pa_anchored is not None

# Robot drives on; no new pinger message arrives.
for _i in range(1, 21):
    _pa_t += 0.05
    w.bus.odom_received.emit(
        _pa_t, [_pa_pose_a[0] + 0.4 * _i, _pa_pose_a[1] + 0.3 * _i, 0, 0, 0,
                _pa_pose_a[2] + 0.02 * _i], [0.5, 0.0, 0, 0, 0, 0.02])
    assert w.store.pinger.world == _pa_anchored, (
        _pa_anchored, w.store.pinger.world)
app.processEvents()

# Non-vacuous: the robot moved far enough (and turned enough) that a
# re-anchored marker would have visibly dragged along with it.
_pa_r = w.store.robot
_pa_c, _pa_s = math.cos(_pa_r.yaw), math.sin(_pa_r.yaw)
_pa_dragged = (_pa_r.x + _pa_c * 6.0 - _pa_s * -2.0,
               _pa_r.y + _pa_s * 6.0 + _pa_c * -2.0)
assert math.hypot(_pa_dragged[0] - _pa_anchored[0],
                  _pa_dragged[1] - _pa_anchored[1]) > 5.0

# A fresh pinger message is the only thing that moves it.
w.bus.pinger_body_received.emit(_pa_t, [6.0, -2.0, -3.0])
assert w.store.pinger.world != _pa_anchored
assert math.hypot(w.store.pinger.world[0] - _pa_dragged[0],
                  w.store.pinger.world[1] - _pa_dragged[1]) < 1e-9
print("pinger anchor ok")

# timeline slider behaviour
w.right_panel.slider.set_maximum(120.0, keep_high_at_end=True)
assert w.right_panel.slider.high_at_end()
w.right_panel.slider.set_values(10.0, 60.0)
assert not w.right_panel.slider.high_at_end()

# map modes
from mcs.gui.map.map_view import MapMode

w.map_view.set_mode(MapMode.MANUAL_TARGET)
got = []
w.map_view.target_clicked.connect(lambda x, y: got.append((x, y)))
w._on_target_clicked(12.0, -4.0)
assert w.store.mission.manual_target == (12.0, -4.0)

# --- Map frame: one GPS/ENU scene, gated on the anchor, exact inverses ---
# The scene is local east/north metres about the latched GPS origin (pure
# translation EN = world + t); every mouse position comes back through the
# exact inverse. Nothing is drawn — and manual-target clicks are refused —
# until the anchor exists; in simulation the identity anchor draws at once.
from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QMouseEvent

from mcs.core.geo import GeoReferencer

_mv = w.map_view
_saved_geo = w.store.geo
_saved_publish = w.commands.publish_manual_target
_pub: list[tuple[float, float]] = []
_seen: list[str] = []
w.commands.publish_manual_target = lambda x, y: _pub.append((x, y))
_mv.point_inspected.connect(_seen.append)

def _click(px: int, py: int):
    """Dispatch a real left press at a viewport pixel; return its scene point."""
    _mv.mousePressEvent(QMouseEvent(
        QEvent.Type.MouseButtonPress, QPointF(px, py), QPointF(px, py),
        Qt.MouseButton.LeftButton, Qt.MouseButton.LeftButton,
        Qt.KeyboardModifier.NoModifier))
    return _mv.mapToScene(QPoint(px, py))

try:
    _c = _mv.viewport().rect().center()
    _px, _py = _c.x() + 37, _c.y() + 23

    # 0. pre-anchor gating: real water, no fit -> nothing drawn, clicks refused
    w.store.geo = GeoReferencer(cfg.geo)   # no pairs yet
    assert not w.store.mission.simulation
    assert not w.store.map_frame_ready()
    _mv.refresh()
    assert not _mv._waiting_label.isHidden()
    for _item in (_mv.robot_item, _mv.robot_track, _mv.mission_path,
                  _mv.pinger_marker, _mv.manual_marker, _mv.target_line):
        assert not _item.isVisible(), _item
    _mv.set_mode(MapMode.MANUAL_TARGET)
    _pub.clear(); _seen.clear()
    _click(_px, _py)
    assert not _pub, "click must be refused without a GPS anchor"
    assert _seen and "waiting for GPS" in _seen[-1], _seen

    # 0b. simulation: identity anchor, draws immediately (the F8 regression)
    w.store.mission.simulation = True
    assert w.store.map_frame_ready()
    _mv.refresh()
    assert _mv._waiting_label.isHidden()
    assert _mv.robot_item.isVisible()
    _mv.set_mode(MapMode.MANUAL_TARGET)
    _pub.clear()
    _scene = _click(_px, _py)
    assert _pub and _pub[-1] == (_scene.x(), _scene.y()), (_pub, _scene)

    # 0c. GPS-simulated run: the full anchor gate applies even in simulation
    w.store.mission.gps_simulated = True
    w.store.geo = GeoReferencer(cfg.geo)
    assert not w.store.map_frame_ready(), "gps-sim must wait for the anchor"
    _mv.refresh()
    assert not _mv._waiting_label.isHidden()
    _mv.set_mode(MapMode.MANUAL_TARGET)
    _pub.clear()
    _click(_px, _py)
    assert not _pub, "click must be refused before the simulated anchor"
    # Simulated fixes anchor the frame — no motion required.
    _t0c = time.monotonic() + 500.0
    for _i in range(cfg.geo.min_pairs + 1):
        _t0c += 0.2
        w.bus.odom_received.emit(_t0c, [0.2 * _i, 0.1 * _i, 0, 0, 0, 0],
                                 [0, 0, 0, 0, 0, 0])
        w.bus.gps_received.emit(
            _t0c, *local_en_to_latlon(0.2 * _i, 0.1 * _i, 43.25, 5.85))
    assert w.store.geo.is_valid and w.store.map_frame_ready()
    _mv.refresh()
    assert _mv._waiting_label.isHidden() and _mv.robot_item.isVisible()
    _mv.set_mode(MapMode.MANUAL_TARGET)
    _pub.clear()
    _scene = _click(_px, _py)
    assert _pub, "anchored gps-sim click must publish"
    _bk = _mv._to_scene(*_pub[-1])
    assert math.hypot(_bk[0] - _scene.x(), _bk[1] - _scene.y()) < 1e-6
    w.store.mission.simulation = False
    w.store.mission.gps_simulated = False

    # -- anchored fit (t = (37, -23)): the scene is EN about (lat0, lon0)
    w.store.geo = geo
    assert w.store.map_frame_ready()
    _mv.refresh()
    assert _mv.north_up and _mv._waiting_label.isHidden()

    # scene <-> world: exact round trip, and scene = world + t (non-vacuous)
    for _p in ((0.0, 0.0), (13.5, -7.25), (-40.0, 60.0)):
        _sp = _mv._to_scene(*_p)
        assert abs(_sp[0] - (_p[0] + geo.fit.tx)) < 1e-9
        assert abs(_sp[1] - (_p[1] + geo.fit.ty)) < 1e-9
        _rt = _mv._to_world(*_sp)
        assert math.hypot(_rt[0] - _p[0], _rt[1] - _p[1]) < 1e-9, (_p, _rt)

    # 1. publish path: what reaches CommandCenter must be WORLD
    _mv.set_mode(MapMode.MANUAL_TARGET)
    _pub.clear()
    _scene = _click(_px, _py)
    assert _pub, "manual target click published nothing"
    _sent = _pub[-1]
    _back = _mv._to_scene(*_sent)
    assert math.hypot(_back[0] - _scene.x(), _back[1] - _scene.y()) < 1e-6, (_sent, _scene)
    # non-vacuous: publishing the scene point verbatim is the bug being guarded
    assert math.hypot(_sent[0] - _scene.x(), _sent[1] - _scene.y()) > 1.0, _sent
    assert w.store.mission.manual_target == _sent
    _mk = _mv.manual_marker.scene_pos()   # crosshair stays where it was clicked
    assert math.hypot(_mk[0] - _scene.x(), _mk[1] - _scene.y()) < 1e-6, (_mk, _scene)
    _mv._refresh_manual_target()          # and survives a repaint tick
    _mk = _mv.manual_marker.scene_pos()
    assert math.hypot(_mk[0] - _scene.x(), _mk[1] - _scene.y()) < 1e-6, _mk

    # 2. inspector: world read-out, GPS from the world point, distance to robot
    _r = w.store.robot
    _rs = _mv._to_scene(_r.x, _r.y)
    assert math.hypot(_rs[0] - _r.x, _rs[1] - _r.y) > 1.0, "fit too weak to be a test"
    _seen.clear()
    _mv._inspect_point(QPointF(*_rs))
    _lat, _lon = geo.fit.world_to_latlon(_r.x, _r.y)
    assert f"world ({_r.x:+.2f}, {_r.y:+.2f}) m" in _seen[-1], _seen[-1]
    assert f"GPS {_lat:.6f}°, {_lon:.6f}°" in _seen[-1], _seen[-1]
    assert "robot ↔ point 0.00 m" in _seen[-1], _seen[-1]

    # 3. measure: distance is rigid-invariant, endpoints are reported in world
    _mv.set_mode(MapMode.MEASURE)
    _a, _b = QPointF(4.0, -2.0), QPointF(19.0, 11.5)
    _seen.clear()
    _mv._handle_measure_click(_a)
    _mv._handle_measure_click(_b)
    _d = math.hypot(_b.x() - _a.x(), _b.y() - _a.y())
    _aw = _mv._to_world(_a.x(), _a.y())
    _bw = _mv._to_world(_b.x(), _b.y())
    assert abs(math.hypot(_bw[0] - _aw[0], _bw[1] - _aw[1]) - _d) < 1e-9
    _want = (f"measure: {_d:.2f} m   |   A ({_aw[0]:+.2f}, {_aw[1]:+.2f})"
             f"   B ({_bw[0]:+.2f}, {_bw[1]:+.2f})")
    _scene_text = (f"measure: {_d:.2f} m   |   A ({_a.x():+.2f}, {_a.y():+.2f})"
                   f"   B ({_b.x():+.2f}, {_b.y():+.2f})")
    assert _seen[-1] == _want, (_seen[-1], _want)
    assert _want != _scene_text        # non-vacuous
    _mv.set_mode(MapMode.NORMAL)

    # 4. center_on_robot: world in, scene out (the mirror-image defect)
    _mv.center_on_robot()
    assert _mv._did_initial_center
    _ctr = _mv.mapToScene(_mv.viewport().rect().center())
    _tol = 2.0 / max(_mv._px_per_m(), 1e-9)   # centerOn scrolls to whole pixels
    assert math.hypot(_ctr.x() - _rs[0], _ctr.y() - _rs[1]) <= _tol, (_ctr, _rs)

    # 5. glyph heading: compass first, else the ABSOLUTE ENU odom yaw, with
    # no frame correction in between (the old theta machinery is gone).
    _saved_ch = w.store.robot.compass_heading
    w.store.robot.compass_heading = None
    assert abs(_mv._scene_heading(0.0) - w.store.robot.yaw) < 1e-12
    w.store.robot.compass_heading = 1.234
    assert abs(_mv._scene_heading(0.0) - 1.234) < 1e-12
    w.store.robot.compass_heading = _saved_ch
finally:
    w.commands.publish_manual_target = _saved_publish
    _mv.point_inspected.disconnect(_seen.append)
    _mv.set_mode(MapMode.NORMAL)
    w.store.mission.simulation = False
    w.store.mission.gps_simulated = False
    w.store.geo = _saved_geo
    _mv.refresh()
print("map frame ok")

# --- N2: [0.0, 0.0] on /blueboat/manual_target is a handover sentinel ---
# master_control reads it as "resume the original mission", never as a
# coordinate, so a genuine origin click is nudged and only Continue Original
# Mission may emit the literal pair. The recorder replaces the bridge NODE
# rather than CommandCenter, because publish_manual_target and
# resume_original_mission reach it by independent paths - and because that
# makes this block behave identically with and without a sourced ROS.
class _RecordingNode:
    def __init__(self):
        self.targets: list[tuple[float, float]] = []

    def publish_manual_target(self, x: float, y: float) -> None:
        self.targets.append((float(x), float(y)))


_sent_node = _RecordingNode()
_saved_node = w.ros.node
w.ros.node = _sent_node          # restored below: w.close() destroys the node
try:
    w._on_target_clicked(0.0, 0.0)
    assert _sent_node.targets[-1] == (1e-3, 0.0), _sent_node.targets[-1]
    assert w.store.mission.manual_target == (1e-3, 0.0)

    w._on_target_clicked(8.0, -3.0)
    assert _sent_node.targets[-1] == (8.0, -3.0)

    # One-shot arming: disarming restores NORMAL, publishes nothing, and
    # leaves the target set. Clearing belongs to Continue Original Mission.
    _n_before = len(_sent_node.targets)
    w._on_manual_mode(True)
    w._on_manual_mode(False)
    assert len(_sent_node.targets) == _n_before, "arming must publish nothing"
    assert w.store.mission.manual_target == (8.0, -3.0)

    # No click path has produced the literal sentinel...
    assert (0.0, 0.0) not in _sent_node.targets
    # ...and Continue Original Mission is the one thing that does.
    w._on_continue_mission()
    assert _sent_node.targets[-1] == (0.0, 0.0)
    assert _sent_node.targets.count((0.0, 0.0)) == 1
    assert w.store.mission.manual_target is None
finally:
    w.ros.node = _saved_node
print("sentinel ok")

# --- Per-launch georeference reset (+ sim-GPS mission flag lifecycle) ---
# Every launch restarts the control stack with a NEW world origin, so the
# anchor must start fresh — inheriting the previous run's pair window would
# blend two frames (the latent stale-anchor bug).
from mcs.core.geo import GeoReferencer as _GR
from mcs.ros.launch_manager import LaunchParameters as _LP

for _round in range(2):
    _t4 = time.monotonic() + 1000.0 + 100.0 * _round
    for _i in range(cfg.geo.min_pairs + 1):
        _t4 += 0.2
        w.bus.odom_received.emit(_t4, [1.0 * _i, 0.5 * _i, 0, 0, 0, 0],
                                 [0, 0, 0, 0, 0, 0])
        w.bus.gps_received.emit(
            _t4, *local_en_to_latlon(1.0 * _i, 0.5 * _i, 43.3, 5.7))
    assert w.store.geo.is_valid, "setup: anchor should be valid pre-launch"
    w._on_mission_launched(_LP(simulation=True, controller_type="MPC",
                               trajectory="circle"))
    assert w.store.geo.fit is None, "launch must reset the georeference"
    assert isinstance(w.store.geo, _GR)
    assert not w.store.mission.gps_simulated
w.store.mission.gps_simulated = True
w._on_launch_state("idle")
assert not w.store.mission.gps_simulated
assert not w.store.mission.launch_running
print("georef reset ok")

# --- The Pattern Designer never adopts the station's live georeference ---
# Regression: _active_fit() used to prefer store.geo.fit whenever the app
# held a GPS lock, silently replacing the mission's own anchor with the
# boat's launch point. Everything geographic then translated by the distance
# between the two (the "every path is shifted" symptom), and saving re-wrote
# geo_anchor from it, corrupting the file on disk. The window is built here
# against a store with a VALID live fit — the exact condition that used to
# break it.
from mcs.designer.designer_window import DesignerWindow

_dsn_win_dir = Path(tempfile.mkdtemp())
# A live fit anchored far from the design site: 43.1/5.9 vs 33.66/130.65 is
# most of the planet, so a leak could not pass as rounding.
w.store.reset_georeference()
_t_live = time.monotonic()
for i in range(20):
    _tm = _t_live + i * 0.05
    w.bus.odom_received.emit(_tm, [0.0, 0.0, 0, 0, 0, 0.0], [0, 0, 0, 0, 0, 0])
    w.bus.gps_received.emit(_tm, *local_en_to_latlon(0.0, 0.0, 43.1, 5.9))
app.processEvents()
assert w.store.geo.is_valid, "the regression condition itself must hold"

_dw = DesignerWindow(cfg, w.store)
_dw._dir = _dsn_win_dir   # keep the real library out of the way
try:
    # 1. A fresh window is un-anchored despite the valid live fit.
    assert _dw._manual_fit is None
    assert _dw._active_fit() is None
    assert "none" in _dw._anchor_label.text()
    # ... so a non-GPS mission still reaches the Align-to-Start offer, whose
    # whole guard is `_active_fit() is None`.
    assert not _dw._sat_box.isEnabled()

    # 2. An explicit anchor is the one in force, and stays in force.
    _dw._set_anchor(_GeoFit(tx=0.0, ty=0.0, lat0=33.660196,
                                lon0=130.657780, rms_m=0.0, n_pairs=0),
                    "typed")
    _fit = _dw._active_fit()
    assert (_fit.lat0, _fit.lon0) == (33.660196, 130.657780), _fit
    assert "33.660196" in _dw._anchor_label.text()
    # More live fixes must not move it (the old code re-latched every 250 ms
    # AND crept with each refit of the rolling window).
    for i in range(20):
        _tm = time.monotonic() + i * 0.05
        w.bus.odom_received.emit(_tm, [5.0, 5.0, 0, 0, 0, 0.0], [0]*6)
        w.bus.gps_received.emit(_tm, *local_en_to_latlon(5.0, 5.0, 43.1, 5.9))
    app.processEvents()
    assert _dw._active_fit().lat0 == 33.660196

    # 3. Saving writes THAT anchor, not a live-derived one.
    _dw.model.add_waypoint(0.0, 0.0)
    _dw.model.add_waypoint(20.0, 0.0)
    _dw._write("anchor_test")
    _saved = _yaml.safe_load(
        io_yaml.runtime_path(_dsn_win_dir, "anchor_test").read_text())
    assert _saved["geo_anchor"]["lat0"] == 33.660196, _saved["geo_anchor"]
    assert _saved["geo_anchor"]["lon0"] == 130.657780

    # 4. The anchor is a property of the mission: New clears it, so the next
    # mission cannot inherit an origin it was never drawn at.
    _dw._dirty = False
    _dw._file_new()
    assert _dw._manual_fit is None and _dw._active_fit() is None

    # 5. The robot snapshot is one-off and explicit. It reads the CURRENT fix.
    _dw._set_gps_origin_from_robot()
    _rf = _dw._active_fit()
    assert _rf is not None and "robot" in _dw._anchor_label.text()
    assert abs(_rf.lat0 - w.store.robot.lat) < 1e-9
    assert abs(_rf.lon0 - w.store.robot.lon) < 1e-9
    # ... and it does not track the boat afterwards.
    _lat_before = _rf.lat0
    for i in range(20):
        _tm = time.monotonic() + i * 0.05
        w.bus.gps_received.emit(_tm, *local_en_to_latlon(500.0, 500.0, 43.1, 5.9))
    app.processEvents()
    assert _dw._active_fit().lat0 == _lat_before
    # With no fix at all it refuses rather than anchoring on nothing — and
    # says so, instead of failing silently. The modal is stubbed because an
    # offscreen QMessageBox still blocks on input.
    from PySide6.QtWidgets import QMessageBox as _QMB

    _warned = []
    _real_warning = _QMB.warning
    _QMB.warning = staticmethod(lambda *a, **k: _warned.append(a))
    try:
        _no_gps = DesignerWindow(cfg, None)
        try:
            _no_gps._set_gps_origin_from_robot()
            assert _no_gps._active_fit() is None
            assert len(_warned) == 1, "the refusal must be reported"
        finally:
            _no_gps._dirty = False
            _no_gps.close()
    finally:
        _QMB.warning = _real_warning

    # 6. No live overlay is drawn in the designer at all.
    assert not hasattr(_dw.map, "robot_item")
    assert not hasattr(_dw.map, "pinger_marker")
    assert not hasattr(_dw.map, "refresh_overlays")
    assert not hasattr(_dw, "_refresh_overlays")
finally:
    _dw._dirty = False
    _dw.close()
    shutil.rmtree(_dsn_win_dir, ignore_errors=True)
print("designer anchor ok")

# --- N1 / root CM-15: 'default' is published and confirmed BEFORE any kill ---
# Terminating the launch first can leave the motors in override. The sequence
# is asserted by ORDER, not by completion: one shared event log is written by
# both the publish stub and the terminate stub. Own bus + own stubs, so this
# block is independent of the live window and of whether rclpy is present.
from mcs.core.signals import SignalBus
from mcs.ros.command_center import CommandCenter

_es_events: list[tuple] = []


class _StubNode:
    matched = 1

    def input_str_subscriber_count(self) -> int:
        return self.matched

    def publish_input_str(self, command: str) -> None:
        _es_events.append(("publish", command))


class _StubRos:
    def __init__(self, node):
        self.node = node


class _StubLauncher:
    def stop(self) -> None:
        _es_events.append(("terminate",))


def _pump(predicate, timeout_s: float) -> bool:
    """Advance the Qt event loop until *predicate* holds (QTimer-driven)."""
    _end = time.monotonic() + timeout_s
    while time.monotonic() < _end and not predicate():
        app.processEvents()
        time.sleep(0.005)
    app.processEvents()
    return predicate()


_es_cfg = AppConfig()
_es_cfg.estop_confirm_timeout_s = 0.30
_es_cfg.shutdown_confirm_timeout_s = 0.30
_es_cfg.estop_flush_delay_s = 0.05
_es_cfg.guardian.manual_confirm_timeout_s = 0.30
_es_node = _StubNode()
_es_ros = _StubRos(_es_node)
_es_bus = SignalBus()
_es_done: list[int] = []
_es_states: list[str] = []
_es_bus.shutdown_sequence_finished.connect(lambda: _es_done.append(1))
_es_bus.estop_state_changed.connect(_es_states.append)
_es_unconf: list[str] = []
_es_bus.shutdown_unconfirmed.connect(_es_unconf.append)
_es_cc = CommandCenter(_es_cfg, _es_bus, _es_ros, _StubLauncher())

# --- E-STOP: 'stop', an ack, and NOTHING else -----------------------------
# The panic button cuts the motors. It must not change the parameter mode and
# must not end the mission: those are two further, separate operator actions.
_es_events.clear(); _es_states.clear()
_es_cc.emergency_stop()
assert _es_events == [("publish", "stop")], _es_events
assert _es_states == ["estop"], _es_states
# controller_ready going False is robot_interface latching the stop.
_es_bus.controller_ready_received.emit(0.0, True)          # not an ack
assert _es_states == ["estop"], _es_states
_es_bus.controller_ready_received.emit(0.0, False)
assert _es_states == ["estop", "estop-confirmed"], _es_states
assert _es_events == [("publish", "stop")], _es_events     # nothing terminated
assert not _es_done, "E-STOP must not run the shutdown sequence"

# No ack ever: the operator is told, and still nothing is killed.
_es_events.clear(); _es_states.clear()
_es_cc.emergency_stop()
assert _pump(lambda: "estop-timeout" in _es_states, 3.0), _es_states
assert _es_events == [("publish", "stop")], _es_events

# The Default/Override label must not move on an E-STOP: 'stop' is not a mode.
_before_toggle = _es_cc.next_mode_command
_es_cc.emergency_stop()
_es_bus.controller_ready_received.emit(0.0, False)
assert _es_cc.next_mode_command == _before_toggle

# --- E-STOP + Stop Override: 'stop' THEN 'default', still no terminate ----
_es_events.clear(); _es_states.clear(); _es_done.clear()
_es_cc.stop_override()
assert _es_events == [("publish", "stop"), ("publish", "default")], _es_events
_es_bus.param_mode_received.emit(0.0, "override")          # wrong mode
assert ("terminate",) not in _es_events, _es_events
_es_bus.param_mode_received.emit(0.0, "default")           # the real transition
assert _es_events == [("publish", "stop"), ("publish", "default")], _es_events
assert len(_es_done) == 1
assert _es_states[-1] == "idle", _es_states   # the status label clears itself

# --- Only Stop Mission and App Exit terminate -----------------------------
for _door in (_es_cc.safe_stop_mission, _es_cc.safe_app_exit):
    _es_events.clear(); _es_done.clear()
    _es_bus.param_mode_received.emit(0.0, "override")      # leave a mode to move from
    _door()
    assert _es_events == [("publish", "default")], (_door, _es_events)
    _es_bus.param_mode_received.emit(0.0, "default")
    assert _es_events == [("publish", "default"), ("terminate",)], _door
    assert len(_es_done) == 1

# --- param_set's 1 Hz heartbeat must not impersonate an acknowledgement ---
# A repeat of a mode the boat was ALREADY in proves nothing about this command.
# The sequence therefore requires a transition, and reports the already-safe
# case as its own confirmation level instead of pretending an echo arrived.
_es_events.clear(); _es_done.clear(); _es_states.clear()
_es_bus.param_mode_received.emit(0.0, "default")           # heartbeat, pre-publish
_es_cc.safe_stop_mission()
assert _es_states[:2] == ["publishing", "already-default"], _es_states
assert _es_events == [("publish", "default")], _es_events  # not killed yet
assert _pump(lambda: bool(_es_done), 3.0), "already-default path never finished"
assert _es_events == [("publish", "default"), ("terminate",)], _es_events

# Boat in override, heartbeat repeating override: no false confirmation, the
# timeout path republishes ONCE at T/2, and then NOTHING is terminated until the
# operator chooses (2026-10-23: a launch killed while param_set is still
# writing leaves the thrusters on passthrough). "Wait again" republishes and
# waits; "Terminate anyway" flushes and terminates.
_es_events.clear(); _es_done.clear(); _es_unconf.clear(); _es_states.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
_es_bus.param_mode_received.emit(0.0, "override")          # heartbeat, mid-flight
assert _es_events == [("publish", "default")], _es_events
assert _pump(lambda: bool(_es_unconf), 3.0), "no operator question on timeout"
assert _es_unconf == ["Stop Mission"] and _es_states[-1] == "unconfirmed", _es_states
assert _es_events == [("publish", "default"), ("publish", "default")], _es_events
_pump(lambda: False, 0.5)                                 # no silent terminate
assert ("terminate",) not in _es_events and not _es_done, _es_events
_es_cc.shutdown_retry()
assert _es_events[-1] == ("publish", "default"), _es_events
assert _pump(lambda: len(_es_unconf) == 2, 3.0), "retry never timed out again"
assert ("terminate",) not in _es_events, _es_events
_es_cc.shutdown_force()
assert _pump(lambda: bool(_es_done), 3.0), "force never finished"
assert _es_events[-1] == ("terminate",) and _es_events.count(("terminate",)) == 1
_es_cc.shutdown_force(); _es_cc.shutdown_retry()          # stale answers: no-ops
assert _es_events.count(("terminate",)) == 1, _es_events

# A late echo while the operator is being asked still confirms.
_es_events.clear(); _es_done.clear(); _es_unconf.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
assert _pump(lambda: bool(_es_unconf), 3.0)
_es_bus.param_mode_received.emit(0.0, "default")
assert _es_events[-1] == ("terminate",) and len(_es_done) == 1, _es_events

# Stop Override (non-terminating) keeps the plain flush fallback: no question.
_es_events.clear(); _es_done.clear(); _es_unconf.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_shutdown(terminate_nodes=False, reason="test-weak-timeout")
assert _pump(lambda: bool(_es_done), 3.0) and not _es_unconf
assert ("terminate",) not in _es_events, _es_events

# --- Guardian OFF -> 'default' confirmed -> 'manual' -> MANUAL -> terminate --
# Only after a confirmed guardian OFF, only after the 'default' transition,
# never when the autopilot already reads MANUAL, and never after "Keep ON".
_es_events.clear(); _es_done.clear()
_es_bus.mavros_state_received.emit(0.0, True, False, "HOLD")
_es_cc._restore_manual = True       # what a successful guardian_off_and_disarm sets
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
assert _es_events == [("publish", "default")], _es_events
_es_bus.param_mode_received.emit(0.0, "default")
assert _es_events == [("publish", "default"), ("publish", "manual")], _es_events
assert not _es_done                                       # waits for MANUAL
_es_bus.mavros_state_received.emit(0.0, True, False, "MANUAL")
assert _pump(lambda: bool(_es_done), 3.0)
assert _es_events[-1] == ("terminate",) and not _es_cc._restore_manual
# MANUAL never reported: bounded, then terminate anyway.
_es_events.clear(); _es_done.clear()
_es_bus.mavros_state_received.emit(0.0, True, False, "RTL")
_es_cc._restore_manual = True
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
_es_bus.param_mode_received.emit(0.0, "default")
assert _pump(lambda: bool(_es_done), 3.0)
assert _es_events == [("publish", "default"), ("publish", "manual"),
                      ("terminate",)], _es_events
# Already MANUAL: nothing extra published.
_es_events.clear(); _es_done.clear()
_es_bus.mavros_state_received.emit(0.0, True, False, "MANUAL")
_es_cc._restore_manual = True
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
_es_bus.param_mode_received.emit(0.0, "default")
assert _es_events == [("publish", "default"), ("terminate",)], _es_events
# Keep ON (no guardian OFF): never 'manual', whatever the mode.
_es_events.clear(); _es_done.clear()
_es_bus.mavros_state_received.emit(0.0, True, False, "RTL")
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_stop_mission()
_es_bus.param_mode_received.emit(0.0, "default")
assert _es_events == [("publish", "default"), ("terminate",)], _es_events
_es_bus.mavros_state_received.emit(0.0, True, False, "MANUAL")

# --- A stronger request supersedes a weaker one in flight -----------------
# Stop Override is confirming when the operator decides to end the mission:
# the launch must still be terminated, not silently swallowed.
_es_events.clear(); _es_done.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_shutdown(terminate_nodes=False, reason="test-weak")
_es_cc.safe_shutdown(terminate_nodes=True, reason="test-strong")
_es_bus.param_mode_received.emit(0.0, "default")
assert ("terminate",) in _es_events, _es_events
# ...and never the other way round.
_es_events.clear(); _es_done.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_shutdown(terminate_nodes=True, reason="test-strong")
_es_cc.safe_shutdown(terminate_nodes=False, reason="test-weak")
_es_bus.param_mode_received.emit(0.0, "default")
assert ("terminate",) in _es_events, _es_events

# --- A warned-about empty graph does not skip the publish or the ordering --
_es_node.matched = 0
_es_events.clear(); _es_done.clear()
_es_bus.param_mode_received.emit(0.0, "override")
_es_cc.safe_shutdown(terminate_nodes=True, reason="test-unmatched")
assert _es_events == [("publish", "default")], _es_events
assert _pump(lambda: bool(_es_unconf), 3.0)
_es_cc.shutdown_force()
assert _pump(lambda: bool(_es_done), 3.0)
assert _es_events[-1] == ("terminate",)
_es_node.matched = 1

# --- Simulation: no robot_interface, no param_set, so no ack can arrive ----
_es_cc.set_simulation_mode(True)
_es_events.clear(); _es_states.clear(); _es_done.clear()
_es_cc.emergency_stop()
assert _es_events == [("publish", "stop")], _es_events
assert _es_states == ["estop-sim"], _es_states
_es_events.clear(); _es_states.clear(); _es_done.clear()
_es_cc.safe_stop_mission()
assert _pump(lambda: bool(_es_done), 3.0)
assert _es_events == [("publish", "default"), ("terminate",)], _es_events
_es_cc.set_simulation_mode(False)

# --- Degraded mode (no ROS): nothing published, launch still torn down -----
# Application exit must not be able to hang on a missing ROS layer.
_es_ros.node = None
_es_events.clear(); _es_done.clear()
_es_cc.safe_shutdown(terminate_nodes=True, reason="test-degraded")
assert _es_events == [("terminate",)], _es_events
assert len(_es_done) == 1
_es_events.clear()
_es_cc.emergency_stop()
assert _es_events == [], _es_events
_es_ros.node = _es_node
print("safe shutdown ok")

# --- Path preview: one failed /path_request must never be terminal ---
# The preview used to have exactly one shot: a failure (or a request left
# hanging by a dying path_generation) meant no mission path for the rest of
# the app session. Asserted here: the tick issues the pending request, a
# failure re-arms it (bounded, spaced), retries stop when exhausted, a
# deferred-GPS launch leaves the preview to the deployment poll (the
# trajectory argument points at a file that was just unlinked), and mission
# end cancels whatever the bridge still holds.


class _PathNode:
    def __init__(self):
        self.requests: list[tuple[float, float]] = []
        self.cancels = 0
        self.sim_gps_calls: list = []      # SimGpsModel (arm) / None (disarm)

    def request_mission_path(self, total_time: float, dt: float) -> None:
        self.requests.append((total_time, dt))

    def cancel_mission_path_request(self) -> None:
        self.cancels += 1

    def set_sim_gps(self, model) -> None:  # arm/disarm on every launch
        self.sim_gps_calls.append(model)


_pv_node = _PathNode()
_pv_saved_node = w.ros.node
_pv_saved_delay = cfg.launch.path_request_retry_delay_s
w.ros.node = _pv_node
cfg.launch.path_request_retry_delay_s = 0.02
try:
    w._on_mission_launched(_LP(simulation=True, controller_type="MPC",
                               trajectory="circle"))
    assert w._pending_preview_trajectory == "circle"
    assert w.store.map_frame_ready()      # non-GPS sim: identity anchor
    w._on_tick()
    assert w._pending_preview_trajectory is None
    assert len(_pv_node.requests) == 1, _pv_node.requests
    assert w._last_preview_trajectory == "circle"

    # A failure re-arms the pending preview; a tick then re-requests. (The
    # window's own 10 Hz tick also runs under _pump, so assert on the
    # request count, which is tick-source-agnostic.)
    w.bus.mission_path_failed.emit("synthetic failure")
    assert w._preview_retries_left == cfg.launch.path_request_max_retries - 1
    assert _pump(lambda: len(_pv_node.requests) >= 2, 2.0), \
        "failure did not re-arm the preview"
    w._on_tick()
    assert len(_pv_node.requests) == 2, _pv_node.requests

    # Bounded: with no retries left a failure must NOT re-arm/re-request.
    w._preview_retries_left = 0
    w.bus.mission_path_failed.emit("synthetic failure")
    assert not _pump(lambda: len(_pv_node.requests) > 2, 0.2), _pv_node.requests
    assert w._pending_preview_trajectory is None

    # Mission end drops the bridge's pending/in-flight request and the
    # retry target — a dead run's request cannot poison the next mission.
    w._on_launch_state("idle")
    assert _pv_node.cancels == 1
    assert w._last_preview_trajectory is None
    assert w._preview_retries_left == 0

    # Deferred-GPS launch: params.trajectory names the DEPLOYED file, which
    # the launch just unlinked — the tick path must not preview it; the
    # deployment poll owns the request once the file exists.
    _pv_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pv_"))
    try:
        _pv_src = _pv_dir / "design.yaml"
        _pv_src.write_text("format: blueboat_trajectory/1\n")
        _pv_dst = _pv_dir / ".deployed" / "design.yaml"
        _pv_dst.parent.mkdir()
        w._on_mission_launched(_LP(
            simulation=False, controller_type="LoS",
            trajectory=f"from_yaml:{_pv_dst}",
            gps_anchored_source=str(_pv_src),
            gps_deployed_target=str(_pv_dst)))
        assert w._pending_preview_trajectory is None
        _n = len(_pv_node.requests)
        w._on_tick()
        assert len(_pv_node.requests) == _n, "deferred launch must not request"
        w._on_launch_state("idle")
    finally:
        shutil.rmtree(_pv_dir, ignore_errors=True)

    # Personalized-world launch: the simulator's mavros shim owns the GPS
    # topic, so the station must NOT arm its own SimGps (a second publisher
    # with an arbitrary origin would deploy the path into the wrong frame
    # relative to the world geometry) — while the deferred-deploy poll must
    # still arm, because the shim's fixes are what anchor the frame.
    _pw_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pw_"))
    try:
        _pw_src = _pw_dir / "anchored.yaml"
        _pw_src.write_text(_yaml.safe_dump(
            {"format": io_yaml.FORMAT, "speed": 0.5, "loop": False,
             "geo_anchor": {"lat0": 43.1, "lon0": 5.9, "theta_deg": 0.0},
             "points": [[0.0, 0.0, 0.0, 0.0], [1.0, 1.0, 0.0, 0.0]]}))
        _pw_dst = _pw_dir / ".deployed" / "anchored.yaml"
        _pw_dst.parent.mkdir()
        # Empty-Gazebo anchored sim run: the station itself arms a model...
        w._on_mission_launched(_LP(
            simulation=True, gps_simulated=True, controller_type="PID",
            trajectory=f"from_yaml:{_pw_dst}",
            gps_anchored_source=str(_pw_src),
            gps_deployed_target=str(_pw_dst), spawn_yaw_rad=0.5))
        assert _pv_node.sim_gps_calls[-1] is not None, \
            "empty-Gazebo anchored sim run must arm SimGps"
        w._on_launch_state("idle")
        # ...a personalized-world run must NOT.
        w._on_mission_launched(_LP(
            simulation=True, gps_simulated=True, controller_type="PID",
            world_dir="/some/world",
            trajectory=f"from_yaml:{_pw_dst}",
            gps_anchored_source=str(_pw_src),
            gps_deployed_target=str(_pw_dst)))
        assert _pv_node.sim_gps_calls[-1] is None, \
            "world mode must leave SimGps disarmed"
        assert w._gps_timer is not None, \
            "world mode must still arm the deferred deploy"
        assert w._pending_preview_trajectory is None
        w._on_launch_state("idle")
    finally:
        shutil.rmtree(_pw_dir, ignore_errors=True)
finally:
    w.ros.node = _pv_saved_node
    cfg.launch.path_request_retry_delay_s = _pv_saved_delay
    w._stop_gps_deployment()

# Bridge-side request lifecycle, exercised on the REAL _poll_path_future code
# with the ROS machinery stubbed out (env-independent: no rclpy needed).
import threading as _threading
from types import SimpleNamespace as _NS

from mcs.ros.bridge_node import BridgeNode as _BridgeNode


class _FakeFuture:
    def __init__(self, result=None):
        self._result = result
        self.cancelled = False

    def done(self) -> bool:
        return self._result is not None

    def cancel(self) -> None:
        self.cancelled = True

    def result(self):
        return self._result


_bb = _BridgeNode.__new__(_BridgeNode)   # path-service state only, no super()
_bb._cfg = cfg
_bb._bus = SignalBus()
_bb._path_client = _NS(service_is_ready=lambda: False)
_bb._path_pending_lock = _threading.Lock()
_bb._path_request_args = None
_bb._path_cancel = False
_bb._path_future = None
_bb._path_issued_t = 0.0
_bb_fails: list[str] = []
_bb_paths: list = []
_bb._bus.mission_path_failed.connect(_bb_fails.append)
_bb._bus.mission_path_received.connect(_bb_paths.append)

# (1) A hung in-flight call is dropped at the deadline — it no longer blocks
# every later request for the rest of the session.
_bb._path_future = _f = _FakeFuture()
_bb._path_issued_t = time.monotonic() - cfg.launch.path_request_timeout_s - 1.0
_bb._poll_path_future()
app.processEvents()
assert _bb._path_future is None and _f.cancelled
assert _bb_fails and "no reply" in _bb_fails[-1], _bb_fails

# (2) An empty path is a FAILURE, not a silent blank map.
_bb._path_future = _FakeFuture(result=_NS(path=_NS(poses=[])))
_bb._poll_path_future()
app.processEvents()
assert _bb._path_future is None
assert "empty" in _bb_fails[-1], _bb_fails

# (3) A real reply still comes through as poses.
_pose = _NS(pose=_NS(position=_NS(x=2.0, y=-1.0),
                     orientation=_NS(w=1.0, x=0.0, y=0.0, z=0.0)))
_bb._path_future = _FakeFuture(result=_NS(path=_NS(poses=[_pose])))
_bb._poll_path_future()
app.processEvents()
assert _bb_paths and _bb_paths[-1][0][:2] == (2.0, -1.0), _bb_paths

# (4) Cancel drops both the queued args and the in-flight future, and a
# completed-but-cancelled reply is NOT delivered (it belongs to a dead run).
_bb.request_mission_path(120.0, 0.5)
_bb._path_future = _f2 = _FakeFuture(result=_NS(path=_NS(poses=[_pose])))
_n_paths = len(_bb_paths)
_bb.cancel_mission_path_request()
_bb._poll_path_future()
app.processEvents()
assert _bb._path_future is None and _f2.cancelled
assert _bb._path_request_args is None
assert len(_bb_paths) == _n_paths
print("path preview ok")

# --- Crashed launch returns the state machine to 'idle' ---
# A launch that died on its own used to leave the manager at
# 'starting'/'running' forever: the Launch button stayed disabled and the
# dead run's path was never cleared. The exit watch (started by start(),
# reused by stop()) finalises it from the GUI thread.
import os as _os
import signal as _signal
import subprocess as _subprocess

from mcs.ros.launch_manager import LaunchManager as _LM

_lm_bus = SignalBus()
_lm_states: list[str] = []
_lm_bus.launch_state_changed.connect(_lm_states.append)
_lm = _LM(cfg, _lm_bus)
_lm._proc = _subprocess.Popen(["sleep", "0.15"])
_lm._set_state("running")
_lm._watch_exit()
_lm._watch_exit()                       # second call: no duplicate chain
assert _lm.state == "running"           # process still alive
assert _pump(lambda: _lm.state == "idle", 5.0), "crash never finalised"
assert _lm._proc is None
assert not _lm._exit_poll_active
assert _lm_states[-1] == "idle"

# --- The SIGTERM/SIGKILL escalation must not outlive its own launch ---
# stop() arms two delayed escalations (8 s and 12 s by default). They used to
# read self._proc / self._sea_proc at FIRE time and were never cancelled, so a
# relaunch inside that window killpg'd a recycled group and SIGTERM'd the NEW
# sea companion. Now each escalation is bound to the process it was armed for
# and is disarmed as soon as the tree exits.
#
# The children below IGNORE SIGINT so they outlive stop()'s first signal: that
# is what makes the escalation observably armed instead of racing the child's
# death (a child that dies on SIGINT is finalised synchronously, which correctly
# disarms the escalation and leaves nothing to assert on).
# start_new_session, exactly as LaunchManager.start() does — stop() signals the
# whole process group, and a child sharing this script's group would SIGINT the
# smoke test itself.
_DEAF = [sys.executable, "-u", "-c",
         ("import signal, sys, time; "
          "signal.signal(signal.SIGINT, signal.SIG_IGN); "
          "print('ready'); sys.stdout.flush(); time.sleep(30)")]


def _deaf_child():
    """A child in its own process group that is already ignoring SIGINT.

    The handshake is load-bearing: without it stop()'s SIGINT can arrive during
    the interpreter's startup, before the handler is installed, and the child
    dies on the default action instead of surviving to be escalated against.
    """
    proc = _subprocess.Popen(_DEAF, start_new_session=True,
                             stdout=_subprocess.PIPE)
    assert proc.stdout is not None
    assert proc.stdout.readline().strip() == b"ready"
    return proc


_lm._proc = _deaf_child()
_lm._set_state("running")
_lm.stop()
assert len(_lm._escalation_timers) == 2, _lm._escalation_timers
assert all(t.isActive() for t in _lm._escalation_timers)

# The tree exits (here by force): the pending escalation must be disarmed, not
# left to fire into whatever runs next.
_os.killpg(_os.getpgid(_lm._proc.pid), _signal.SIGKILL)
assert _pump(lambda: _lm.state == "idle", 6.0), "stop never finalised"
assert _lm._escalation_timers == [], "escalation still armed after the tree exited"

# And an escalation that does fire is bound to the launch it was armed for: a
# relaunch inside the window must be untouched.
_doomed = _deaf_child()
_lm._proc = _doomed
_lm._set_state("running")
_lm.stop()
assert len(_lm._escalation_timers) == 2
_pending = list(_lm._escalation_timers)
_os.killpg(_os.getpgid(_doomed.pid), _signal.SIGKILL); _doomed.wait()

_survivor = _deaf_child()                        # the NEW launch
_lm._proc = _survivor
_lm._companions = []
for _t in _pending:
    _t.stop()
    _t.timeout.emit()                       # fire as if the delay had elapsed
assert _survivor.poll() is None, "a dead launch's escalation hit the new one"
_os.killpg(_os.getpgid(_survivor.pid), _signal.SIGKILL)
_survivor.wait()
_lm._proc = None
_lm._cancel_escalation()
print("launch crash ok")

# --- Floating SEA STATE box (mirror of the mission-stats box) ---
# The sea read-out is an overlay on the map, not a left-panel section: it
# hides itself outside a simulation run, sits at the map's top-LEFT corner
# while the stats box holds the top-right, and grows downwards as the
# wrapped strings get longer (the map cannot widen to fit them).
assert w.sea_box.parent() is w.map_view
assert not hasattr(w.left_panel, "sea_grid"), "sea read-out duplicated in the left panel"
w.store.mission.simulation = False
w.store.mission.launch_running = False
w.store.sea = None
w._on_tick(); app.processEvents()
assert w.sea_box.isHidden()

w.store.mission.simulation = True
w.store.mission.launch_running = True
w._on_tick(); app.processEvents()
assert not w.sea_box.isHidden()
assert (w.sea_box.pos().x(), w.sea_box.pos().y()) == (8, 8)
# The exact mirror of the stats box: same top margin, opposite edge.
assert (w.stats_box.pos().x(), w.stats_box.pos().y()) == (
    w.map_view.width() - w.stats_box.width() - 8, 8)
assert "waiting for the simulator" in w.sea_box._values["Status"].text()

w.store.sea = parse_readback({"t_sim": 0.0,
                              "current": {"label": "Strong", "mean_speed_mps": 0.5,
                                          "from_deg": 90.0, "instant": {"speed_mps": 0.47}},
                              "waves": {"label": "Slight", "hs_m": 0.35, "tp_s": 2.5,
                                        "from_deg": 45.0, "status": "active",
                                        "eta_m": 0.12},
                              "summary": "strong from E; slight from NE"},
                             received_mono=time.monotonic())
w._on_tick(); app.processEvents()
assert w.sea_box._values["Boat motion"].text() == "—"     # no window yet
assert w.sea_box._values["Status"].text() == "strong from E; slight from NE"
# The catamaran hull reads as before; the URDF box (a fallback) is flagged.
w.store.sea = parse_readback({"summary": "calm", "hull": {"model": "catamaran"}},
                             received_mono=time.monotonic())
w._on_tick(); app.processEvents()
assert w.sea_box._values["Status"].text() == "calm"
w.store.sea = parse_readback({"summary": "calm", "hull": {"model": "gazebo_box"}},
                             received_mono=time.monotonic())
w._on_tick(); app.processEvents()
assert w.sea_box._values["Status"].text() == "calm · hull: Gazebo box"
# A longer wave string wraps to more lines; the box gets taller, the rows
# never overlap and the width stays put.
_w_fixed = w.sea_box.width()
_h_waves = w.sea_box._values["Waves"].height()
w.store.sea = parse_readback({"waves": {"label": "Slight", "hs_m": 0.35, "tp_s": 2.5,
                                        "from_deg": 200.0, "status": "active",
                                        "event": {"hs_m": 0.5, "tp_s": 4.0,
                                                  "from_deg": 10.0,
                                                  "t_remaining_s": 12.0}}},
                             received_mono=time.monotonic())
w._on_tick(); app.processEvents()
assert w.sea_box.width() == _w_fixed
assert w.sea_box._values["Waves"].height() > _h_waves   # wrapped to more lines
# Every row measures its own wrapped height, which is what keeps a grown
# row from painting over the one below it (offscreen and never shown, the
# window lays nothing out, so only the heights are checkable here).
assert all(_l.height() >= _l.fontMetrics().height()
           for _l in w.sea_box._values.values())

# The button is the live-command door and must still reach MainWindow's
# handler — which opens a modal dialog, so the click is not driven here.
w.sea_box.modify_sea_clicked.disconnect(w._on_modify_sea)   # raises if unwired
w.sea_box.modify_sea_clicked.connect(w._on_modify_sea)
assert w.sea_box.modify_sea_btn.isEnabled()
w.store.mission.simulation = False
w.store.mission.launch_running = False
w.store.sea = None
w._on_tick(); app.processEvents()
assert w.sea_box.isHidden()
print("sea box ok")

# =========================================================================
# RUN SESSIONS (real-robot launches, 2026-10-09). A real launch connects and
# idles; runs are started / stopped from the station; Update Mission changes
# the next run between runs; arrow keys drive the boat. Simulation keeps the
# v1.0 flow. Every block below substitutes its own stubs for the ROS node.
# =========================================================================

# --- Real launch = run session: CLI, path list, controller list ------------
import numpy as np

from mcs.gui.dialogs.launch_dialog import LaunchDialog as _SLD

_sl_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_sl_"))
try:
    _sl_cfg = AppConfig()
    _sl_cfg.designer.trajectories_dir = str(_sl_dir)
    _sl_cfg.launch.session_trajectory_file = str(_sl_dir / ".session" / "run.yaml")
    _sl_m = MissionModel()
    _sl_m.from_dict({"name": "m", "speed": 0.5, "loop": False, "items": []})
    for _x, _y in ((0.0, 0.0), (8.0, 0.0), (8.0, 6.0)):
        _sl_m.add_waypoint(_x, _y)
    _sl_s = sample_mission(_sl_m, cfg.designer.sample_ds_m)
    _sl_anch = io_yaml.save_mission(_sl_dir, "gps_path", _sl_m, _sl_s,
                                    geo_anchor={"lat0": 43.2, "lon0": 5.8,
                                                "theta_deg": 0.0})
    _sl_plain = io_yaml.save_mission(_sl_dir, "plain_path", _sl_m, _sl_s)

    _sd = _SLD(_sl_cfg, None)
    _sd._mode.setCurrentText("Real robot")
    _items = [_sd._trajectory.itemText(i) for i in range(_sd._trajectory.count())]
    # Built-in shapes are a simulation / CLI affair; a session runs designer paths.
    assert not any(t in _items for t in _sl_cfg.launch.trajectories), _items
    _ctl = [_sd._controller.itemText(i) for i in range(_sd._controller.count())]
    assert _ctl == ["PID", "LoS", "MPC"], _ctl            # no empty controller
    _sd._trajectory.setCurrentIndex(_sd._trajectory.findData(str(_sl_plain)))
    _sp = _sd.parameters()
    assert _sp.session and not _sp.simulation
    assert _sp.trajectory == f"from_yaml:{_sl_cfg.launch.session_trajectory_file}"
    assert _sp.session_source == str(_sl_plain) and _sp.gps_anchored_source == ""
    assert "session_mode:=True" in _sp.to_cli(), _sp.to_cli()
    assert "controller_type:=PID" in _sp.to_cli()
    _sd._trajectory.setCurrentIndex(_sd._trajectory.findData(str(_sl_anch)))
    _sa = _sd.parameters()
    assert _sa.gps_anchored_source == str(_sl_anch)
    assert _sa.gps_deployed_target == _sl_cfg.launch.session_trajectory_file
    # MPC cannot follow the pinger: greyed out and left when it was chosen
    # (pinger mode Follow, 2026-11-24; the checkbox it replaces did the same).
    _sd._controller.setCurrentText("MPC")
    _sd._pinger.set_mode("follow")
    assert _sd._controller.currentText() == "PID"
    _mpc = _sd._controller.findText("MPC")
    assert not _sd._controller.model().item(_mpc).isEnabled()
    _spp = _sd.parameters()
    assert _spp.use_pinger and _spp.session_source == ""
    _sd._pinger.set_mode("off")
    # Simulation keeps the v1.0 arguments: no session_mode.
    _sd._mode.setCurrentText("Gazebo simulation")
    assert "session_mode:=True" not in _sd.parameters().to_cli()
    assert _sd._trajectory.findText("circle") >= 0       # built-ins in sim
    _sd.deleteLater()
finally:
    shutil.rmtree(_sl_dir, ignore_errors=True)
print("session launch ok")

# --- Placement: a non-anchored path starts at the boat, ahead of it --------
_pl_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pl_"))
try:
    _pl_src = io_yaml.save_mission(_pl_dir, "lawn", _sl_m, _sl_s)
    _pl_dst = _pl_dir / ".session" / "run.yaml"
    _bx, _by, _byaw = 12.5, -4.0, math.radians(130.0)
    io_yaml.place_mission(_pl_src, _bx, _by, _byaw, _pl_dst)
    import yaml as _pl_yaml
    _pl_doc = _pl_yaml.safe_load(_pl_dst.read_text())
    _pl_in = np.asarray(_pl_yaml.safe_load(_pl_src.read_text())["points"], float)
    _pl_out = np.asarray(_pl_doc["points"], float)
    assert abs(_pl_out[0, 1] - _bx) < 1e-3 and abs(_pl_out[0, 2] - _by) < 1e-3
    assert abs(math.atan2(math.sin(_pl_out[0, 3] - _byaw),
                          math.cos(_pl_out[0, 3] - _byaw))) < 1e-3
    # Rigid: every inter-sample distance and the timing are untouched.
    _d_in = np.hypot(*np.diff(_pl_in[:, 1:3], axis=0).T)
    _d_out = np.hypot(*np.diff(_pl_out[:, 1:3], axis=0).T)
    assert np.allclose(_d_in, _d_out, atol=2e-3)
    assert np.allclose(_pl_in[:, 0], _pl_out[:, 0])
    # The second sample is AHEAD of the boat (along its heading).
    _ahead = ((_pl_out[1, 1] - _bx) * math.cos(_byaw)
              + (_pl_out[1, 2] - _by) * math.sin(_byaw))
    assert _ahead > 0.0, _ahead
    assert _pl_doc["deployed_from"] == str(_pl_src) and "placed_at" in _pl_doc
    # Atomic write: no temporary sibling is left behind.
    assert sorted(p.name for p in _pl_dst.parent.iterdir()) == ["run.yaml"]
    # A GPS-anchored mission is deployed, never placed.
    _pl_g = io_yaml.save_mission(_pl_dir, "gps", _sl_m, _sl_s,
                                 geo_anchor={"lat0": 43.2, "lon0": 5.8,
                                             "theta_deg": 0.0})
    try:
        io_yaml.place_mission(_pl_g, 0.0, 0.0, 0.0, _pl_dst)
        raise AssertionError("an anchored mission was placed")
    except ValueError:
        pass
finally:
    shutil.rmtree(_pl_dir, ignore_errors=True)
print("placement ok")

# --- Arrow keys: thrust law, key capture, hold-where-released --------------
from PySide6.QtCore import QEvent as _QEvent
from PySide6.QtCore import Qt as _Qt
from PySide6.QtGui import QKeyEvent as _QKeyEvent

from mcs.core.arrows import arrow_thrust

# The operator's own examples ([right, left] order on the wire).
assert arrow_thrust(False, False, False, True, 6.0, 5.0) == (-5.0, 5.0)   # CW
assert arrow_thrust(True, False, False, True, 6.0, 5.0) == (1.0, 11.0)    # up+CW
assert arrow_thrust(False, True, True, False, 6.0, 5.0) == (-1.0, -11.0)  # back+CCW
assert arrow_thrust(True, True, True, True, 6.0, 5.0) == (0.0, 0.0)       # cancel


class _ArrowNode:
    def __init__(self):
        self.log: list = []

    def publish_arrow_thrust(self, values) -> None:
        self.log.append(("arrow", tuple(values)))

    def publish_manual_target(self, x: float, y: float) -> None:
        self.log.append(("target", round(x, 3), round(y, 3)))


_ar_node = _ArrowNode()
_ar_saved_node = w.ros.node
w.ros.node = _ar_node
_ab = w.arrow_box
assert _ab.parent() is w.map_view
_ab._capture_allowed = lambda: True       # offscreen: no active window
try:
    w.store.mission.launch_running = True
    w.store.mission.controller_type = "PID"
    w._on_tick()
    assert not _ab.isHidden()
    assert (_ab.pos().x(), _ab.pos().y()) == (
        w.map_view.width() - _ab.width() - 8,
        w.map_view.height() - _ab.height() - 8)        # bottom-right corner
    # Defaults: forward 10 N, rotation 5 N, rotation adjustable 3..15 N.
    from mcs.config.settings import ArrowConfig as _ArrowConfig
    assert (_ArrowConfig().default_power_n, _ArrowConfig().turn_n) == (10.0, 5.0)
    assert (_ab.turn_slider.minimum(), _ab.turn_slider.maximum()) == (3, 15)
    _ab.slider.setValue(6)
    _ab.turn_slider.setValue(5)
    _ab.set_active(True)
    assert w.store.session.arrow_active and _ar_node.log[-1] == ("arrow", (0.0, 0.0))

    def _key(kind, key, repeat=False):
        return _ab.eventFilter(None, _QKeyEvent(kind, key,
                                                _Qt.KeyboardModifier.NoModifier,
                                                "", repeat))
    assert _key(_QEvent.Type.KeyPress, _Qt.Key.Key_Up)
    assert _key(_QEvent.Type.KeyPress, _Qt.Key.Key_Right)
    assert _ar_node.log[-1] == ("arrow", (1.0, 11.0)), _ar_node.log[-1]
    _n = len(_ar_node.log)
    assert _key(_QEvent.Type.KeyPress, _Qt.Key.Key_Up, repeat=True)   # swallowed
    assert len(_ar_node.log) == _n                                      # no event
    assert not _key(_QEvent.Type.KeyPress, _Qt.Key.Key_A)               # not ours
    # The slider applies in real time.
    _ab.slider.setValue(10)
    assert _ar_node.log[-1] == ("arrow", (5.0, 15.0)), _ar_node.log[-1]
    # So does the Rotation slider: up at 10 N + clockwise at 8 N.
    _ab.turn_slider.setValue(8)
    assert _ar_node.log[-1] == ("arrow", (2.0, 18.0)), _ar_node.log[-1]
    _ab.turn_slider.setValue(5)
    # Losing focus forgets every held key: a missed release can't keep thrust.
    _ab._forget_keys()
    assert _ar_node.log[-1] == ("arrow", (0.0, 0.0))
    # OFF = hold where released: the boat's position as a manual target
    # FIRST, then the release ([]).
    w.store.robot.has_odom = True
    w.store.robot.x, w.store.robot.y = 3.25, -1.5
    _ar_node.log.clear()
    _ab.set_active(False)
    assert _ar_node.log == [("target", 3.25, -1.5), ("arrow", ())], _ar_node.log
    assert w.store.mission.manual_target == (3.25, -1.5)
    assert not w.toolbar.continue_button.isHidden()
    # A START RUN ends arrow control WITHOUT a hold point.
    _ab.set_active(True)
    _ar_node.log.clear()
    _ab.set_active(False, hold=False)
    assert _ar_node.log == [("arrow", ())], _ar_node.log
finally:
    _ab.set_active(False, hold=False)
    w._on_continue_mission()
    w.store.mission.launch_running = False
    w.store.mission.controller_type = ""
    w.ros.node = _ar_saved_node
    w._on_tick()
print("arrow ok")

# --- Run session protocol: configure / start / stop, gating, turn-off order --
from mcs.models.store import DataStore as _RSStore
from mcs.models.store import NextMission as _RSNext
from mcs.ros.run_session import RunSession as _RunSession

_rs_events: list = []


class _RunNode:
    matched = 1

    def publish_run_command(self, payload: dict) -> None:
        _rs_events.append(("run", dict(payload)))

    def run_command_subscriber_count(self) -> int:
        return self.matched

    def input_str_subscriber_count(self) -> int:
        return 1

    def publish_input_str(self, command: str) -> None:
        _rs_events.append(("input", command))


class _RunLauncher:
    state = "running"

    def stop(self) -> None:
        _rs_events.append(("terminate",))


_rs_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_rs_"))
try:
    _rs_cfg = AppConfig()
    _rs_cfg.launch.session_trajectory_file = str(_rs_dir / ".session" / "run.yaml")
    _rs_cfg.run.ack_timeout_s = 0.3
    _rs_cfg.estop_confirm_timeout_s = 0.2
    _rs_cfg.shutdown_confirm_timeout_s = 0.2
    _rs_cfg.estop_flush_delay_s = 0.02
    _rs_src = io_yaml.save_mission(_rs_dir, "lawn", _sl_m, _sl_s)
    _rs_bus = SignalBus()
    _rs_store = _RSStore(_rs_cfg)
    _rs_cc = CommandCenter(_rs_cfg, _rs_bus, _StubRos(_RunNode()), _RunLauncher())
    _rs = _RunSession(_rs_cfg, _rs_bus, _rs_store, _rs_cc)
    # No param_set here: the operator answers "Terminate anyway".
    _rs_bus.shutdown_unconfirmed.connect(lambda _r: _rs_cc.shutdown_force())
    _rs_previews: list = []
    _rs.preview_requested.connect(_rs_previews.append)
    # MainWindow's wiring of the latched filter echo (2026-11-24).
    _rs_bus.pinger_filter_config_received.connect(_rs_store.on_pinger_filter_config)

    def _filter_echo(seq, ok=True, **kw):
        payload = {"seq": seq, "ok": ok, "detail": "applied", "pinger_source": "filter",
                   "preset": "slow_rov", "params": {}}
        payload.update(kw)
        _rs_bus.pinger_filter_config_received.emit(time.monotonic(), payload)

    # Launch: a session whose first run follows a placed (non-anchored) path.
    _rs.begin(_LP(simulation=False, controller_type="LoS", use_pinger=False,
                  note="dock test", session=True, session_source=str(_rs_src),
                  enable_motors=True))
    assert _rs_store.session.active and not _rs_store.mission.following
    assert _rs.start_blockers() == ["master_control not reporting yet"]

    def _state(**kw):
        payload = {"state": "idle", "controller_type": "PID", "use_pinger": False,
                   "note": "", "run": 0, "ok": True, "detail": "", "seq": None}
        payload.update(kw)
        _rs_bus.run_state_received.emit(time.monotonic(), payload)

    # The first heartbeat makes the station send the mission settings.
    _state()
    _cfgs = [e[1] for e in _rs_events if e[0] == "run" and e[1]["cmd"] == "configure"]
    assert len(_cfgs) == 1, _rs_events
    assert _cfgs[0]["controller_type"] == "LoS" and _cfgs[0]["note"] == "dock-test"
    # Not applied until master_control echoes them; odom/ready gate too.
    assert "mission settings not applied yet" in _rs.start_blockers()
    _rs_store.robot.has_odom = True
    _rs_store.robot.controller_ready = True
    _rs_store.robot.x, _rs_store.robot.y, _rs_store.robot.yaw = 4.0, 2.0, 1.0
    _state(seq=_cfgs[0]["seq"], controller_type="LoS", note="dock-test")
    assert _rs.start_blockers() == [], _rs.start_blockers()

    # START RUN: path written at the boat BEFORE 'start' goes out.
    _rs_events.clear()
    assert _rs.start_run()
    _start = [e[1] for e in _rs_events if e[0] == "run"]
    assert [p["cmd"] for p in _start] == ["start"], _rs_events
    _placed = io_yaml.read_first_point(Path(_rs_cfg.launch.session_trajectory_file))
    assert _placed == (4.0, 2.0), _placed
    assert _rs_previews[-1] == f"from_yaml:{_rs_cfg.launch.session_trajectory_file}"
    # Recording starts with the command, before the acknowledgement.
    assert _rs_store.recording() and _rs_store.session.run_pending == "start"
    _rs_store.on_odom(time.monotonic(), [4.0, 2.0, 0, 0, 0, 1.0], [0] * 6)
    assert len(_rs_store.robot_track) == 1
    _state(seq=_start[0]["seq"], state="running", run=1,
           controller_type="LoS", note="dock-test")
    assert _rs_store.session.run_active and _rs_store.session.run == 1
    assert _rs.start_blockers() == ["a run is active"]
    assert not _rs.can_update()

    # STOP RUN: recording freezes at once; the next run is placed afresh.
    _rs_events.clear()
    assert _rs.stop_run()
    assert [e[1]["cmd"] for e in _rs_events if e[0] == "run"] == ["stop"]
    assert not _rs_store.recording()
    _rs_store.on_odom(time.monotonic(), [9.0, 9.0, 0, 0, 0, 0.0], [0] * 6)
    assert len(_rs_store.robot_track) == 1, "recorded between runs"
    assert not Path(_rs_cfg.launch.session_trajectory_file).exists()
    _state(seq=_rs_events[-1][1]["seq"], state="idle", run=1,
           controller_type="LoS", note="dock-test")
    assert not _rs_store.session.run_active and _rs.can_update()

    # A refused start (e.g. master_control still loading) reverts cleanly.
    _rs_events.clear()
    assert _rs.start_run()
    _sq = _rs_events[-1][1]["seq"]
    _state(seq=_sq, ok=False, state="idle", detail="controller not ready (loading)",
           run=1, controller_type="LoS", note="dock-test")
    assert not _rs_store.session.run_active and not _rs_store.session.run_pending

    # Update Mission: pinger + PID for the next run -> a new configure.
    _rs_events.clear()
    _rs.update_mission(_RSNext(use_pinger=True, controller_type="PID"))
    _cf = [e[1] for e in _rs_events if e[0] == "run"]
    assert _cf and _cf[-1]["cmd"] == "configure" and _cf[-1]["use_pinger"] is True
    assert "mission settings not applied yet" in _rs.start_blockers()
    _state(seq=_cf[-1]["seq"], controller_type="PID", use_pinger=True, run=1)
    # A pinger run also waits for the estimator's filter echo (2026-11-24).
    assert _rs.start_blockers() == ["pinger filter configuration not applied yet"]
    _filter_echo(_cf[-1]["seq"])
    assert _rs.start_blockers() == []

    # master_control restarted: its heartbeat echoes no command any more, so
    # the station sends its settings again rather than trusting a stale ack.
    _rs_events.clear()
    _state(seq=None, controller_type="PID", use_pinger=False)
    _again = [e[1] for e in _rs_events if e[0] == "run"]
    assert [p["cmd"] for p in _again] == ["configure"], _rs_events
    assert _again[0]["use_pinger"] is True
    _state(seq=_again[0]["seq"], controller_type="PID", use_pinger=True, run=1)
    _filter_echo(_again[0]["seq"])
    assert _rs.start_blockers() == []

    # E-STOP latched: START RUN waits for Release E-STOP.
    _rs_cc.emergency_stop()
    assert _rs_cc.estop_latched
    assert any("E-STOP" in r for r in _rs.start_blockers())
    _rs_events.clear()
    _rs_cc.release_estop()
    assert _rs_events == [("input", "enable")] and not _rs_cc.estop_latched

    # Turn Off Connection with a run active: 'stop' (run) BEFORE 'default'
    # and before any termination.
    _rs.start_run()
    _state(seq=_rs_events[-1][1]["seq"], state="running", run=2,
           controller_type="PID", use_pinger=True)
    _rs_events.clear()
    _rs_cc.safe_stop_mission()
    assert _pump(lambda: ("terminate",) in _rs_events, 2.0), _rs_events
    _order = [e if e[0] != "run" else ("run", e[1]["cmd"]) for e in _rs_events]
    assert _order.index(("run", "stop")) < _order.index(("input", "default")) \
        < _order.index(("terminate",)), _order

    _rs.end()
    assert not _rs_store.session.active and _rs_store.recording()
finally:
    shutil.rmtree(_rs_dir, ignore_errors=True)
print("run session ok")

# --- The map's circled "S" sits on the first point of the path -------------
w.store.mission.simulation = True          # non-GPS sim: identity anchor
w.store.mission.launch_running = True
w.store.mission_path = np.array([[2.0, 3.0, 0.0], [5.0, 3.0, 0.0]])
w.map_view.refresh()
assert w.map_view.start_marker.isVisible()
assert w.map_view.start_marker.scene_pos() == w.map_view._to_scene(2.0, 3.0)
w.map_view.set_layer_visible("mission_path", False)
w.map_view.refresh()
assert not w.map_view.start_marker.isVisible()      # follows the path layer
w.map_view.set_layer_visible("mission_path", True)
w.store.mission_path = None
w.map_view.refresh()
assert not w.map_view.start_marker.isVisible()
w.store.mission.simulation = False
w.store.mission.launch_running = False
print("start marker ok")

# --- Window in a session: RUN box, toolbar labels, Release E-STOP ----------
_ws_saved_state = w.launcher._state
try:
    assert w.run_panel.isHidden()                     # no session: no RUN box
    w.store.session.active = True
    w.launcher._state = "running"
    w._on_tick()
    assert not w.run_panel.isHidden()
    assert w.toolbar.launch_button.text() == "Update Mission"
    assert w.toolbar.stop_button.text() == "Turn Off Connection"
    assert w.toolbar.continue_button.text() == "Release Target"     # no run
    assert not w.run_panel.button.isEnabled()          # nothing reported yet
    assert w.toolbar.release_estop_button.isHidden()
    w.toolbar.set_session_ui(True, release_visible=True)
    assert not w.toolbar.release_estop_button.isHidden()
    w.toolbar.set_session_ui(True, run_active=True)
    assert w.toolbar.continue_button.text() == "Continue Original Mission"
finally:
    w.store.session.active = False
    w.launcher._state = _ws_saved_state
    w._on_tick()
assert w.toolbar.launch_button.text() == "Launch Mission"
assert w.toolbar.stop_button.text() == "Stop Mission"
assert w.run_panel.isHidden()
print("session window ok")

# --- Bag replay of a recorded run (v1.1): "From a ros2bag" ---
# Replay_launch.py declares bag / rate / world_dir: exactly those, extra args
# last, no companion (the replayed boat feels no sea), and the bag folder is
# resolved from a run folder. The RUN box reports the run's bag.
from mcs.core import replay as _rp
from mcs.core.worlds import eligible_worlds_for_track as _ewft
from mcs.ros.launch_manager import LaunchParameters as _RLP
from mcs.ros.launch_manager import companion_command as _rcomp
from mcs.ros.launch_manager import launch_target as _rtarget

_rlp = _RLP(simulation=True, replay_bag="/d/run/x-bag", replay_rate=2.0,
            extra_args={"heave": "false"})
assert _rlp.to_cli() == ["bag:=/d/run/x-bag", "rate:=2", "heave:=false"]
_rlp.world_dir = "/w/pA/w1"
assert _rlp.to_cli()[:3] == ["bag:=/d/run/x-bag", "rate:=2", "world_dir:=/w/pA/w1"]
assert _rtarget(cfg.launch, _rlp) == (cfg.launch.package, cfg.launch.replay_launch_file)
assert _rcomp(cfg, _rlp) is None
assert _rcomp(cfg, _RLP(simulation=True)) is not None      # live sim unchanged
# Placement (2026-10-27): placement:=origin only when chosen, after world_dir
# and before the extra args; the default CLI is unchanged. Never a sonar: the
# operator starts a simulated sonar separately.
_rlp.replay_placement = "origin"
assert _rlp.to_cli() == ["bag:=/d/run/x-bag", "rate:=2", "world_dir:=/w/pA/w1",
                         "placement:=origin", "heave:=false"]
_rlp.replay_placement = "gps"
assert len(_rlp.to_cli()) == 4 and not any(a.startswith("sonar") for a in _rlp.to_cli())

with tempfile.TemporaryDirectory() as _rd:
    _run = Path(_rd) / "2026_10_13-10_00_00-t-poslog"
    _bagd = _run / "2026_10_13-10_00_00-t-bag"
    _bagd.mkdir(parents=True)
    assert _rp.find_bag(_run) is None                  # no metadata yet
    (_bagd / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  version: 9\n  storage_identifier: mcap\n"
        "  duration: {nanoseconds: 125000000000}\n"
        "  starting_time: {nanoseconds_since_epoch: 1791864654745326267}\n"
        "  message_count: 3\n  topics_with_message_count:\n"
        "    - {topic_metadata: {name: /mavros/local_position/odom, type: nav_msgs/msg/Odometry}, message_count: 2}\n"
        "    - {topic_metadata: {name: /mavros/global_position/global, type: sensor_msgs/msg/NavSatFix}, message_count: 1}\n")
    assert _rp.find_bag(_run) == _bagd and _rp.find_bag(_bagd) == _bagd
    _sum = _rp.bag_summary(_bagd)
    assert _sum is not None and abs(_sum.duration_s - 125.0) < 1e-6
    assert _sum.has_pose and _sum.has_gps and "2:05" in _sum.describe()
    assert _rp.bag_gps_track(_bagd) == []              # not a real mcap: no track, no raise

    # The dialog: Source "From a ros2bag" hides the controller rows and returns
    # replay parameters; an empty folder is refused with a reason.
    _rdlg = LaunchDialog(cfg, None)
    _rdlg._mode.setCurrentText("Gazebo simulation")
    _rdlg._source.setCurrentText("From a ros2bag")
    assert not _rdlg._controller.isVisibleTo(_rdlg) and _rdlg._bag_row.isVisibleTo(_rdlg)
    _rdlg._bag.setText(str(_run))
    assert _rdlg.bag_problem() == ""
    _rpar = _rdlg.parameters()
    assert _rpar.simulation and _rpar.replay_bag == str(_bagd)
    assert _rpar.replay_rate == cfg.replay.default_rate and _rpar.controller_type == ""
    assert _rpar.replay_placement == "gps"
    assert _rdlg._study.isVisibleTo(_rdlg)
    _rdlg._replay_origin.setChecked(True)
    _rpar = _rdlg.parameters()
    assert _rpar.replay_placement == "origin"
    _rdlg2 = LaunchDialog(cfg, _rpar)                  # restored from the last launch
    assert _rdlg2._replay_origin.isChecked()
    _rdlg2.deleteLater()
    _rdlg._bag.setText(_rd)                    # the bag is two levels down
    assert "no ros2bag" in _rdlg.bag_problem()
    _rdlg._bag.setText(str(Path(_rd) / "nowhere"))
    assert "no ros2bag" in _rdlg.bag_problem()
    _rdlg._source.setCurrentText("Controller")
    assert _rdlg._controller.isVisibleTo(_rdlg) and _rdlg.bag_problem() == ""
    assert not _rdlg._study.isVisibleTo(_rdlg)
    _rdlg.deleteLater()
assert _ewft(Path(cfg.launch.worlds_root), []) == []

assert _rp.command_json("pause") == '{"cmd": "pause"}'
assert _json_sea.loads(_rp.command_json("rate", 2))["rate"] == 2.0
for _bad in (("seek", None), ("rate", None), ("rate", -1.0)):
    try:
        _rp.command_json(*_bad)
        raise AssertionError(f"accepted {_bad}")
    except ValueError:
        pass

# The window in replay mode: map waits for a GPS anchor, the REPLAY box shows
# (the SEA STATE box does not), Manual Target and the mode toggle are greyed.
_rm = w.store.mission
_r_saved = (_rm.launch_running, _rm.simulation, _rm.replay, _rm.gps_simulated)
try:
    _rm.launch_running, _rm.simulation, _rm.replay, _rm.gps_simulated = True, True, True, False
    w.store.reset_georeference()
    assert not w.store.map_frame_ready()
    w._on_tick()
    assert not w.replay_box.isHidden() and w.sea_box.isHidden()
    assert w.replay_box._values["Status"].text().startswith("waiting")
    assert not w.toolbar.manual_button.isEnabled() and not w.toolbar.mode_button.isEnabled()
    w.store.on_replay_state(time.monotonic(), {
        "bag": "/d/run/x-bag", "t": 61.0, "duration": 122.0, "rate": 2.0,
        "paused": True, "finished": False, "frame": "empty", "world": "ocean",
        "gazebo": True})
    w._on_tick()
    assert w.replay_box._values["Time"].text() == "1:01 / 2:02"
    assert w.replay_box._values["Motion"].text() == "—"     # pre-2026-10-27 stack
    w.store.on_replay_state(time.monotonic(), {
        "bag": "/d/run/x-bag", "t": 61.0, "duration": 122.0, "rate": 2.0,
        "paused": True, "finished": False, "frame": "empty", "world": "ocean",
        "gazebo": True, "attitude_source": "mavlink", "attitude_rate_hz": 4.2,
        "heave": "pinned_noisy", "boat_pose": True})
    w._on_tick()
    assert w.replay_box._values["Motion"].toolTip() == \
        "mavlink 4.2 Hz · heave pinned (noisy) · sonar pose out"
    assert w.replay_box.pause_btn.text() == "Resume"
    assert w.replay_box.progress.value() == 500
    assert w.replay_box.rate.currentData() == 2.0
    _rq = []
    w.replay_box.pause_requested.connect(_rq.append)
    w.replay_box.pause_btn.click()
    assert _rq == [False]                            # paused -> resume
finally:
    _rm.launch_running, _rm.simulation, _rm.replay, _rm.gps_simulated = _r_saved
    w.store.replay = None
    w._on_tick()
assert w.replay_box.isHidden() and w.toolbar.manual_button.isEnabled()

# RUN box: the run's bag, from robot_interface's additive run_log fields.
_rss = w.store.session
_r_log, _r_active = dict(_rss.log), _rss.run_active
try:
    _rss.log = {"run": 1, "logging": True, "csv": "/r/a-poslog.csv",
                "bag_enabled": True, "bag_recording": True, "bag": "/r/.run-bag-1-1"}
    assert w.run_session.status().bag == "recording"
    _rss.log = {"run": None, "logging": False, "csv": "/r/a-poslog.csv",
                "bag_enabled": True, "bag_recording": False,
                "bag": "/r/a-poslog/a-bag"}
    assert w.run_session.status().bag == "saved: a-bag"
    _rss.run_active = True
    assert w.run_session.status().bag_color == "err"     # run without a bag
    _rss.log = {"bag_enabled": False}
    assert w.run_session.status().bag.startswith("off")
    _rss.log = {"run": None, "logging": False, "csv": ""}  # pre-v1.1 control stack
    assert w.run_session.status().bag == "—"
finally:
    _rss.log, _rss.run_active = _r_log, _r_active
print("replay ok")

# --- Layers in the right column, no heading arrow (v1.1) ---
# LAYERS moved from the left column to the right one, directly above MAP
# TOOLS; the robot heading arrow is gone from the map entirely (the glyph
# keeps rotating to its heading).
from PySide6.QtWidgets import QToolButton as _QTB

assert not hasattr(w.left_panel, "_layer_boxes"), "layers still in the left column"
assert "heading" not in w.right_panel._layer_boxes
assert not hasattr(w.map_view.robot_item, "set_heading_visible")
assert not hasattr(w.map_view.robot_item, "_arrow")
_titles = [b.text() for b in w.right_panel.findChildren(_QTB)]
assert _titles.index("LAYERS") < _titles.index("MAP TOOLS"), _titles
_lb = w.right_panel._layer_boxes
_lb["robot_track"].setChecked(False)
assert w.map_view._robot_track_enabled is False
_lb["robot_track"].setChecked(True)
assert w.map_view._robot_track_enabled is True
w.right_panel.set_satellite_available(True)
assert _lb["satellite"].isEnabled()
w.right_panel.set_satellite_available(False)
assert not _lb["satellite"].isEnabled()
# The GUARDIAN box heads the left column.
assert w.left_panel._content_layout.itemAt(0).widget() is w.guardian_box
print("layers ok")

# --- Link guardian (v1.1, 2026-10-14) ---
import types as _types

from mcs.core import guardian as _g
from mcs.ros.launch_manager import LaunchParameters as _LP
from mcs.ros.launch_manager import guardian_command as _gcmd

# The companion: every real-robot launch, never a simulation or a replay.
_gc_cfg = AppConfig()
_gc = _gcmd(_gc_cfg, _LP(session=True))
assert _gc is not None and _gc[0] == sys.executable and _gc[-1] == "watch", _gc
assert _gc[-2].endswith(os.path.join("link_guardian", "laptop", "guardian.py"))
assert _gcmd(_gc_cfg, _LP(simulation=True)) is None
assert _gcmd(_gc_cfg, _LP(simulation=True, replay_bag="/b")) is None
_gc_cfg.guardian.enabled = False
assert _gcmd(_gc_cfg, _LP(session=True)) is None
_gc_cfg.guardian.enabled = True
_gc_cfg.guardian.script = "/nonexistent/guardian.py"
assert _gcmd(_gc_cfg, _LP(session=True)) is None

# The companion's report, decoded.
_now = time.monotonic()
_ready = {"ready": True, "script": True, "set_home": True, "items": [
    {"name": "Script", "level": "ok", "text": "installed"},
    {"name": "FS_THR_ENABLE", "level": "warn", "text": "1 (recommended 0)"}]}
_rd = _g.GuardianReadout.from_json(
    {"connected": True, "armed": True, "mode": "MANUAL", "want_on": True,
     "guardian_on": True, "check": _ready,
     "home": {"lat": 33.93, "lon": 130.73, "source": "Set Home"},
     "messages": [{"text": "LinkGuard: ON - return HOME after 5 s without laptop"}],
     "busy": None, "ack": {"seq": 3, "cmd": "check", "ok": True, "detail": "READY"}},
    received_mono=_now)
assert _rd.guardian_on is True and _rd.ready and _rd.script_installed
assert _g.GuardianReadout.from_json("nope") is None


def _sum(r, **kw):
    args = {"real_session": True, "companion_found": True, "fcu_connected": True,
            "armed": True, "mode": "MANUAL", "run_active": False,
            "estop_latched": False, "now": _now}
    args.update(kw)
    return _g.summarize(r, **args)


_v = _sum(_rd, real_session=False)
assert _v.state.startswith("OFF") and not any(
    a.enabled for a in (_v.check, _v.setup_action, _v.toggle, _v.rearm, _v.reclaim))
_v = _sum(_rd)
assert _v.state.startswith("ON — retraces its path after 15 s"), _v.state
assert _v.level == "ok" and _v.setup[0].startswith("READY (1 advice)")
# (2026-11-26) HOME = the Guardian Home (only Set Home moves it), with its source.
assert _v.home[0] == "Set Home · 33.930000, 130.730000", _v.home
assert _v.home_point == (33.93, 130.73)
assert _v.set_home.enabled
assert not _sum(_rd, real_session=False).set_home.enabled
assert not _sum(_rd, mode="GUIDED").set_home.enabled          # guardian in control
assert _sum(_rd, run_active=True).set_home.enabled            # no run gate
_old = _g.GuardianReadout.from_json(
    {"connected": True, "guardian_on": True, "check": dict(_ready, set_home=False),
     "home": {"lat": 1.0, "lon": 2.0, "source": "autopilot HOME"}}, received_mono=_now)
assert not _sum(_old).set_home.enabled and "no Set Home" in _sum(_old).set_home.reason
assert _g.guardian_home_point(_old) is None          # an older script's HOME is not it
_offh = _g.GuardianReadout.from_json(
    {"connected": True, "guardian_on": False, "check": _ready,
     "home": {"lat": 1.0, "lon": 2.0, "source": "guardian ON"}}, received_mono=_now)
assert _g.guardian_home_point(_offh) is None and not _sum(_offh).set_home.enabled
assert _g.guardian_home_point(_rd) == (33.93, 130.73)
assert _v.check.enabled and _v.toggle.enabled and not _v.toggle_on
assert not _v.rearm.enabled and "already armed" in _v.rearm.reason
assert not _v.reclaim.enabled                        # nothing to take back
_v = _sum(_rd, armed=False)
assert "arms itself" in _v.state and _v.level == "warn" and _v.rearm.enabled
assert not _sum(_rd, armed=False, estop_latched=True).rearm.enabled
assert not _sum(_rd, armed=False, run_active=True).rearm.enabled
# (2026-12-03, owner) An operator's E-STOP is never undone by the guardian; Arm again
# never under the guardian (it would put the thrusters back on passthrough under it).
assert "will NOT arm" in _sum(_rd, armed=False, estop_latched=True).state
_v = _sum(_rd, armed=False, mode="GUIDED")
assert not _v.rearm.enabled and "Take back control first" in _v.rearm.reason
assert _v.reclaim.enabled
_scr =_g.GuardianReadout.from_json(
    {"connected": True, "armed": False, "mode": "MANUAL", "guardian_on": True,
     "check": _ready, "script": {"seen": True, "alive_age": 0.4, "state": "watch",
                                 "estop_kept": True, "stream_neutral": False}},
    received_mono=_now)
assert _scr.script_seen and not _scr.script_silent and _scr.estop_kept
_v = _sum(_scr, armed=False)
assert "will NOT arm" in _v.state and "script alive" in _v.setup[0], (_v.state, _v.setup)
_scr.script = dict(_scr.script, alive_age=9.0)                  # the script went silent
_v = _sum(_scr)
assert _v.state.startswith("SCRIPT STOPPED") and _v.level == "err"
assert "SCRIPT SILENT" in _v.setup[0] and _v.setup[1] == "err" and not _scr.estop_kept
_scr.script = {"seen": False, "alive_age": None}               # an older script
assert "no alive signal" in _sum(_scr).setup[0]
assert _sum(_scr).state.startswith("ON")
assert _g.GuardianReadout.from_json({"script": "x"}).script is None
_v = _sum(_rd, mode="RTL")
assert _v.state.startswith("TAKEN OVER") and _v.reclaim.enabled
_v = _sum(_rd, mode="GUIDED", run_active=True)
assert _v.reclaim.enabled                            # one press, even during a run
_v = _sum(_rd, fcu_connected=False)
assert _v.state.startswith("LINK LOST") and not _v.check.enabled
assert _sum(None).state.startswith("Starting the guardian companion")
assert _sum(_rd, companion_found=False).state.startswith("UNAVAILABLE")
_stale = _g.GuardianReadout.from_json({"guardian_on": True}, received_mono=_now - 60)
assert not _sum(_stale).check.enabled                # companion not reporting
_ni = _g.GuardianReadout.from_json(
    {"connected": True, "guardian_on": None,
     "check": {"ready": False, "script": False, "items": []}}, received_mono=_now)
assert _sum(_ni).state.startswith("NOT INSTALLED") and not _sum(_ni).toggle.enabled
_off = _g.GuardianReadout.from_json(
    {"connected": True, "want_on": False, "guardian_on": False, "check": _ready},
    received_mono=_now)
_v = _sum(_off)
assert _v.state.startswith("OFF — the boat will NOT") and _v.toggle_on
_busy = _g.GuardianReadout.from_json(
    {"connected": True, "guardian_on": True, "check": _ready, "busy": "setup"},
    received_mono=_now)
assert not _sum(_busy).check.enabled and "busy" in _sum(_busy).check.reason

# Turn Off Connection asks EVERY time in a real session (2026-10-23), whatever
# the guardian reports; never outside one.
assert not _g.needs_turn_off_choice(_rd, real_session=False, now=_now)
for _r in (None, _stale, _rd, _off, _ni):
    assert _g.needs_turn_off_choice(_r, real_session=True, now=_now), _r
assert _g.command_json("off", 4) == {"cmd": "off", "seq": 4}

# The box in the window: greyed outside a real session, live inside one.
_gm = w.store.mission
_g_saved = (_gm.launch_running, _gm.simulation, _gm.replay)
_rb = w.store.robot
_r_saved = (_rb.fcu_connected, _rb.armed, _rb.fcu_mode)
try:
    _gm.launch_running, _gm.simulation, _gm.replay = False, False, False
    w._on_tick()
    assert w.guardian_box.state_label.text().startswith("OFF")
    assert not w.guardian_box.check_button.isEnabled()
    _gm.launch_running = True
    _rb.fcu_connected, _rb.armed, _rb.fcu_mode = True, True, "RTL"
    w.bus.guardian_status_received.emit(time.monotonic(), {
        "connected": True, "armed": True, "mode": "RTL", "want_on": True,
        "guardian_on": True, "check": _ready, "ack": None})
    app.processEvents()
    w._on_tick()
    assert w.guardian_box.state_label.text().startswith("TAKEN OVER")
    assert w.guardian_box.reclaim_button.isEnabled()
    assert w.guardian_box.toggle_button.text() == "Turn OFF"
    assert w.guardian_box.grid._values["Autopilot"].text() == "ARMED · RTL"
    _sent = []
    _orig_send = w.commands.send_guardian_command
    _orig_rearm = w.commands.rearm
    w.commands.send_guardian_command = lambda cmd, **kw: _sent.append(cmd) or 1
    w.commands.rearm = lambda: _sent.append("rearm")
    w.guardian_box.action_requested.emit("check")
    w.guardian_box.action_requested.emit("rearm")
    w.guardian_box.action_requested.emit("set_home")
    assert _sent == ["check", "rearm", "set_home"], _sent
    assert not w.guardian_box.set_home_button.isEnabled()   # RTL: guardian in control
    w.commands.send_guardian_command = _orig_send
    w.commands.rearm = _orig_rearm

    # Turn Off Connection guard: cancel / keep / off.
    import mcs.gui.main_window as _mw_mod
    _orig_ask = _mw_mod.ask_turn_off_choice
    _orig_off = w.commands.guardian_off_and_disarm
    _orig_crit = _mw_mod.QMessageBox.critical
    _proceeded, _crit = [], []
    _mw_mod.QMessageBox.critical = staticmethod(lambda *a, **k: _crit.append(a[2]))
    try:
        _mw_mod.ask_turn_off_choice = lambda parent, exiting: "cancel"
        w._guardian_stop_guard(lambda: _proceeded.append("stop"))
        assert _proceeded == []
        _mw_mod.ask_turn_off_choice = lambda parent, exiting: "keep"
        w._guardian_stop_guard(lambda: _proceeded.append("stop"))
        assert _proceeded == ["stop"]
        _mw_mod.ask_turn_off_choice = lambda parent, exiting: "off"
        w.commands.guardian_off_and_disarm = lambda done: done(True, "ok")
        w._guardian_stop_guard(lambda: _proceeded.append("stop2"))
        assert _proceeded == ["stop", "stop2"]
        w.commands.guardian_off_and_disarm = lambda done: done(False, "no answer")
        w._guardian_stop_guard(lambda: _proceeded.append("stop3"))
        assert _proceeded == ["stop", "stop2"] and _crit, "terminated with the guardian ON"
        # Outside a real session nothing is asked.
        _gm.launch_running = False
        _mw_mod.ask_turn_off_choice = lambda parent, exiting: "cancel"
        w._guardian_stop_guard(lambda: _proceeded.append("sim"))
        assert _proceeded[-1] == "sim"
    finally:
        _mw_mod.ask_turn_off_choice = _orig_ask
        _mw_mod.QMessageBox.critical = _orig_crit
        w.commands.guardian_off_and_disarm = _orig_off
finally:
    _gm.launch_running, _gm.simulation, _gm.replay = _g_saved
    _rb.fcu_connected, _rb.armed, _rb.fcu_mode = _r_saved
    w.store.guardian = None
    w._on_tick()

# CommandCenter: 'off' confirmed by the companion, THEN 'disarm', then done -
# and nothing terminates when the guardian cannot be confirmed OFF.
from mcs.core.signals import SignalBus as _SB
from mcs.ros.command_center import CommandCenter as _CC

_go_cfg = AppConfig()
_go_cfg.guardian.off_confirm_timeout_s = 0.3
_go_cfg.guardian.disarm_confirm_timeout_s = 0.3
_go_bus = _SB()
_go_log = []
_go_node = _types.SimpleNamespace(
    publish_guardian_command=lambda p: _go_log.append(("guardian", p["cmd"], p["seq"])),
    publish_input_str=lambda c: _go_log.append(("input", c)))
_go_cc = _CC(_go_cfg, _go_bus, _types.SimpleNamespace(node=_go_node),
             _types.SimpleNamespace(stop=lambda: _go_log.append(("terminate",))))
_go_done = []
_go_bus.mavros_state_received.emit(time.monotonic(), True, True, "MANUAL")
_go_cc.guardian_off_and_disarm(lambda ok, d: _go_done.append((ok, d)))
assert _go_log[0][:2] == ("guardian", "off")
_seq = _go_log[0][2]
_go_bus.guardian_status_received.emit(time.monotonic(), {
    "guardian_on": False, "ack": {"seq": _seq, "cmd": "off", "ok": True}})
assert _pump(lambda: ("input", "disarm") in _go_log, 2.0), _go_log
assert not _go_done                                   # waits for the disarm
_go_bus.mavros_state_received.emit(time.monotonic(), True, False, "MANUAL")
assert _pump(lambda: bool(_go_done), 2.0)
assert _go_done[-1][0] is True and "disarmed" in _go_done[-1][1]
assert ("terminate",) not in _go_log                  # the caller terminates, later
assert _go_cc._restore_manual                          # the shutdown then sets MANUAL
# No confirmation -> not ok, no disarm sent.
_go_log.clear(); _go_done.clear()
_go_cc.guardian_off_and_disarm(lambda ok, d: _go_done.append((ok, d)))
assert _pump(lambda: bool(_go_done), 2.0)
assert _go_done[-1][0] is False and ("input", "disarm") not in _go_log
assert not _go_cc._restore_manual                      # guardian may be ON: no MANUAL
# A refused 'off' is not ok either.
_go_log.clear(); _go_done.clear()
_go_cc.guardian_off_and_disarm(lambda ok, d: _go_done.append((ok, d)))
_go_bus.guardian_status_received.emit(time.monotonic(), {
    "ack": {"seq": _go_log[0][2], "cmd": "off", "ok": False, "detail": "refused"}})
assert _pump(lambda: bool(_go_done), 2.0) and _go_done[-1][0] is False
print("guardian ok")

# --- Weak WiFi link (owner order, 2026-12-02) --------------------------------
# The SIGNAL STRENGTH box, the weak-link area, the alarm and the weak-link return.
# Rules in core/link.py (Qt-free, a fake clock here); the companion's settings in its
# environment, its argv unchanged.
import json as _ljson

from mcs.core import link as _lk
from mcs.ros.launch_manager import guardian_env as _genv

_lc = AppConfig().link
# Levels: the POC's edges, and its percentage.
for _dbm, _lvl in ((-65, _lk.GOOD), (-66, _lk.FAIR), (-75, _lk.FAIR), (-76, _lk.WEAK),
                   (-82, _lk.WEAK), (-83, _lk.BAD)):
    assert _lk.level_of(_dbm, _lc) == _lvl, (_dbm, _lk.level_of(_dbm, _lc))
assert _lk.pct(-100) == 0 and _lk.pct(-50) == 100 and _lk.pct(-30) == 100
assert _lk.pct(-75) == 50 and _lk.pct(-120) == 0
assert _lk.LABELS[_lk.WEAK] == "WEAK - risky" and _lk.LABELS[_lk.BAD] == "BAD - loss likely"

_ln = 1000.0


def _lrd(link=None, rth=None, check=None, guardian_on=True, t=None, **extra):
    payload = {"connected": True, "armed": True, "mode": "MANUAL", "want_on": True,
               "guardian_on": guardian_on, "check": check or {"ready": True, "script": True,
                                                              "rth": True}}
    if link is not None:
        payload["link"] = link
    if rth is not None:
        payload["rth"] = rth
    payload.update(extra)
    return _g.GuardianReadout.from_json(payload, received_mono=_ln if t is None else t)


def _lnk(dbm=-60, state="ok", age=0.3, **kw):
    d = {"state": state, "dbm": dbm if state == "ok" else None, "clients": 1, "mac": "AA",
         "warning": "", "detail": "", "age_s": age}
    d.update(kw)
    return d


_s = _lk.sample(_lrd(_lnk(-60)), _ln - 0.5, _ln, _lc)
assert _s.valid and _s.level == _lk.GOOD and not _s.low and _s.good, _s
assert _s.text() == "-60 dBm · 80 % · GOOD", _s.text()
_s = _lk.sample(_lrd(_lnk(-78)), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.WEAK and _s.low and not _s.bad and not _s.good
assert _s.area_rank == _lk.AREA_WEAK and "WEAK - risky" in _s.text()
_s = _lk.sample(_lrd(_lnk(-85)), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.BAD and _s.bad and _s.area_rank == _lk.AREA_BAD
_s = _lk.sample(_lrd(_lnk(state="no_boat")), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.NO_BOAT and _s.low and not _s.bad and _s.pct == 0
assert _s.area_rank == _lk.AREA_BAD and not _s.fine           # a full loss: no return
# Unknown is not weak: router refused / unreachable / stale -> NO DATA, never low.
_s = _lk.sample(_lrd(_lnk(state="login_refused", detail="login refused")), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.NO_DATA and not _s.low and not _s.good and "router_password" in _s.detail
_s = _lk.sample(_lrd(_lnk(state="unreachable", detail="timed out")), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.NO_DATA and not _s.low and "unreachable" in _s.detail
_s = _lk.sample(_lrd(_lnk(-60, age=3.0), t=_ln - 2.0), _ln - 0.5, _ln, _lc)
assert _s.level == _lk.NO_DATA and "old" in _s.detail          # 3 + 2 s > 4 s
# ... but a silent heartbeat is low whatever the router says (never a return: 2026-12-02).
_s = _lk.sample(_lrd(_lnk(-60)), _ln - 3.5, _ln, _lc)
assert _s.hb_silent and _s.low and not _s.bad and not _s.good and not _s.fine
assert _s.area_rank == _lk.AREA_BAD and "SILENT" in _s.heartbeat_text()
# Fine (Take back control offered) = the heartbeat here and GOOD / FAIR / NO DATA.
assert _lk.sample(_lrd(_lnk(-70)), _ln - 0.5, _ln, _lc).fine
assert not _lk.sample(_lrd(_lnk(-78)), _ln - 0.5, _ln, _lc).fine
assert _lk.sample(_lrd(_lnk(state="unreachable")), _ln - 0.5, _ln, _lc).fine
# Inert before a link report and a first heartbeat.
assert not _lk.sample(_lrd(_lnk(-85)), None, _ln, _lc).low
assert not _lk.sample(_lrd(None), _ln - 9.0, _ln, _lc).low
assert _lk.sample(None, _ln, _ln, _lc).level == _lk.NO_DATA

# The weak-link area: lat/lon cells, worst rank kept, cleared on demand only.
_la = _lk.LinkArea(cell_m=3.0)
assert _la.add(33.93, 130.73, _lk.AREA_WEAK) and not _la.add(33.93, 130.73, _lk.AREA_WEAK)
assert _la.add(33.93, 130.73, _lk.AREA_BAD) and not _la.add(33.93, 130.73, _lk.AREA_WEAK)
assert _la.add(33.9301, 130.73, _lk.AREA_WEAK) and len(_la.cells) == 2
assert not _la.add(0.0, 0.0, _lk.AREA_BAD) and not _la.add(33.9, 130.7, 0)
_cl = _la.cells_latlon()
assert all(c[2] > c[0] and c[3] > c[1] for c in _cl)
assert abs((_cl[0][2] - _cl[0][0]) * 111_320.0 - 3.0) < 1e-6
_lv = _la.version
_la.clear()
assert not _la.cells and _la.version > _lv

# The supervisor, on a fake clock.
_base = {"real_session": True, "companion_fresh": True, "guardian_on": True,
         "rth_supported": True, "rth": None, "estop_latched": False, "motors_enabled": True,
         "fcu_mode": "MANUAL", "has_position": True, "armed": True,
         "guardian_in_charge": False}


def _inp(**kw):
    d = dict(_base)
    d.update(kw)
    return _lk.ReturnInputs(**d)


def _smp(level, hb_silent=False):
    dbm = {_lk.GOOD: -60, _lk.FAIR: -70, _lk.WEAK: -78, _lk.BAD: -85}.get(level)
    return _lk.LinkSample(level=level, dbm=dbm, pct=None if dbm is None else _lk.pct(dbm),
                          hb_age=4.0 if hb_silent else 0.5, hb_silent=hb_silent, valid=True)


def _kinds(intents):
    return [i.kind for i in intents]


_sup = _lk.LinkSupervisor(_lc)
assert _sup.step(0.0, _smp(_lk.GOOD), _inp()) == []
assert _sup.status(0.0, _smp(_lk.GOOD), _inp())[0].startswith("armed")
_out = _sup.step(1.0, _smp(_lk.WEAK), _inp())
assert _kinds(_out) == ["alert_low", "banner"] and "WEAK LINK" in _out[1].text, _out
assert _sup.step(2.0, _smp(_lk.WEAK), _inp()) == []           # same episode: once
assert _sup.step(3.0, _smp(_lk.BAD), _inp()) == []            # BAD from t = 3
assert _sup.status(4.0, _smp(_lk.BAD), _inp())[0].startswith("BAD — return in")
assert _sup.step(7.9, _smp(_lk.BAD), _inp()) == []
_out = _sup.step(8.0, _smp(_lk.BAD), _inp())                  # 5 s BAD
assert _kinds(_out) == ["alert_return", "banner", "hold_here", "disable", "rth_start"], _out
assert "WEAK-LINK RETURN" in _out[1].text and _out[1].level == "err"
assert _sup.state == _lk.RETURNING and _sup.motors_held
# Not picked up (another seq), or failed: re-sent every retry_s while the boat hears us;
# in a full loss (no heartbeat) never: the guardian's own timers decide.
_sup.rth_seq = 11
assert _sup.step(9.0, _smp(_lk.BAD), _inp(rth={"state": "idle", "seq": 3})) == []
assert _kinds(_sup.step(10.5, _smp(_lk.BAD), _inp(rth={"state": "idle", "seq": 3}))) == ["rth_start"]
_sup.rth_seq = 12
_rf12 = {"state": "failed", "seq": 12}
assert _sup.step(11.0, _smp(_lk.BAD), _inp(rth=_rf12)) == []
assert _sup.step(13.0, _smp(_lk.BAD, hb_silent=True), _inp(rth=_rf12)) == []
assert _kinds(_sup.step(13.5, _smp(_lk.BAD), _inp(rth=_rf12))) == ["rth_start"]
_sup.rth_seq = 13
_rr = {"state": "returning", "seq": 13, "want": True}
assert _sup.step(14.0, _smp(_lk.BAD), _inp(rth=_rr)) == []     # carried out: no resend
assert _sup.status(14.0, _smp(_lk.BAD), _inp(rth=_rr))[0].startswith("RETURNING — the guardian")
# (2026-12-02) The link fine again: never handed back by itself. After 5 s fine:
# warned once (banner + sound), Take back control offered; it keeps driving home.
assert _sup.step(15.0, _smp(_lk.FAIR), _inp(rth=_rr)) == []
assert _sup.step(19.9, _lk.LinkSample(valid=True, hb_age=0.5), _inp(rth=_rr)) == []  # NO DATA: fine
_out = _sup.step(20.0, _smp(_lk.GOOD), _inp(rth=_rr))
assert _kinds(_out) == ["alert_good", "banner"] and "Take back control" in _out[1].text, _out
assert _sup.offer and _sup.state == _lk.RETURNING and _out[1].level == "ok"
for _t in (25.0, 40.0, 80.0):
    assert _sup.step(_t, _smp(_lk.GOOD), _inp(rth=_rr)) == []    # said once, no rth_stop
assert _sup.status(80.0, _smp(_lk.GOOD), _inp(rth=_rr))[0] == "RETURNING — link fine: Take back control"
assert _sup.takeover_active(_inp())
# One press: hold here; the main window orders the guardian's reclaim; MANUAL -> enable.
_out = _sup.take_back(81.0, _inp(rth=_rr, fcu_mode="LOITER", guardian_in_charge=True))
assert _kinds(_out) == ["hold_here", "banner"] and _sup.state == _lk.HANDBACK and not _sup.offer
assert _sup.status(81.0, _smp(_lk.GOOD), _inp())[0].startswith("taking back control")
assert _sup.step(82.0, _smp(_lk.GOOD), _inp(fcu_mode="LOITER", guardian_in_charge=True)) == []
_out = _sup.step(83.0, _smp(_lk.GOOD), _inp(fcu_mode="MANUAL"))
assert _kinds(_out) == ["hold_here", "enable", "banner"] and "holds here" in _out[2].text, _out
assert _sup.state == _lk.WATCH and not _sup.motors_held and _sup.suppressed
_sup.step(88.5, _smp(_lk.GOOD), _inp())
assert not _sup.suppressed                                     # 5 s good after the press
# A new low episode alarms only after 30 s not low.
assert _kinds(_sup.step(90.0, _smp(_lk.WEAK), _inp())) == ["alert_low", "banner"]  # 75 s after
_sup.step(91.0, _smp(_lk.GOOD), _inp())
assert _kinds(_sup.step(100.0, _smp(_lk.WEAK), _inp())) == []  # 9 s after: no alarm
_sup.step(101.0, _smp(_lk.GOOD), _inp())
assert _kinds(_sup.step(131.5, _smp(_lk.WEAK), _inp())) == ["alert_low", "banner"]
# A full loss (no heartbeat, the boat off the WiFi): warning only, the station orders
# nothing (the guardian's own timers act).
_sup = _lk.LinkSupervisor(_lc)
_out = _sup.step(0.0, _smp(_lk.GOOD, hb_silent=True), _inp())
assert "NO HEARTBEAT" in _out[1].text
assert _sup.step(10.0, _smp(_lk.GOOD, hb_silent=True), _inp()) == [] and _sup.state == _lk.WATCH
assert _sup.step(20.0, _smp(_lk.BAD, hb_silent=True), _inp()) == []
assert _sup.step(30.0, _smp(_lk.NO_BOAT), _inp()) == [] and _sup.state == _lk.WATCH
# A link-loss takeover (the script's timers): once the link is fine for 5 s, the same
# offer; a BAD signal meanwhile orders nothing (the guardian already drives).
_sup = _lk.LinkSupervisor(_lc)
_tk = {"guardian_in_charge": True, "fcu_mode": "GUIDED"}
# (2026-12-03) The motor gate closes at once (RC throttle would nudge GUIDED's speed).
_k0 = _kinds(_sup.step(0.0, _smp(_lk.GOOD, hb_silent=True), _inp(**_tk)))
assert _k0.count("disable") == 1 and _sup.motors_held, _k0
assert "disable" not in _kinds(_sup.step(0.5, _smp(_lk.GOOD, hb_silent=True), _inp(**_tk)))
assert _sup.status(0.0, _smp(_lk.GOOD, hb_silent=True),
                   _inp(**_tk))[0].startswith("TAKEN OVER (link lost)")
assert _sup.step(1.0, _smp(_lk.GOOD), _inp(**_tk)) == []      # the heartbeat back: wait
_out = _sup.step(6.0, _smp(_lk.GOOD), _inp(**_tk))
assert _kinds(_out) == ["alert_good", "banner"] and "link loss" in _out[1].text and _sup.offer
assert _sup.status(6.0, _smp(_lk.GOOD), _inp(**_tk))[0] == "TAKEN OVER — link fine: Take back control"
_sup.step(7.0, _smp(_lk.BAD), _inp(**_tk))
assert "rth_start" not in _kinds(_sup.step(13.0, _smp(_lk.BAD), _inp(**_tk))) and not _sup.offer
_out = _sup.take_back(14.0, _inp(**_tk))
assert _kinds(_out) == ["hold_here", "banner"]
_out = _sup.step(15.0, _smp(_lk.GOOD), _inp(fcu_mode="MANUAL"))
assert _kinds(_out) == ["hold_here", "enable", "banner"], _out   # gate re-opened at MANUAL
assert not _sup.motors_held
# E-STOP during it: the gate stays closed (Motors back ON / Release E-STOP re-open it).
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.GOOD), _inp(**_tk))
assert _sup.cancel(1.0, "E-STOP", send_stop=False) == [] and _sup.motors_held
_out = _sup.step(2.0, _smp(_lk.GOOD), _inp(fcu_mode="MANUAL", armed=False, estop_latched=True))
assert "enable" not in _kinds(_out) and _sup.motors_held
_sup.motors_released()
assert not _sup.motors_held
assert _lk.LinkSupervisor(_lc).take_back(0.0, _inp(), "x") == []   # nothing to take back
# The order never reached the boat, and the link is fine again: control back at once.
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
_sup.rth_seq = 5
assert _sup.step(6.0, _smp(_lk.GOOD), _inp(rth={"state": "starting", "seq": 5})) == []
_out = _sup.step(11.0, _smp(_lk.GOOD), _inp(rth={"state": "starting", "seq": 5}))
assert _kinds(_out) == ["hold_here", "enable", "banner"] and "never reached" in _out[-1].text
assert _sup.state == _lk.WATCH

# Operator wins: E-STOP latched -> warning only; no return.
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp(estop_latched=True))
_out = _sup.step(5.0, _smp(_lk.BAD), _inp(estop_latched=True))
assert "disable" not in _kinds(_out) and "rth_start" not in _kinds(_out)
assert "E-STOP latched" in _out[-1].text and _sup.state == _lk.WATCH
assert _sup.step(6.0, _smp(_lk.BAD), _inp(estop_latched=True)) == []   # said once
# Old script, guardian OFF, companion silent, the boat disarmed: no return.
for _kw, _why in (({"rth_supported": False}, "old script"),
                  ({"guardian_on": False}, "guardian OFF"),
                  ({"companion_fresh": False}, "not reporting"),
                  ({"armed": False}, "boat disarmed")):
    _sup = _lk.LinkSupervisor(_lc)
    _sup.step(0.0, _smp(_lk.BAD), _inp(**_kw))
    _out = _sup.step(5.0, _smp(_lk.BAD), _inp(**_kw))
    assert "rth_start" not in _kinds(_out) and _why in _out[-1].text, (_kw, _out)
_sup = _lk.LinkSupervisor(_lc)
assert _sup.step(5.0, _smp(_lk.BAD), _inp(real_session=False)) == []
# E-STOP during a return: cancelled (rth_stop = the hand-back order), the boat stays
# stopped, armed again after 5 s good.
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
_out = _sup.cancel(6.0, "E-STOP")
assert _kinds(_out) == ["rth_stop", "banner"] and "CANCELLED" in _out[1].text
assert _sup.state == _lk.WATCH and _sup.suppressed and _sup.motors_held
assert _sup.cancel(6.5, "E-STOP") == []                                # nothing left
_out = _sup.step(12.0, _smp(_lk.BAD), _inp())
assert "rth_start" not in _kinds(_out) and "cancelled by the operator" in _out[-1].text
assert _sup.status(12.0, _smp(_lk.BAD), _inp())[0].startswith("motors held")
_sup.step(13.0, _smp(_lk.GOOD), _inp())
_sup.step(18.0, _smp(_lk.GOOD), _inp())
assert not _sup.suppressed
_sup.motors_on()
assert _sup.status(18.0, _smp(_lk.GOOD), _inp())[0].startswith("armed")
# The latched E-STOP seen during a return cancels it too (fallback).
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
assert _kinds(_sup.step(5.5, _smp(_lk.BAD), _inp(estop_latched=True))) == ["rth_stop", "banner"]
# Guardian turned OFF during a return: as Take back control (the script hands back at OFF).
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
assert _kinds(_sup.step(6.0, _smp(_lk.BAD), _inp(guardian_on=False))) == ["hold_here", "banner"]
assert _sup.state == _lk.HANDBACK
assert "enable" in _kinds(_sup.step(7.0, _smp(_lk.BAD), _inp(guardian_on=False, fcu_mode="MANUAL")))
# Refused by the script: the return ends and control comes back at once (hold here,
# motors on); no new return until 5 s of good link.
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
_sup.rth_seq = 5
_rf = {"state": "refused", "seq": 5, "detail": "return refused: guardian not ON"}
_out = _sup.step(6.0, _smp(_lk.BAD), _inp(rth=_rf))
assert _kinds(_out) == ["hold_here", "enable", "banner"], _kinds(_out)
assert "REFUSED" in _out[-1].text and "You have control" in _out[-1].text
assert _sup.state == _lk.WATCH and not _sup.motors_held and _sup.suppressed
assert "rth_start" not in _kinds(_sup.step(9.0, _smp(_lk.BAD), _inp(rth=_rf)))  # not re-sent
assert _sup.status(9.0, _smp(_lk.BAD), _inp(rth=_rf))[0].startswith("off: cancelled")
# Take back control never confirmed: no enable, the operator is told to press again.
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp())
_sup.step(5.0, _smp(_lk.BAD), _inp())
_sup.take_back(10.0, _inp(fcu_mode="GUIDED", guardian_in_charge=True))
_out = _sup.step(26.0, _smp(_lk.GOOD), _inp(fcu_mode="GUIDED", guardian_in_charge=True))
assert _kinds(_out) == ["banner"] and "Take back control again" in _out[0].text
assert _sup.state == _lk.WATCH and _sup.motors_held
# Launched without motors: 'enable' is never sent (it would turn them on).
_sup = _lk.LinkSupervisor(_lc)
_sup.step(0.0, _smp(_lk.BAD), _inp(motors_enabled=False))
_sup.step(5.0, _smp(_lk.BAD), _inp(motors_enabled=False))
_sup.take_back(6.0, _inp(motors_enabled=False))
_out = _sup.step(7.0, _smp(_lk.GOOD), _inp(motors_enabled=False, fcu_mode="MANUAL"))
assert "enable" not in _kinds(_out) and "without motors" in _out[-1].text

# The companion's settings: in its environment, never on its (pinned) command line.
_ec = AppConfig()
_ec.link.router_password = "s3cret"
_ec.link.boat_mac = "AA:BB"
_env = _genv(_ec)
_lset = _ljson.loads(_env["BLUEBOAT_LINK"])
assert _lset == {"enabled": True, "host": "192.168.2.3", "port": 8728, "user": "admin",
                 "poll_s": 1.0, "boat_mac": "AA:BB"}, _lset
assert _env["BLUEBOAT_BS_PASSWORD"] == "s3cret"
assert _ljson.loads(_env["BLUEBOAT_GUARDIAN"]) == {"neutral_s": 7.0, "timeout_s": 15.0}
_gc2 = _gcmd(_ec, _LP(session=True))
assert _gc2 == [sys.executable, "-u", _gc2[2], "watch"] and "s3cret" not in " ".join(_gc2)
assert AppConfig().link.router_password == ""                # never in the repository

# The GUARDIAN box words a return; an older companion (no link / rth) changes nothing.
_rdr = _lrd(_lnk(-85), rth={"state": "returning", "seq": 2, "want": True}, t=_now)
assert _rdr.link["dbm"] == -85 and _rdr.rth_state == "returning" and _rdr.rth_supported
_v = _sum(_rdr, mode="GUIDED")
assert _v.state.startswith("RETURNING — weak link: the boat retraces its path"), _v.state
assert _v.level == "err" and _v.reclaim.enabled
assert _sum(_lrd(rth={"state": "starting", "seq": 2, "want": True}, t=_now)).state.startswith(
    "RETURNING — weak link: ordering")
assert _rd.link is None and _rd.rth is None and _rd.rth_state == "idle"
assert not _rd.rth_supported

# In the window: the box (top-left, real sessions only), the banner, the sound, the
# area, the return's orders and the START RUN blocker.
_gm = w.store.mission
_g_saved = (_gm.launch_running, _gm.simulation, _gm.replay, _gm.manual_target)
_rb = w.store.robot
_r_saved = (_rb.fcu_connected, _rb.armed, _rb.fcu_mode, _rb.lat, _rb.lon, _rb.has_odom,
            _rb.x, _rb.y)
_ss = w.store.session
_ss_saved = (_ss.active, _ss.motors_enabled, _ss.state, _ss.state_t)
_l_state_saved = w.launcher._state
import json as _json_lh

from mcs.config.settings import LinkConfig as _LinkConfig

_lsent = []
_orig = (w.commands.send_guardian_command, w.commands.link_motors_off,
         w.commands.link_motors_on, w.commands.publish_manual_target)
try:
    w.commands.send_guardian_command = (
        lambda cmd, **kw: _lsent.append((cmd, kw) if kw else cmd) or 40 + len(_lsent))
    w.commands.link_motors_off = lambda: _lsent.append("disable") or True
    w.commands.link_motors_on = lambda me: (_lsent.append("enable") or True, "")
    w.commands.publish_manual_target = lambda x, y: _lsent.append(("target", round(x, 3), round(y, 3)))
    _gm.launch_running, _gm.simulation, _gm.replay = False, True, False
    w._on_tick()
    assert w.link_box.isHidden()                                       # simulation
    _gm.launch_running, _gm.simulation = True, False
    w.launcher._state = "running"
    _ss.motors_enabled = True
    _rb.has_odom, _rb.x, _rb.y = True, 12.0, -4.0
    _rb.lat, _rb.lon = 33.93, 130.73

    def _lemit(dbm, state="ok", rth=None):
        _t = time.monotonic()
        w.bus.mavros_state_received.emit(_t, True, True, "MANUAL")
        payload = {"connected": True, "armed": True, "mode": "MANUAL", "want_on": True,
                   "guardian_on": True, "check": {"ready": True, "script": True, "rth": True},
                   "link": _lnk(dbm, state=state)}
        if rth is not None:
            payload["rth"] = rth
        w.bus.guardian_status_received.emit(_t, payload)
        app.processEvents()
        w._on_tick()

    _lemit(-60)
    assert not w.link_box.isHidden() and (w.link_box.x(), w.link_box.y()) == (8, 8)
    assert w.link_box.level_label.text() == "-60 dBm · 80 % · GOOD"
    assert w.link_box.text_of("Auto-return").startswith("armed")
    assert w.link_box.bar.value == 80 and w.link_box.motors_btn.isHidden()
    assert not w.store.link_area.cells and w.map_view.link_banner.isHidden()
    _lemit(-78)                                                        # WEAK: alarm
    assert w.link_sound.played[-1:] == ["link_low"]
    assert not w.map_view.link_banner.isHidden()
    assert "WEAK LINK" in w.map_view.link_banner.text()
    assert w.store.link_area.cells and max(w.store.link_area.cells.values()) == _lk.AREA_WEAK
    assert app.activeModalWidget() is None                             # never a dialog
    w.map_view.link_banner.mousePressEvent(_types.SimpleNamespace(accept=lambda: None))
    assert w.map_view.link_banner.isHidden()                           # a click hides it
    _lemit(-85)                                                        # BAD
    assert max(w.store.link_area.cells.values()) == _lk.AREA_BAD
    assert w.link_box.text_of("Auto-return").startswith("BAD — return in")
    w.link_sup.bad_since -= 6.0                                        # 5 s later
    _lemit(-85)
    assert w.link_sound.played[-1] == "link_return"
    assert _lsent[:3] == [("target", 12.0, -4.0), "disable", "rth_start"], _lsent
    assert _gm.manual_target == (12.0, -4.0)                           # run paused
    assert "WEAK-LINK RETURN" in w.map_view.link_banner.text()
    assert _ss.link_return == "returning" and _ss.link_motors_held
    from mcs.models.store import now_mono as _now_mono
    _ss.active, _ss.state, _ss.state_t = True, {"state": "idle"}, _now_mono()
    assert "weak-link return in progress" in w.run_session.start_blockers()
    # E-STOP cancels it; the boat stays stopped until Motors back ON.
    _lsent.clear()
    w.bus.estop_state_changed.emit("estop")
    app.processEvents()
    # (2026-12-03) every E-STOP tells the guardian: rth_estop (latched, hands back).
    assert _lsent == ["rth_estop"] and w.link_sup.suppressed, _lsent
    _lemit(-85)
    assert not w.link_box.motors_btn.isHidden() and w.link_box.motors_btn.isEnabled()
    assert any("Motors back ON" in b for b in w.run_session.start_blockers())
    _rb.x, _rb.y = 15.0, -2.0                                          # it drifted
    _lsent.clear()
    w.link_box.motors_btn.click()
    assert _lsent == [("target", 15.0, -2.0), "enable"], _lsent        # held HERE first
    assert not w.link_sup.motors_held
    _lemit(-60)
    assert w.link_box.motors_btn.isHidden() and w.link_box.take_back_btn.isHidden()
    # (2026-12-02) A return driven home until Take back control: offered once the
    # link is fine (sound, banner, highlighted button), one press, motors on at MANUAL.
    w.link_sup.reset()
    _lemit(-85)
    w.link_sup.bad_since -= 6.0
    _lsent.clear()
    _lemit(-85)
    assert _lsent[-2:] == ["disable", "rth_start"] and w.link_sup.state == _lk.RETURNING
    _lrr = {"state": "returning", "seq": w.link_sup.rth_seq, "want": True}
    _lemit(-85, rth=_lrr)
    assert not w.link_box.take_back_btn.isHidden()
    assert "background" not in w.link_box.take_back_btn.styleSheet()   # not offered yet
    _lemit(-60, rth=_lrr)
    w.link_sup.fine_since -= 6.0
    _lemit(-60, rth=_lrr)
    assert w.link_sound.played[-1] == "link_good" and w.link_sup.offer
    assert "LINK FINE AGAIN" in w.map_view.link_banner.text()
    assert "background" in w.link_box.take_back_btn.styleSheet()
    assert w.link_box.text_of("Auto-return") == "RETURNING — link fine: Take back control"
    assert "rth_stop" not in _lsent and w.link_sup.state == _lk.RETURNING
    _rb.x, _rb.y = 20.0, 1.0
    _lsent.clear()
    w.link_box.take_back_btn.click()                                   # one press
    assert app.activeModalWidget() is None
    assert _lsent == [("target", 20.0, 1.0), "reclaim"], _lsent
    assert w.link_sup.state == _lk.HANDBACK
    _lsent.clear()
    _lemit(-60, rth={"state": "idle", "seq": 99})                     # MANUAL again
    assert _lsent == [("target", 20.0, 1.0), "enable"], _lsent
    assert w.link_sup.state == _lk.WATCH and not w.link_sup.motors_held
    assert w.link_box.take_back_btn.isHidden()
    # The GUARDIAN box's Take back control is one press too (no question).
    _lsent.clear()
    w.guardian_box.reclaim_button.setEnabled(True)
    w.guardian_box.reclaim_button.click()
    assert app.activeModalWidget() is None and _lsent == ["reclaim"], _lsent
    _lemit(-60)
    # (2026-12-03) An E-STOP outside a weak-link return (a link-loss takeover, or no
    # takeover at all) still tells the guardian: latched, never re-armed by it.
    w.link_sup.reset()
    _lemit(-60)
    _lsent.clear()
    w.bus.estop_state_changed.emit("estop")
    app.processEvents()
    assert _lsent == ["rth_estop"] and w.link_sup.rth_seq is not None, _lsent
    w.link_sup.reset()
    # Clear Paths empties the area; a run start (reset_experiment) does not.
    w.store.reset_experiment()
    assert w.store.link_area.cells
    w._on_clear_paths()
    assert not w.store.link_area.cells
    # The map draws the cells (the item, projected by the caller).
    w.map_view.link_area.set_cells([(0, 0, 3, 3, 1), (3, 0, 6, 3, 2), (0, 3, 3, 6, 1)])
    assert w.map_view.link_area.cell_counts() == (2, 1)
    # The box's "?" (2026-12-02): the summary with live values, the laptop-side settings.
    w.store.guardian.check = dict(w.store.guardian.check or {}, neutral=7.0, timeout=15.0)
    w.link_box.help_btn.click()
    _lh = w.link_help
    assert _lh is not None and _lh.isVisible() and not _lh.isModal()
    _lt = _lh.summary_text()
    assert "no laptop for 7 s" in _lt and "no laptop for 15 s" in _lt and "7 s*" not in _lt
    assert "below -75 dBm (WEAK)" in _lt and "for 5 s, the boat still heard" in _lt, _lt
    assert "Take back control" in _lt and "Release E-STOP" in _lt
    assert "The laptop does nothing meanwhile" in _lt and "boat disarmed" in _lt
    assert "On the autopilot: neutral 7 s, takeover 15 s." in _lh.boat_label.text()
    _lh_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_link_"))
    _lh_file = _lh_dir / "config.json"
    _lh_file.write_text(_json_lh.dumps({"link": {"router_password": "kept", "trigger_s": 5},
                                        "map": {"x": 1}}))
    os.chmod(_lh_file, 0o600)
    _lh.config_path = _lh_file
    _lh.fields["fair_dbm"].setValue(-60.0)                            # above GOOD: refused
    assert not _lh.apply_and_save() and w.cfg.link.fair_dbm == -75.0
    assert "levels must go down" in _lh.status.text()
    _lh.load_current()
    _lh.fields["trigger_s"].setValue(8.0)
    _lh.fields["sound"].setChecked(False)
    assert _lh.apply_and_save()
    assert w.cfg.link.trigger_s == 8.0 and w.cfg.link.sound is False and not w.link_sound.enabled
    _lsaved = _json_lh.loads(_lh_file.read_text())
    assert _lsaved["link"]["router_password"] == "kept" and _lsaved["map"] == {"x": 1}
    assert _lsaved["link"]["trigger_s"] == 8.0 and set(_lk.SETTING_NAMES) <= set(_lsaved["link"])
    assert (_lh_file.stat().st_mode & 0o777) == 0o600
    assert "for 8 s, the boat still heard" in _lh.summary_text()
    assert (_lk.LinkSupervisor(w.cfg.link).status(0.0, _smp(_lk.GOOD), _inp())[0]
            == "armed — after 8 s BAD")                              # the rules use it
    # (2026-12-02) The boat's delays: Apply guardian settings asks, sends, reports.
    _lh._confirm_guardian = lambda n, t: False
    _lh.neutral_spin.setValue(6.0)
    _lh.timeout_spin.setValue(25.0)
    _lsent.clear()
    assert not _lh.apply_guardian() and "cancelled" in _lh.guardian_status.text()
    _lh._confirm_guardian = lambda n, t: True
    _lh.neutral_spin.setValue(30.0)
    assert not _lh.apply_guardian() and "shorter" in _lh.guardian_status.text() and not _lsent
    _lh.neutral_spin.setValue(6.0)
    assert _lh.apply_guardian() and "Writing" in _lh.guardian_status.text()
    assert not _lh.guardian_btn.isEnabled()
    assert _lsent == [("guardian_params", {"neutral": 6.0, "timeout": 25.0})], _lsent
    _gp_seq = w._guardian_params_pending[0]
    w.store.guardian.ack = {"seq": _gp_seq, "cmd": "guardian_params", "ok": False,
                            "detail": "a run is active - stop it first"}
    w._on_tick()
    assert "NOT written: a run is active" in _lh.guardian_status.text()
    assert w.cfg.guardian.timeout_s == 15.0 and _lh.guardian_btn.isEnabled()
    assert _lh.apply_guardian()
    _gp_seq = w._guardian_params_pending[0]
    w.store.guardian.ack = {"seq": _gp_seq, "cmd": "guardian_params", "ok": True,
                            "detail": "written and read back: neutral after 6 s, takeover after 25 s"}
    w._on_tick()
    assert _lh.guardian_status.text().startswith("Written on the autopilot"), _lh.guardian_status.text()
    assert (w.cfg.guardian.neutral_s, w.cfg.guardian.timeout_s) == (6.0, 25.0)
    _gsaved = _json_lh.loads(_lh_file.read_text())
    assert _gsaved["guardian"] == {"neutral_s": 6.0, "timeout_s": 25.0}
    assert _gsaved["link"]["router_password"] == "kept"
    assert "no laptop for 25 s" in _lh.summary_text()
    assert _json_lh.loads(_genv(w.cfg)["BLUEBOAT_GUARDIAN"]) == {"neutral_s": 6.0,
                                                                 "timeout_s": 25.0}
    _lh.set_boat(7.0, 15.0)
    assert "DIFFERENT" in _lh.boat_label.text()
    _lh.set_boat(6.0, 25.0)
    _lh_file.write_text("{not json")                                  # never overwritten
    _lh.fields["trigger_s"].setValue(6.0)
    assert _lh.apply_and_save() and w.cfg.link.trigger_s == 6.0
    assert _lh_file.read_text() == "{not json" and "NOT saved" in _lh.status.text()
    _lh.fields["auto_return"].setChecked(False)
    _lh.config_path = None
    assert _lh.apply_and_save() and "auto-return is OFF" in _lh.summary_text()
    _lh.load_defaults()
    assert _lh.apply_and_save() and "this session" in _lh.status.text()
    assert _lk.settings_of(w.cfg.link) == _lk.settings_of(_LinkConfig()) and w.link_sound.enabled
    _lh.close()
    shutil.rmtree(_lh_dir, ignore_errors=True)
    _lcfg_file = Path(tempfile.mkdtemp(prefix="mcs_smoke_cfg_")) / "config.json"
    assert AppConfig.load(_lcfg_file).source_path == _lcfg_file
    assert getattr(AppConfig(), "source_path", None) is None
    shutil.rmtree(_lcfg_file.parent, ignore_errors=True)
    # A launch being terminated (MAVROS stopping) is no weak link: nothing alarms.
    w.launcher._state = "stopping"
    _lsent.clear()
    _lnow = len(w.link_sound.played)
    w.store.fcu_heartbeat_t = time.monotonic() - 10.0
    w._on_tick()
    assert len(w.link_sound.played) == _lnow and _lsent == []
    assert w.link_box.text_of("Auto-return").startswith("off: session")
    # Outside a real session the box hides and the supervisor forgets.
    _gm.launch_running = False
    w._on_tick()
    assert w.link_box.isHidden() and w.link_sup.state == _lk.WATCH
finally:
    (w.commands.send_guardian_command, w.commands.link_motors_off,
     w.commands.link_motors_on, w.commands.publish_manual_target) = _orig
    _gm.launch_running, _gm.simulation, _gm.replay, _gm.manual_target = _g_saved
    (_rb.fcu_connected, _rb.armed, _rb.fcu_mode, _rb.lat, _rb.lon, _rb.has_odom,
     _rb.x, _rb.y) = _r_saved
    _ss.active, _ss.motors_enabled, _ss.state, _ss.state_t = _ss_saved
    w.launcher._state = _l_state_saved
    w.store.guardian = None
    w.store.fcu_heartbeat_t = None
    w.store.link_area.clear()
    w.link_sup.reset()
    _lk.apply_settings(w.cfg.link, _lk.settings_of(_LinkConfig()))
    w.link_sound.enabled = w.cfg.link.sound
    w.cfg.guardian.neutral_s, w.cfg.guardian.timeout_s = 7.0, 15.0
    w._guardian_params_pending = None
    if w.link_help is not None:
        w.link_help.close()
    w.map_view.hide_link_banner()
    w.map_view.clear_manual_target()
    w.toolbar.set_manual_target_active(False)
    w._on_tick()
print("link ok")

# --- BlueBoat-Perception companion (2026-10-16, by the user's order) --------
# Started for every personalized-world Gazebo run (Session row: normal or
# dataset creation) and every real-robot launch (always normal); never for
# the empty world (no sonar) or a bag replay. Additive: no existing launch's
# command line changes.
import dataclasses as _pdc

from mcs.gui.dialogs.launch_dialog import LaunchDialog as _PLD
from mcs.ros import launch_manager as _plm
from mcs.ros.launch_manager import LaunchParameters as _PLP
from mcs.ros.launch_manager import perception_command as _pcmd
from mcs.ros.launch_manager import perception_dataset_name as _pname

_pc_cfg = AppConfig()
_pt0 = time.mktime((2026, 10, 16, 10, 0, 0, 0, 0, -1))
_PBASE = ["ros2", "launch", "blueboat_perception", "perception_launch.py"]
assert _pcmd(_pc_cfg, _PLP(simulation=True, world_dir="/w/a"), now=_pt0) == \
    _PBASE + ["mode:=normal", "world_dir:=/w/a", "use_sim_time:=true"]
_pc = _pcmd(_pc_cfg, _PLP(simulation=True, world_dir="/w/a", note="dam test",
                          perception_mode="dataset"), now=_pt0)
assert _pc == _PBASE + ["mode:=dataset",
                        "dataset_name:=2026_10_16-10_00_00-sim-dam-test",
                        "world_dir:=/w/a", "use_sim_time:=true"], _pc
assert _pname(_PLP(simulation=True), _pt0) == "2026_10_16-10_00_00-sim"
# A real-robot launch: always normal, whatever the field says.
assert _pcmd(_pc_cfg, _PLP(session=True, perception_mode="dataset")) == \
    _PBASE + ["mode:=normal"]
# Never the empty world, never a replay, never when disabled.
assert _pcmd(_pc_cfg, _PLP(simulation=True)) is None
assert _pcmd(_pc_cfg, _PLP(simulation=True, perception_mode="dataset")) is None
assert _pcmd(_pc_cfg, _PLP(simulation=True, replay_bag="/b", world_dir="/w/a")) is None
_pc_cfg.perception.enabled = False
assert _pcmd(_pc_cfg, _PLP(session=True)) is None
_pc_cfg.perception.enabled = True
# The field is no launch argument: every target's command line is unchanged.
for _pp0 in (_PLP(session=True, trajectory="from_yaml:/s.yaml"), _PLP(simulation=True),
             _PLP(simulation=True, world_dir="/w/a", controller_type="PID"),
             _PLP(simulation=True, replay_bag="/b")):
    _pp1 = _pdc.replace(_pp0, perception_mode="dataset")
    assert _pp1.to_cli() == _pp0.to_cli()
    assert not any("mode:=" in a and "session_mode" not in a for a in _pp1.to_cli())
    assert _plm.launch_target(_pc_cfg.launch, _pp1) == _plm.launch_target(_pc_cfg.launch, _pp0)
    assert _plm.companion_command(_pc_cfg, _pp1) == _plm.companion_command(_pc_cfg, _pp0)

# LaunchManager: best effort, with a console line for the two refusals.
_pl_out: list[str] = []
_pl_bus = SignalBus()
_pl_bus.launch_output.connect(_pl_out.append)
_pl = _plm.LaunchManager(_pc_cfg, _pl_bus)
_pl_started: list = []
_pl._start_companion = lambda tag, cmd, cwd, why: _pl_started.append((tag, cmd))
_pl._start_perception(_PLP(simulation=True, perception_mode="dataset"), Path("/tmp"))
assert not _pl_started and "no sonar" in _pl_out[-1]
_orig_avail = _plm._ros_package_available
try:
    _plm._ros_package_available = lambda name: False
    _pl._start_perception(_PLP(session=True), Path("/tmp"))
    assert not _pl_started and "not found" in _pl_out[-1]
    _plm._ros_package_available = lambda name: None      # unknown: try anyway
    _pl._start_perception(_PLP(simulation=True, world_dir="/w/a"), Path("/tmp"))
    assert _pl_started == [("perception", _PBASE + ["mode:=normal", "world_dir:=/w/a",
                                                    "use_sim_time:=true"])]
finally:
    _plm._ros_package_available = _orig_avail

# The launch dialog's Session row: Gazebo + Controller only, round-tripped.
_pd = _PLD(cfg, None)
assert not _pd._session.isVisibleTo(_pd)                  # Real robot first
_pd._mode.setCurrentText("Gazebo simulation")
assert _pd._session.isVisibleTo(_pd) and _pd._session.currentData() == "normal"
assert _pd.parameters().perception_mode == "normal"
_pd._session.setCurrentIndex(_pd._session.findData("dataset"))
_pd_par = _pd.parameters()
assert _pd_par.simulation and _pd_par.perception_mode == "dataset"
_pd2 = _PLD(cfg, _pd_par)
assert _pd2._session.currentData() == "dataset"
_pd2._source.setCurrentText("From a ros2bag")
assert not _pd2._session.isVisibleTo(_pd2)
assert _pd2.parameters().perception_mode == "normal"
_pd2._source.setCurrentText("Controller")
_pd2._mode.setCurrentText("Real robot")
assert not _pd2._session.isVisibleTo(_pd2)
assert _pd2.parameters().perception_mode == "normal"
_pd.deleteLater()
_pd2.deleteLater()
print("perception ok")

# --- Sonar model + ray-cast slow-down (owner, 2026-11-07) ---
# The world launch alone has a sonar, so only its branch emits
# sonar_renderer:= / real_time_factor:=, and only for the ray-cast: every
# geometric command line is exactly as before. The station clock follows
# /clock in a simulation launch (never replay / real) so a slowed run reads
# in sim seconds.
from mcs.core.clock import StationClock as _SC
from mcs.core.clock import sim_badge as _sbadge
from mcs.ros.launch_manager import RENDERER_GEOMETRIC as _RG
from mcs.ros.launch_manager import RENDERER_RAYCAST as _RR
from mcs.ros.launch_manager import drop_sonar_choice_without_world as _drop

for _sp0 in (_PLP(session=True, trajectory="from_yaml:/s.yaml"), _PLP(simulation=True),
             _PLP(simulation=True, world_dir="/w/a", controller_type="PID"),
             _PLP(simulation=True, replay_bag="/b")):
    _sp1 = _pdc.replace(_sp0, sonar_renderer=_RG, real_time_factor=1.0)
    assert _sp1.to_cli() == _sp0.to_cli()
    assert not any("sonar_renderer" in a or "real_time_factor" in a for a in _sp0.to_cli())
_spw = _PLP(simulation=True, world_dir="/w/a", controller_type="PID",
            sonar_renderer=_RR, real_time_factor=0.1, extra_args={"foo": "1"})
_spc = _spw.to_cli()
assert _spc[-3:] == ["sonar_renderer:=raycast", "real_time_factor:=0.100", "foo:=1"], _spc
assert _spw.slowed()
for _sp0 in (_PLP(simulation=True, sonar_renderer=_RR, real_time_factor=0.1),
             _PLP(simulation=True, replay_bag="/b", sonar_renderer=_RR, real_time_factor=0.1),
             _PLP(session=True, sonar_renderer=_RR, real_time_factor=0.1)):
    assert not any("sonar_renderer" in a or "real_time_factor" in a for a in _sp0.to_cli())
# No world chosen: geometric at x1, said once.
_spe = _PLP(simulation=True, sonar_renderer=_RR, real_time_factor=0.05)
assert _drop(_spe) and _spe.sonar_renderer == _RG and _spe.real_time_factor == 1.0
assert not _drop(_spe) and not _drop(_pdc.replace(_spw))

# Dialog rows: Gazebo + Controller only; Slow-down only for the ray-cast.
# (default_variant "" = the pre-2026-11-24 Geometric default this block pins.)
_sd = _PLD(_pdc.replace(cfg, sim_speed=_pdc.replace(cfg.sim_speed, default_variant="")), None)
assert not _sd._sonar_model.isVisibleTo(_sd) and not _sd._slowdown.isVisibleTo(_sd)
_sd._mode.setCurrentText("Gazebo simulation")
assert _sd._sonar_model.isVisibleTo(_sd) and not _sd._slowdown.isVisibleTo(_sd)
assert _sd.parameters().sonar_renderer == _RG and _sd.parameters().real_time_factor == 1.0
assert (_sd._slowdown.minimum(), _sd._slowdown.maximum()) == (0.01, 4.0)
from mcs.gui.dialogs.launch_dialog import slowdown_hint as _shint

assert "faster than real time" in _shint(2.0) and "slower" not in _shint(2.0)
assert "20 Hz in sim time" in _shint(2.0) and "10x slower" in _shint(0.1)
assert abs(_sd._slowdown.value() - cfg.sim_speed.rtf_default) < 1e-9
_sd._sonar_model.setCurrentIndex(_sd._sonar_model.findData(_RR))
assert _sd._slowdown.isVisibleTo(_sd) and "20 Hz in sim time" in _sd._hint.text()
_sd._slowdown.setValue(0.025)
_sd_par = _sd.parameters()
assert _sd_par.sonar_renderer == _RR and abs(_sd_par.real_time_factor - 0.025) < 1e-9
_sd._slowdown.setValue(0.001)                       # clamped to the range
assert abs(_sd._slowdown.value() - 0.01) < 1e-9
_sd2 = _PLD(cfg, _sd_par)                           # restored
assert _sd2._sonar_model.currentData() == _RR and abs(_sd2._slowdown.value() - 0.025) < 1e-9
_sd2._source.setCurrentText("From a ros2bag")       # a replay has no sonar choice
assert not _sd2._sonar_model.isVisibleTo(_sd2) and not _sd2._slowdown.isVisibleTo(_sd2)
assert _sd2.parameters().sonar_renderer == _RG
_sd2._source.setCurrentText("Controller")
_sd2._mode.setCurrentText("Real robot")
assert not _sd2._slowdown.isVisibleTo(_sd2) and _sd2.parameters().real_time_factor == 1.0
_sd.deleteLater()
_sd2.deleteLater()

# Ray-cast variants (owner, 2026-11-09): profiles with a `variant:` block are
# listed after the unchanged Geometric / Ray-cast items and launched with
# sonar_config:=<path>; plain Ray-cast and geometric command lines unchanged.
import tempfile as _tfv

from mcs.core.sonar_variants import list_variants as _lv
from mcs.core.sonar_variants import read_variant as _rv

with _tfv.TemporaryDirectory() as _vdir:
    _vd = Path(_vdir)
    (_vd / "raycast_zz_sonar.yaml").write_text(
        "renderer: raycast\nvariant: {label: 'Ray-cast - test', order: 5, "
        "description: 'a test variant'}\nraycast: {}\n")
    (_vd / "raycast_plain_sonar.yaml").write_text("renderer: raycast\nraycast: {}\n")
    (_vd / "broken_sonar.yaml").write_text("renderer: [raycast\n")
    (_vd / "geo_sonar.yaml").write_text("renderer: geometric\nvariant: {label: x}\n")
    _vs = _lv([_vd])
    assert [v.file for v in _vs] == ["raycast_zz_sonar.yaml"], _vs
    assert _vs[0].label == "Ray-cast - test" and _vs[0].order == 5
    assert _rv(_vd / "missing.yaml") is None
    _vpar = _PLP(simulation=True, world_dir="/w/a", controller_type="PID",
                 sonar_renderer=_RR, real_time_factor=0.5,
                 sonar_profile=_vs[0].path, extra_args={"foo": "1"})
    assert _vpar.to_cli()[-4:] == ["sonar_renderer:=raycast", "real_time_factor:=0.500",
                                   f"sonar_config:={_vs[0].path}", "foo:=1"], _vpar.to_cli()
    _vpe = _pdc.replace(_vpar, world_dir="")
    assert _drop(_vpe) and _vpe.sonar_profile == "" and _vpe.sonar_renderer == _RG
    # Dialog: the variant is an item after the two existing ones, ray-cast,
    # with its tooltip; chosen, it reaches the parameters; restored.
    _cfgv = _pdc.replace(cfg, sim_speed=_pdc.replace(cfg.sim_speed, variant_dirs=[str(_vd)]))
    _sv = _PLD(_cfgv, None)
    _sv._mode.setCurrentText("Gazebo simulation")
    assert [_sv._sonar_model.itemText(i) for i in range(2)] == ["Geometric", "Ray-cast"]
    _vi = _sv._sonar_model.findText("Ray-cast - test")
    assert _vi >= 2 and _sv._sonar_model.itemData(
        _vi, Qt.ItemDataRole.ToolTipRole) == "a test variant"
    _sv._sonar_model.setCurrentIndex(_sv._sonar_model.findData(_RR))
    assert _sv.parameters().sonar_profile == ""          # plain Ray-cast: no profile
    _sv._sonar_model.setCurrentIndex(_vi)
    assert _sv._slowdown.isVisibleTo(_sv) and "no ping is ever lost" in _sv._hint.text()
    _svp = _sv.parameters()
    assert _svp.sonar_renderer == _RR and _svp.sonar_profile == _vs[0].path
    _sv2 = _PLD(_cfgv, _svp)
    assert _sv2._sonar_model.currentIndex() == _vi
    _sv.deleteLater()
    _sv2.deleteLater()
    # Hidden variants and the preselected variant (owner, 2026-11-24).
    _cfgh = _pdc.replace(cfg, sim_speed=_pdc.replace(
        cfg.sim_speed, variant_dirs=[str(_vd)], hidden_variants=["raycast_zz_sonar.yaml"],
        default_variant=""))
    _sh = _PLD(_cfgh, None)
    assert _sh._sonar_model.findText("Ray-cast - test") < 0
    _sh.deleteLater()
    _cfgd = _pdc.replace(cfg, sim_speed=_pdc.replace(
        cfg.sim_speed, variant_dirs=[str(_vd)], hidden_variants=[],
        default_variant="raycast_zz_sonar.yaml"))
    _sdv = _PLD(_cfgd, None)
    _sdv._mode.setCurrentText("Gazebo simulation")
    assert _sdv._sonar_model.currentText() == "Ray-cast - test"
    assert _sdv._slowdown.isVisibleTo(_sdv)
    assert _sdv.parameters().sonar_profile == _vs[0].path
    _sdv.deleteLater()
# The simulator's own variants, when the superproject checkout is beside us.
_simcfg = (Path(__file__).resolve().parent.parent / "BlueBoat-SSS-Sim"
           / "blueboat_sss_sim" / "config")
if _simcfg.is_dir():
    _names = {v.file for v in _lv([_simcfg])}
    assert {"raycast_live_sonar.yaml", "raycast_fast_sonar.yaml"} <= _names, _names
    assert "raycast_default_sonar.yaml" not in _names     # the plain Ray-cast item
    # Default config (owner, 2026-11-24): brackets hidden, harbour-fast preselected.
    _sdf = _PLD(cfg, None)
    _sdf._mode.setCurrentText("Gazebo simulation")
    _menu = {Path(str(_sdf._sonar_model.itemData(i)).partition("|")[2]).name
             for i in range(_sdf._sonar_model.count())}
    assert not (_menu & set(cfg.sim_speed.hidden_variants)), _menu
    assert _sdf.parameters().sonar_profile.endswith("/raycast_harbour_fast_sonar.yaml")
    _sdf.deleteLater()
print("sonar variant filter ok")

# Station clock: monotonic until fed while following; sim-paced; wall pace
# after a stall; never backwards; ignored when not following (real, replay).
_c = _SC(stall_s=3.0)
assert _c.now(5.0) == 5.0
_c.feed(10.0, 6.0)
assert _c.now(7.0) == 7.0 and not _c.sim_paced         # not following
_c.set_follow(True)
_c.feed(100.0, 1000.0)
assert _c.now(1000.0) == 1000.0                         # continuous at the switch
for _k in range(1, 21):
    _c.feed(100.0 + 0.1 * _k, 1000.0 + _k)              # x0.1, one /clock per wall s
assert abs(_c.now(1020.0) - 1002.0) < 1e-6 and abs(_c.ratio - 0.1) < 0.005
_vs = _c.now(1023.0)                                    # 3 s interpolation, then
assert abs(_c.now(1033.0) - _vs - 10.0) < 1e-6          # wall pace when stalled
assert _c.stalled(1033.0)
_c.feed(0.0, 1034.0)                                    # Gazebo restarted
assert _c.now(1034.0) >= _vs
_t, _lvl = _sbadge(_c, 0.1, 0.2, mono_s=1034.0)
assert _t.startswith("SIM x0.100")
_c.set_follow(False)
assert _sbadge(_c, 0.1) == ("", "") and not _c.sim_paced
_c.set_follow(True)
assert _sbadge(_c, None)[0] == "SIM x1 · waiting for /clock"
assert _sbadge(_c, 2.0)[0].startswith("SIM x2.000")          # above x1 (2026-11-10)
for _k in range(40):
    _c.feed(0.01 * _k, 2000.0 + 0.1 * _k)               # measured x0.1 vs asked x1
assert _sbadge(_c, 1.0, 0.2, mono_s=2003.9)[1] == "warn"
# The process-wide clock is the store's: not following outside a launch.
from mcs.core.clock import station_clock as _stc
from mcs.models.store import now_mono as _nm

assert not _stc().following and abs(_nm() - time.monotonic()) < 0.5
print("sim speed ok")

# =========================================================================
# THE PINGER (owner order, 2026-11-24): Control's pinger_estimator publishes
# a FILTERED estimate (world frame) beside the LEGACY vector; the station
# shows both, chooses the run's pinger mode / source / filter, waits for the
# estimator's echo before START RUN, and the designer's single loop box is
# split in two. Every block below is self-contained (own stubs / temp dirs).
# =========================================================================

# --- Pinger filter schema: Control's DATA file, read, never imported (N9) ---
from mcs.core import pinger_filter as _pf

_pschema = _pf.load_schema_or_none(cfg.pinger.schema_file, cfg.pinger.schema_checkout)
assert _pschema is not None, _pf.schema_candidates(cfg.pinger.schema_file,
                                                   cfg.pinger.schema_checkout)
assert "pinger_params" not in sys.modules and not any(
    m.startswith("blueboat_control") for m in sys.modules), "Control imported (N9)"
_praw = _yaml.safe_load(_pschema.path.read_text())
assert _pschema.group_names() == _praw["groups"]
assert list(_pschema.parameters) == list(_praw["parameters"])
assert _pschema.preset_values("slow_rov") == _pschema.defaults()       # defaults = slow_rov
_pst_vals = _pschema.preset_values("static_target")
assert _pst_vals["model"] == "static" and _pst_vals["v_max"] == 0.0
assert _pf.validate(_pschema.defaults(), _pschema)[1] == []


def _pprobs(**kw):
    _v = _pschema.defaults()
    _v.update(kw)
    return _pf.validate(_v, _pschema)[1]


assert any("y_sign" in _p for _p in _pprobs(y_sign=0))
assert any("z_sign" in _p for _p in _pprobs(z_sign=0))
assert _pprobs(y_sign=-1, z_sign=-1) == []
assert _pprobs(gate_hard=3.0, gate_soft=5.0) == ["gate_hard must be >= gate_soft"]
assert _pprobs(stale_timeout_s=1.0, coast_after_s=2.0) == [
    "stale_timeout_s must be >= coast_after_s"]
assert any("not one of" in _p for _p in _pprobs(robust="magic"))
assert any("above the maximum" in _p for _p in _pprobs(latency_s=99.0))
assert any("below the minimum" in _p for _p in _pprobs(min_receivers=-1))
assert any("is not a int" in _p for _p in _pprobs(init_n=2.5))
assert any("unknown parameter" in _p for _p in _pprobs(lattency_s=1.0))
assert _pf.same_params({"a": 1, "b": True}, {"a": 1.0, "b": True})
assert not _pf.same_params({"a": 1}, {"a": 1, "c": 2})
assert not _pf.same_params({"b": True}, {"b": 1})
assert _pf.filter_block(_pschema, "static_target") == {"preset": "static_target",
                                                       "params": _pst_vals}
assert _pf.filter_block(None, "slow_rov") == {"preset": "slow_rov", "params": {}}
_pfd = Path(tempfile.mkdtemp(prefix="mcs_smoke_pf_"))
try:
    _cust = _pschema.preset_values("slow_rov")
    _cust["latency_s"] = 1.2
    _pf.write_param_file(_pfd / "a.yaml", "custom", _cust)
    _pdoc = _yaml.safe_load((_pfd / "a.yaml").read_text())
    assert (_pdoc["schema"], _pdoc["preset"], _pdoc["params"]) == (
        _pf.SCHEMA_ID, "custom", _cust)
    _pdoc["hash"] = "0123456789abcdef"       # Control writes one: ignored on load
    (_pfd / "b.yaml").write_text(_yaml.safe_dump(_pdoc))
    assert _pf.read_param_file(_pfd / "b.yaml", _pschema) == ("custom", _cust)
    # A partial file applies over the preset it names (Control's order).
    (_pfd / "c.yaml").write_text(_yaml.safe_dump(
        {"schema": _pf.SCHEMA_ID, "preset": "static_target",
         "params": {"latency_s": 0.5}}))
    _pcp, _pcv = _pf.read_param_file(_pfd / "c.yaml", _pschema)
    assert _pcp == "static_target" and _pcv["model"] == "static" and _pcv["latency_s"] == 0.5
    (_pfd / "d.yaml").write_text(_yaml.safe_dump({"params": {"y_sign": 0}}))
    try:
        _pf.read_param_file(_pfd / "d.yaml", _pschema)
        raise AssertionError("an invalid parameter file was accepted")
    except ValueError as _exc:
        assert "y_sign" in str(_exc), _exc
finally:
    shutil.rmtree(_pfd, ignore_errors=True)
print("pinger schema ok")

# --- Advanced panel: generated from the schema; invalid blocked; reset; YAML ---
from PySide6.QtWidgets import QCheckBox as _QCB
from PySide6.QtWidgets import QComboBox as _QCMB
from PySide6.QtWidgets import QDialogButtonBox as _QDBB
from PySide6.QtWidgets import QDoubleSpinBox as _QDSB
from PySide6.QtWidgets import QSpinBox as _QSB
from PySide6.QtWidgets import QWidget as _QW

from mcs.gui.dialogs.pinger_filter_dialog import PingerFilterDialog, PingerForm

_pa_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pa_"))
try:
    _pa_cfg = AppConfig()
    _pa_cfg.pinger.filter_dir = str(_pa_dir / "pf")
    _pad = PingerFilterDialog(_pa_cfg, _pschema, "slow_rov")
    # One row per schema parameter, one group box per schema group, in order.
    assert list(_pad.editors) == list(_pschema.parameters)
    assert _pad.groups == [g for g in _pschema.group_names() if _pschema.names_in_group(g)]
    for _n, _spec in _pschema.parameters.items():
        _ed = _pad.editors[_n]
        assert _pad.units[_n].text() == str(_spec.get("unit") or ""), _n
        assert _ed.toolTip() == _spec["description"] == _pad.labels[_n].toolTip(), _n
        if _spec["type"] == "bool":
            assert isinstance(_ed, _QCB), _n
        elif _spec["type"] == "enum":
            assert isinstance(_ed, _QCMB), _n
            assert [_ed.itemText(i) for i in range(_ed.count())] == [
                str(c) for c in _spec["choices"]], _n
        elif _spec["type"] == "int":
            assert isinstance(_ed, _QSB), _n
            assert (_ed.minimum(), _ed.maximum()) == (_spec["min"], _spec["max"]), _n
        else:
            assert isinstance(_ed, _QDSB), _n
            assert abs(_ed.minimum() - _spec["min"]) < 1e-9, _n
            assert abs(_ed.maximum() - _spec["max"]) < 1e-9, _n
    _pa_ok = _pad._buttons.button(_QDBB.StandardButton.Ok)
    assert _pad.values() == _pschema.preset_values("slow_rov") and _pa_ok.isEnabled()
    assert _pad.result_block() == {"preset": "slow_rov",
                                   "params": _pschema.preset_values("slow_rov")}
    # Invalid values are blocked, with the reason shown.
    _pad.editors["y_sign"].setValue(0)
    assert not _pa_ok.isEnabled() and "y_sign" in _pad._problem.text()
    _pad.accept()
    assert _pad.result() == 0, "an invalid set was accepted"
    _pad.editors["y_sign"].setValue(-1)
    assert _pa_ok.isEnabled() and _pad._problem.text() == ""
    _pad.editors["gate_hard"].setValue(2.0)               # below gate_soft 5.99
    assert not _pa_ok.isEnabled()
    assert "gate_hard must be >= gate_soft" in _pad._problem.text()
    _pad.editors["gate_hard"].setValue(18.42)
    _pad.editors["stale_timeout_s"].setValue(1.0)         # below coast_after_s 2
    assert "stale_timeout_s must be >= coast_after_s" in _pad._problem.text()
    # Reset to preset.
    _pad.reset_to_preset()
    assert _pad.values() == _pschema.preset_values("slow_rov") and _pa_ok.isEnabled()
    assert not _pad.is_custom()
    # An edit makes the set "custom".
    _pad.editors["latency_s"].setValue(1.2)
    _pa_blk = _pad.result_block()
    assert _pa_blk["preset"] == "custom" and _pa_blk["params"] == _cust
    # Save / load round trip in the pinger_filter directory (created on demand).
    _pa_file = _pad.save_yaml(_pad.filter_dir() / "trial.yaml")
    assert _pa_file.parent == _pa_dir / "pf" and _pa_file.is_file()
    _pad.reset_to_preset()
    assert _pad.load_yaml(_pa_file) is None and _pad.values() == _cust
    # A refused file changes nothing.
    (_pa_dir / "bad.yaml").write_text(_yaml.safe_dump({"params": {"gate_hard": 1.0}}))
    _pa_before = _pad.values()
    _pa_why = _pad.load_yaml(_pa_dir / "bad.yaml")
    assert _pa_why and "gate_hard" in _pa_why and _pad.values() == _pa_before
    # Another preset loads its values.
    _pad._preset.setCurrentText("static_target")
    assert _pad.values() == _pst_vals and _pad.result_block()["preset"] == "static_target"
    _pad.deleteLater()
    # The shared dialog rows take the panel's result as the configure block.
    _pa_host = _QW()
    _pform = PingerForm(_pa_cfg, _pa_host)
    assert _pform.filter_block() == {"preset": "slow_rov",
                                     "params": _pschema.preset_values("slow_rov")}
    _pform.apply_advanced("slow_rov", _pa_blk)
    assert _pform.is_custom() and _pform.filter_block() == {"preset": "custom",
                                                            "params": _cust}
    assert "1 value(s) changed" in _pform.note.text(), _pform.note.text()
    _pform.preset.setCurrentText("static_target")        # a new preset drops edits
    assert not _pform.is_custom() and _pform.filter_block()["preset"] == "static_target"
    _pa_host.deleteLater()
finally:
    shutil.rmtree(_pa_dir, ignore_errors=True)
print("pinger advanced ok")

# --- Field tuning tab: one card per schema field_tuning entry, picture, texts,
# slider <-> value <-> expert editor, live effect line (the checkout's schema:
# the source of the cards, whatever the installed share holds) ---
_ft_schema = _pf.load_schema(Path(cfg.pinger.schema_checkout))
assert _ft_schema.tuning, "the checkout schema has no field_tuning cards"
_ft = PingerFilterDialog(AppConfig(), _ft_schema, "slow_rov")
assert _ft.tabs.tabText(0) == "Field tuning" and _ft.tabs.currentIndex() == 0
assert _ft.tabs.tabText(1).startswith("All parameters")
assert list(_ft.cards) == [c["title"] for c in _ft_schema.tuning]
for _c in _ft_schema.tuning:
    _card = _ft.cards[_c["title"]]
    assert _card.picture is not None and not _card.picture.full.isNull(), _c["title"]
    assert list(_card.rows) == list(_c["params"])
    for _n in _c["params"]:
        _ed, _sl, _eff = _card.rows[_n]
        assert _ed.value() == _ft.editors[_n].value(), _n           # starts at the preset
        assert _eff.text().startswith("="), (_n, _eff.text())
        assert (_sl is not None) == (_ft_schema.slider_range(_c, _n) is not None), _n
# Slider -> value -> the expert editor, the result block and the effect line.
_fd = _ft.cards["Fix delay"]
_fd.rows["latency_s"][1].setValue(0)
assert _ft.editors["latency_s"].value() == 0.0 and _ft.values()["latency_s"] == 0.0
assert _ft.is_custom() and _ft.result_block()["params"]["latency_s"] == 0.0
assert _fd.rows["latency_s"][2].text().startswith("▼"), _fd.rows["latency_s"][2].text()
# A log slider lands on readable values inside its range.
_ag = _ft.cards["Agility"]
_ag.rows["sigma_a"][1].setValue(1000)
assert _ft.values()["sigma_a"] == 0.5 and _ag.rows["sigma_a"][2].text().startswith("▲")
_ag.rows["sigma_a"][1].setValue(0)
assert _ft.values()["sigma_a"] == 0.001
# Expert editor -> card (value and slider), outside the slider's range too.
_ft.editors["v_max"].setValue(4.5)
_tv = _ft.cards["Top speed"]
assert _tv.rows["v_max"][0].value() == 4.5 and _tv.rows["v_max"][1].value() == 1000
# An int knob, and a two-parameter card.
_ft.cards["Jump to a new place"].rows["reinit_n"][0].setValue(6)
assert _ft.values()["reinit_n"] == 6
# An invalid pair typed on a card blocks OK like on the expert tab.
_gu = _ft.cards["When to give up"]
_gu.rows["stale_timeout_s"][0].setValue(1.0)                  # below coast_after_s 2
assert not _ft._buttons.button(_QDBB.StandardButton.Ok).isEnabled()
_gu.rows["stale_timeout_s"][0].setValue(6.0)
# Reset to preset puts every card back on the preset.
_ft.reset_to_preset()
assert not _ft.is_custom()
assert all(_e.text().startswith("=") for _cd in _ft.cards.values()
           for _e in (r[2] for r in _cd.rows.values()))
assert _fd.rows["latency_s"][0].value() == 1.5
_ft.deleteLater()
print("pinger field tuning ok")

# --- Pinger modes in BOTH dialogs: path list, "(no path)", MPC gating ---
from mcs.gui.dialogs.launch_dialog import NO_PATH, path_end_text
from mcs.gui.dialogs.launch_dialog import LaunchDialog as _PMLD
from mcs.gui.dialogs.mission_update_dialog import MissionUpdateDialog as _MUD
from mcs.ros.launch_manager import write_pinger_filter_file

_pm_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pm_"))
try:
    _pm_cfg = AppConfig()
    _pm_cfg.designer.trajectories_dir = str(_pm_dir)
    _pm_cfg.launch.session_trajectory_file = str(_pm_dir / ".session" / "run.yaml")
    _pm_cfg.pinger.filter_dir = str(_pm_dir / "pf")
    # Two paths: one ends where it began (Return to start), one repeats.
    _pm_m = MissionModel()
    _pm_m.from_dict({"name": "e", "speed": 0.5, "close_path": True, "repeat": False,
                     "items": []})
    for _x, _y in ((0.0, 0.0), (8.0, 0.0), (8.0, 6.0)):
        _pm_m.add_waypoint(_x, _y)
    _pm_end = io_yaml.save_mission(_pm_dir, "ends", _pm_m, sample_mission(_pm_m, 0.25))
    _pm_m.close_path, _pm_m.repeat = False, True
    _pm_rep = io_yaml.save_mission(_pm_dir, "repeats", _pm_m, sample_mission(_pm_m, 0.25))
    assert path_end_text(_pm_cfg, _pm_end) == "ends — holds the final pose · returns to start"
    assert path_end_text(_pm_cfg, _pm_rep) == "repeats forever (loop: true)"

    def _cdata(c):
        return [c.itemData(i) for i in range(c.count())]

    # Launch dialog, real robot.
    _ld = _PMLD(_pm_cfg, None)
    _ld._mode.setCurrentText("Real robot")
    _ld_mpc = _ld._controller.findText("MPC")
    assert [_ld._pinger.mode.itemText(i) for i in range(3)] == [
        "Off", "Follow pinger (no path)", "Log pinger only"]
    for _mode in ("off", "follow", "log", "off"):
        _ld._pinger.set_mode(_mode)
        assert _ld._trajectory.isEnabled() == (_mode != "follow"), _mode
        assert (NO_PATH in _cdata(_ld._trajectory)) == (_mode != "follow"), _mode
        assert _ld._controller.model().item(_ld_mpc).isEnabled() == (_mode != "follow")
        assert _ld._pinger.mode.isVisibleTo(_ld)
        # Source and filter only with the pinger on.
        assert _ld._pinger.filter_row.isVisibleTo(_ld) == (_mode != "off"), _mode
        assert _ld._pinger.source.isVisibleTo(_ld) == (_mode != "off"), _mode
    # Off: the first designer path is preselected, "(no path)" is offered.
    assert _ld._trajectory.currentData() not in (None, NO_PATH)
    _ld._trajectory.setCurrentIndex(_ld._trajectory.findData(NO_PATH))
    _lp = _ld.parameters()
    assert (_lp.pinger_mode, _lp.has_path, _lp.session_source, _lp.use_pinger) == (
        "off", False, "", False)
    assert "has_path:=False" in _lp.to_cli() and "pinger_mode:=off" in _lp.to_cli()
    _ld2 = _PMLD(_pm_cfg, _lp)
    assert _ld2._pinger.mode_value() == "off" and _ld2._trajectory.currentData() == NO_PATH
    assert not _ld2._pinger.filter_row.isVisibleTo(_ld2)
    _ld2.deleteLater()
    # Off + a path: any controller; the path's end is shown read-only.
    _ld._controller.setCurrentText("MPC")
    _ld._trajectory.setCurrentIndex(_ld._trajectory.findData(str(_pm_end)))
    assert _ld._path_end.text() == path_end_text(_pm_cfg, _pm_end)
    _lp = _ld.parameters()
    assert (_lp.pinger_mode, _lp.has_path, _lp.use_pinger, _lp.controller_type) == (
        "off", True, False, "MPC")
    assert _lp.session_source == str(_pm_end)
    for _a in ("pinger_mode:=off", "has_path:=True", "pinger_source:=filter",
               "pinger_preset:=slow_rov", "use_pinger:=False", "session_mode:=True"):
        assert _a in _lp.to_cli(), (_a, _lp.to_cli())
    assert not any(a.startswith("pinger_filter_yaml") for a in _lp.to_cli())
    # Log + "(no path)": any controller, has_path false.
    _ld._pinger.set_mode("log")
    assert _ld._controller.currentText() == "MPC"
    _ld._trajectory.setCurrentIndex(_ld._trajectory.findData(NO_PATH))
    assert _ld._path_end.text() == "no path"
    _lp = _ld.parameters()
    assert (_lp.pinger_mode, _lp.has_path, _lp.session_source, _lp.use_pinger) == (
        "log", False, "", False)
    assert "has_path:=False" in _lp.to_cli() and "pinger_mode:=log" in _lp.to_cli()
    # Log + a path: a path run that also logs the pinger.
    _ld._trajectory.setCurrentIndex(_ld._trajectory.findData(str(_pm_rep)))
    _lp = _ld.parameters()
    assert (_lp.has_path, _lp.session_source) == (True, str(_pm_rep))
    assert _ld._path_end.text() == "repeats forever (loop: true)"
    # Follow: no path, MPC left for PID.
    _ld._pinger.set_mode("follow")
    _lp = _ld.parameters()
    assert _lp.use_pinger and _lp.session_source == "" and _lp.controller_type == "PID"
    assert "pinger_mode:=follow" in _lp.to_cli() and "use_pinger:=True" in _lp.to_cli()
    # Source and filter block.
    _ld._pinger.set_source("legacy")
    assert "pinger_source:=legacy" in _ld.parameters().to_cli()
    assert _ld.parameters().pinger_filter == _pf.filter_block(_ld._pinger.schema, "slow_rov")
    # The next dialog restores the last choice (Log, no path, legacy).
    _ld._pinger.set_mode("log")
    _ld._trajectory.setCurrentIndex(_ld._trajectory.findData(NO_PATH))
    _ld2 = _PMLD(_pm_cfg, _ld.parameters())
    assert _ld2._pinger.mode_value() == "log" and _ld2._trajectory.currentData() == NO_PATH
    assert _ld2._pinger.source_value() == "legacy"
    _ld2.deleteLater()
    # Hidden in simulation: no pinger in a Gazebo graph, no pinger argument.
    _ld._mode.setCurrentText("Gazebo simulation")
    assert not _ld._pinger.mode.isVisibleTo(_ld)
    assert not _ld._pinger.filter_row.isVisibleTo(_ld)
    assert NO_PATH not in _cdata(_ld._trajectory) and _ld._trajectory.isEnabled()
    _ld_mpc2 = _ld._controller.findText("MPC")
    assert _ld._controller.model().item(_ld_mpc2).isEnabled()
    assert not any(a.startswith(("pinger", "has_path")) for a in _ld.parameters().to_cli())
    # Replay: "Re-estimate the pinger with the current filter".
    _ld._source.setCurrentText("From a ros2bag")
    _ld._bag.setText("/d/run/x-bag")
    assert _ld._replay_estimator.isVisibleTo(_ld)
    assert not _ld._pinger.filter_row.isVisibleTo(_ld)
    _ld._replay_estimator.setChecked(True)
    assert _ld._pinger.filter_row.isVisibleTo(_ld) and not _ld._pinger.mode.isVisibleTo(_ld)
    _rpp = _ld.parameters()
    assert _rpp.replay_pinger_estimator and "pinger_estimator:=true" in _rpp.to_cli()
    assert "pinger_source:=legacy" in _rpp.to_cli()
    _ld._replay_estimator.setChecked(False)
    assert not any(a.startswith("pinger") for a in _ld.parameters().to_cli())
    _ld.deleteLater()

    # A customised filter becomes pinger_filter_yaml:= (written at launch).
    _wl = _LP(session=True, controller_type="PID", pinger_mode="log", has_path=False,
              pinger_filter={"preset": "custom", "params": _cust})
    assert write_pinger_filter_file(_pm_cfg, _wl) == str(_pm_dir / "pf" / "last_launch.yaml")
    assert f"pinger_filter_yaml:={_wl.pinger_filter_yaml}" in _wl.to_cli()
    assert _pf.read_param_file(Path(_wl.pinger_filter_yaml), _pschema) == ("custom", _cust)
    _wl2 = _LP(session=True, pinger_mode="off",
               pinger_filter=_pf.filter_block(_pschema, "slow_rov"))
    assert write_pinger_filter_file(_pm_cfg, _wl2) == "" and not _wl2.pinger_filter_yaml
    _wl3 = _LP(simulation=True, controller_type="MPC",
               pinger_filter={"preset": "custom", "params": _cust})
    assert write_pinger_filter_file(_pm_cfg, _wl3) == ""         # Gazebo: never
    _wl4 = _LP(simulation=True, replay_bag="/b", replay_pinger_estimator=True,
               pinger_filter={"preset": "custom", "params": _cust})
    assert write_pinger_filter_file(_pm_cfg, _wl4)
    assert f"pinger_filter_yaml:={_wl4.pinger_filter_yaml}" in _wl4.to_cli()

    # Update Mission: the same rows, the same rules.
    _ud = _MUD(_pm_cfg, _RSNext(source=str(_pm_end), name="ends", controller_type="MPC"))
    assert _ud._pinger.mode_value() == "off"

    def _udata():
        return [_ud._paths.item(i).data(_Qt.ItemDataRole.UserRole)
                for i in range(_ud._paths.count())]

    _ud_mpc = _ud._controller.findText("MPC")
    for _mode in ("off", "follow", "log", "off"):
        _ud._pinger.set_mode(_mode)
        assert _ud._paths.isEnabled() == (_mode != "follow"), _mode
        assert (NO_PATH in _udata()) == (_mode != "follow"), _mode
        assert _ud._controller.model().item(_ud_mpc).isEnabled() == (_mode != "follow")
        assert _ud._pinger.filter_row.isVisibleTo(_ud) == (_mode != "off"), _mode
    assert _ud._controller.currentText() == "PID"      # Follow left MPC on the way
    _ud._controller.setCurrentText("MPC")               # Off / Log: MPC allowed
    assert _ud._controller.currentText() == "MPC"
    assert _ud._path_end.text() == path_end_text(_pm_cfg, _pm_end)
    # Off + "(no path)": Manual Target / arrows only.
    _ud._paths.setCurrentRow(_udata().index(NO_PATH))
    assert _ud._buttons.button(_ud._buttons.StandardButton.Ok).isEnabled()
    _us = _ud.selection()
    assert (_us.pinger_mode, _us.source, _us.has_path, _us.uses_path) == ("off", "", False, False)
    assert _us.summary().startswith("no path")
    _ud._pinger.set_mode("log")
    _ud._paths.setCurrentRow(_udata().index(NO_PATH))
    _us = _ud.selection()
    assert (_us.pinger_mode, _us.source, _us.has_path, _us.uses_path, _us.use_pinger) == (
        "log", "", False, False, False)
    assert _us.controller_type == "MPC"
    assert _us.pinger_filter == _pf.filter_block(_pschema, "slow_rov")
    _ud._paths.setCurrentRow(_udata().index(str(_pm_end)))
    _us = _ud.selection()
    assert _us.has_path and _us.uses_path and _us.source == str(_pm_end)
    _ud._pinger.set_mode("follow")
    _us = _ud.selection()
    assert _us.use_pinger and _us.source == "" and _us.controller_type == "PID"
    _ud.deleteLater()
    _ud2 = _MUD(_pm_cfg, _RSNext(pinger_mode="log", controller_type="LoS",
                                 pinger_source="legacy"))
    assert _ud2._pinger.mode_value() == "log" and _ud2._pinger.source_value() == "legacy"
    assert _ud2._paths.currentItem().data(_Qt.ItemDataRole.UserRole) == NO_PATH
    _ud2.deleteLater()
    _ud3 = _MUD(_pm_cfg, _RSNext(pinger_mode="off", controller_type="MPC"))
    assert _ud3._paths.currentItem().data(_Qt.ItemDataRole.UserRole) == NO_PATH
    assert not _ud3._pinger.filter_row.isVisibleTo(_ud3)
    _ud3.deleteLater()
finally:
    shutil.rmtree(_pm_dir, ignore_errors=True)
print("pinger dialogs ok")

# --- configure: the pinger fields, the estimator's echo, log without a path,
# path complete ---
from mcs.gui.run_panel import RunPanel as _RunPanel

_pc_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_pc_"))
_pc = None
try:
    _pc_cfg = AppConfig()
    _pc_cfg.launch.session_trajectory_file = str(_pc_dir / ".session" / "run.yaml")
    _pc_cfg.run.ack_timeout_s = 0.3
    _pc_src = io_yaml.save_mission(_pc_dir, "lawn", _sl_m, _sl_s)
    _pc_bus = SignalBus()
    _pc_store = _RSStore(_pc_cfg)
    _pc_bus.pinger_filter_config_received.connect(_pc_store.on_pinger_filter_config)
    _pc_cc = CommandCenter(_pc_cfg, _pc_bus, _StubRos(_RunNode()), _RunLauncher())
    _pc = _RunSession(_pc_cfg, _pc_bus, _pc_store, _pc_cc)
    _pc_msgs: list = []
    _pc.message.connect(lambda _m, _ms: _pc_msgs.append(_m))
    _pc_prev: list = []
    _pc.preview_requested.connect(_pc_prev.append)
    _pc_blk = _pf.filter_block(_pschema, "static_target")
    _rs_events.clear()
    _pc.begin(_LP(simulation=False, controller_type="MPC", session=True,
                  pinger_mode="log", has_path=False, pinger_source="legacy",
                  pinger_preset="static_target", pinger_filter=_pc_blk, note="usbl"))
    _pc_store.mission.launch_running = True
    _pc_seq: dict = {}

    def _pst(**kw):
        payload = {"state": "idle", "controller_type": "MPC", "use_pinger": False,
                   "note": "usbl", "run": 0, "ok": True, "detail": "",
                   "seq": _pc_seq.get("last"), "pinger_mode": "log", "has_path": False,
                   "pinger_source": "legacy", "path_source": "mission",
                   "path_complete": False}
        payload.update(kw)
        _pc_seq["last"] = payload["seq"]
        _pc_bus.run_state_received.emit(time.monotonic(), payload)

    def _pecho(seq, ok=True, source="legacy", params=None, detail="applied"):
        _pc_bus.pinger_filter_config_received.emit(time.monotonic(), {
            "seq": seq, "ok": ok, "detail": detail, "pinger_source": source,
            "preset": "static_target",
            "params": dict(_pc_blk["params"] if params is None else params)})

    def _last_cmd(cmd):
        return [e[1] for e in _rs_events if e[0] == "run" and e[1]["cmd"] == cmd][-1]

    _pst(seq=None)
    _pcf = _last_cmd("configure")
    assert (_pcf["pinger_mode"], _pcf["use_pinger"], _pcf["has_path"]) == ("log", False, False)
    assert (_pcf["path_source"], _pcf["pinger_source"]) == ("mission", "legacy")
    assert _pcf["pinger_filter"] == _pc_blk and _pcf["mission"] == "pinger_log"
    assert _pcf["controller_type"] == "MPC"                     # Log: any controller
    _pc_store.robot.has_odom = True
    _pc_store.robot.controller_ready = True
    # master_control's echo must carry the same pinger mode and has_path.
    _pst(seq=_pcf["seq"], pinger_mode="off")
    assert "mission settings not applied yet" in _pc.start_blockers()
    _pst(seq=_pcf["seq"], has_path=True)
    assert "mission settings not applied yet" in _pc.start_blockers()
    _pst(seq=_pcf["seq"])
    assert _pc.start_blockers() == ["pinger filter configuration not applied yet"]
    # "Applied" only on the echo of THIS seq, ok, with the sent set and source.
    _pecho(None)                                   # the latched "applied at start"
    assert not _pc_store.pinger_filter.applied()
    _pecho(_pcf["seq"], params=dict(_pc_blk["params"], latency_s=0.9))
    assert not _pc_store.pinger_filter.applied()
    _pecho(_pcf["seq"], source="filter")
    assert not _pc_store.pinger_filter.applied()
    _pecho(_pcf["seq"], ok=False, source="filter", params=_pschema.defaults(),
           detail="a run is active")
    assert not _pc_store.pinger_filter.applied()
    assert _pc.start_blockers() == [
        "pinger filter configuration not applied yet — refused: a run is active"]
    assert sum("refused: a run is active" in _m for _m in _pc_msgs) == 1
    _pecho(_pcf["seq"])
    assert _pc_store.pinger_filter.applied() and _pc.start_blockers() == []
    # START RUN resets the pinger snapshots; a log run without a path writes
    # no session file and previews nothing.
    _pc_store.on_odom(time.monotonic(), [1.0, 1.0, 0, 0, 0, 0.0], [0] * 6)
    _pc_store.on_pinger_body(time.monotonic(), [2.0, 0.0, 0.0])
    _pc_store.on_pinger_estimate(time.monotonic(), {"x": 3.0, "y": 1.0})
    assert _pc_store.pinger.seen and _pc_store.pinger_est.world == (3.0, 1.0)
    _rs_events.clear()
    assert _pc.start_run()
    assert not _pc_store.pinger.seen and _pc_store.pinger.world is None
    assert _pc_store.pinger_est.world is None and len(_pc_store.pinger_track) == 0
    assert not Path(_pc_cfg.launch.session_trajectory_file).exists() and _pc_prev == []
    assert [e[1]["cmd"] for e in _rs_events if e[0] == "run"] == ["start"]
    _pst(seq=_last_cmd("start")["seq"], state="running", run=1)
    assert _pc_store.session.run_active
    assert _pc_store.mission.target_mode is TargetMode.NONE    # logs, follows nothing
    _pc.stop_run()
    _pst(seq=_last_cmd("stop")["seq"], state="idle", run=1)
    # Next run: Off with a placed path -- no filter wait, a path run.
    _pc.update_mission(_RSNext(source=str(_pc_src), name="lawn", controller_type="MPC",
                               note="usbl", pinger_mode="off", pinger_source="legacy",
                               pinger_preset="static_target", pinger_filter=_pc_blk))
    _pcf2 = _last_cmd("configure")
    assert (_pcf2["pinger_mode"], _pcf2["has_path"], _pcf2["mission"]) == ("off", True, "lawn")
    _pst(seq=_pcf2["seq"], pinger_mode="off", has_path=True, run=1)
    assert _pc.start_blockers() == [], _pc.start_blockers()
    assert _pc.start_run()
    assert Path(_pc_cfg.launch.session_trajectory_file).exists() and _pc_prev
    _pst(seq=_last_cmd("start")["seq"], state="running", run=2, pinger_mode="off",
         has_path=True)
    _rpanel = _RunPanel(_pc_store, _pc)
    _rpanel.refresh()
    assert not _pc.status().path_complete and _rpanel.path_complete.isHidden()
    _pst(state="running", run=2, pinger_mode="off", has_path=True, path_complete=True)
    _rpanel.refresh()
    assert _pc.status().path_complete and _pc_store.mission.path_complete
    assert not _rpanel.path_complete.isHidden()
    assert _rpanel.path_complete.text() == "Path complete — holding final pose"
    _pst(state="running", run=2, pinger_mode="off", has_path=True, path_complete=True)
    assert sum("Path complete" in _m for _m in _pc_msgs) == 1     # said once
    _pc.stop_run()
    _pst(seq=_last_cmd("stop")["seq"], state="idle", run=2, pinger_mode="off",
         has_path=True)
    _rpanel.refresh()
    assert not _pc.status().path_complete and _rpanel.path_complete.isHidden()
    _rpanel.deleteLater()
finally:
    if _pc is not None:
        _pc.end()
    shutil.rmtree(_pc_dir, ignore_errors=True)
print("pinger configure ok")

# --- Store: the FILTERED pinger verbatim from /estimate, the LEGACY one via
# legacy_body (N4), raw fixes by decision, resets ---
_ps = _RSStore(AppConfig())
_ps.on_odom(10.0, [5.0, -3.0, 0, 0, 0, 1.2], [0] * 6)
_pest = {"schema": "blueboat_pinger_estimate/1", "status": "tracking", "x": 12.5,
         "y": -7.25, "ellipse": {"a": 2.0, "b": 0.5, "theta": 0.6}, "vx": 0.1,
         "vy": 0.2, "r95": 2.0, "range_m": 8.4, "source": "filter"}
_ps.on_pinger_estimate(10.1, _pest)
assert _ps.pinger_est.world == (12.5, -7.25)          # taken as published, world frame
assert _ps.pinger_est.ellipse == (2.0, 0.5, 0.6)
_ps.on_odom(10.2, [9.0, 4.0, 0, 0, 0, -2.0], [0] * 6)  # the boat moves and turns
assert _ps.pinger_est.world == (12.5, -7.25)          # never re-transformed
_ps.on_pinger_estimate(10.3, dict(_pest))             # heartbeat, same position
assert len(_ps.pinger_est_track) == 1
_ps.on_pinger_estimate(10.4, dict(_pest, x=13.0))     # a new position: one more point
assert len(_ps.pinger_est_track) == 2
_ps.on_pinger_estimate(10.5, dict(_pest, x=None, y=None, status="initialising"))
assert _ps.pinger_est.world is None and _ps.pinger_est.ellipse is None
_ps.mission.launch_running, _ps.mission.controller_type = True, "PID"
_ps.mission.use_pinger, _ps.mission.pinger_mode = True, "follow"
_ps.on_pinger_estimate(10.6, dict(_pest))
assert _ps.mission.target_mode is TargetMode.PINGER
assert _ps.active_target_world() == (12.5, -7.25)     # the FILTERED estimate
_ps.on_pinger_body(10.7, [2.0, 0.0, -1.0])            # legacy: body -> world, N4
assert abs(_ps.pinger.world[0] - (9.0 + 2.0 * math.cos(-2.0))) < 1e-9
assert abs(_ps.pinger.world[1] - (4.0 + 2.0 * math.sin(-2.0))) < 1e-9
assert _ps.active_target_world() == (12.5, -7.25)
_ps.on_pinger_estimate(10.8, dict(_pest, source="legacy"))
assert _ps.active_target_world() == _ps.pinger.world  # steering the legacy vector
_ps.mission.use_pinger, _ps.mission.pinger_mode, _ps.mission.has_path = False, "log", False
assert _ps.mission.target_mode is TargetMode.NONE
_ps.on_pinger_fix(10.9, {"decision": "set_aside", "world": [1.0, 2.0]})
_ps.on_pinger_fix(11.0, {"decision": "invalid", "world": None})
_ps.on_pinger_fix(11.1, {"decision": "accepted", "world": [1.5, 2.5]})
assert len(_ps.pinger_fixes) == 2 and list(_ps.pinger_fixes.v()[:, 2]) == [2.0, 0.0]
_ps.clear_tracks()
assert len(_ps.pinger_est_track) == len(_ps.pinger_fixes) == len(_ps.pinger_track) == 0
_ps.on_pinger_estimate(11.2, dict(_pest, x=14.0))
_ps.reset_experiment()                                # every launch and START RUN
assert _ps.pinger.world is None and not _ps.pinger.seen
assert _ps.pinger_est.world is None and _ps.pinger_est.payload == {}
assert len(_ps.pinger_est_track) == len(_ps.pinger_fixes) == len(_ps.pinger_track) == 0
# A launch resets the window's pinger and its filter echo.
w.store.on_pinger_estimate(time.monotonic(), dict(_pest))
w.store.on_pinger_filter_config(time.monotonic(), {"seq": None, "ok": True})
w._on_mission_launched(_LP(simulation=True, controller_type="MPC", trajectory="circle"))
assert w.store.pinger_est.world is None and w.store.pinger_filter.echo == {}
assert w.store.mission.pinger_mode == "off"
w._on_launch_state("idle")
print("pinger store ok")

# --- Bridge: each pinger topic reaches its layer; subscriptions match QoS ---
import json as _pjson

from mcs.core.clock import station_clock as _pstc

_bp = _BridgeNode.__new__(_BridgeNode)
_bp._cfg, _bp._bus, _bp._stats = cfg, SignalBus(), {}
_bp._station_clock = _pstc()
_bp._legacy_absent, _bp._legacy_checked = False, -math.inf
_bp_pubs = {"n": 1}
_bp.count_publishers = lambda _topic: _bp_pubs["n"]
_bp_got: dict = {k: [] for k in ("legacy", "coords", "est", "fix", "cfg")}
_bp._bus.pinger_body_received.connect(lambda _t, d: _bp_got["legacy"].append(d))
_bp._bus.pinger_coords_received.connect(lambda _t, d: _bp_got["coords"].append(d))
_bp._bus.pinger_estimate_received.connect(lambda _t, d: _bp_got["est"].append(d))
_bp._bus.pinger_fix_received.connect(lambda _t, d: _bp_got["fix"].append(d))
_bp._bus.pinger_filter_config_received.connect(lambda _t, d: _bp_got["cfg"].append(d))
_bp._on_pinger(_NS(data=[1.0, 2.0, 0.5]))
assert _bp_got["coords"] == [[1.0, 2.0, 0.5]] and _bp_got["legacy"] == []
_bp._on_pinger_legacy(_NS(data=[3.0, 1.0, 0.0]))
assert _bp_got["legacy"] == [[3.0, 1.0, 0.0]]
# An older stack (no legacy_body publisher): its coordinates ARE the legacy vector.
_bp_pubs["n"], _bp._legacy_checked = 0, -math.inf
_bp._on_pinger(_NS(data=[4.0, 0.0, 0.0]))
assert _bp_got["legacy"][-1] == [4.0, 0.0, 0.0]
_bp._on_pinger_estimate(_NS(data=_pjson.dumps({"x": 1.0, "y": 2.0})))
_bp._on_pinger_estimate(_NS(data="not json"))
_bp._on_pinger_fix(_NS(data=_pjson.dumps({"decision": "accepted", "world": [1, 2]})))
_bp._on_pinger_filter_config(_NS(data=_pjson.dumps({"seq": 3, "ok": True})))
assert _bp_got["est"] == [{"x": 1.0, "y": 2.0}] and len(_bp_got["fix"]) == 1
assert _bp_got["cfg"] == [{"seq": 3, "ok": True}]
for _tp in (cfg.topics.pinger_legacy_body, cfg.topics.pinger_estimate,
            cfg.topics.pinger_fix, cfg.topics.pinger_filter_config):
    assert _tp in cfg.diagnostics.warn_age_s, _tp
if w.ros.node is not None:      # a sourced ROS: the live node's subscriptions
    from rclpy.qos import DurabilityPolicy as _DP
    from rclpy.qos import ReliabilityPolicy as _RP
    _bsubs = {s.topic_name: s.qos_profile for s in w.ros.node.subscriptions}
    _fq = _bsubs[cfg.topics.pinger_fix]
    assert _fq.depth == 50 and _fq.reliability == _RP.RELIABLE
    _cq = _bsubs[cfg.topics.pinger_filter_config]
    assert (_cq.depth, _cq.durability, _cq.reliability) == (
        1, _DP.TRANSIENT_LOCAL, _RP.RELIABLE)
    assert cfg.topics.pinger_legacy_body in _bsubs and cfg.topics.pinger_estimate in _bsubs
print("pinger bridge ok")

# --- Map: the pinger layers, each with its checkbox, and the legend; PINGER panel ---
_pmv = w.map_view
_plb = w.right_panel._layer_boxes
for _k, _on in (("pinger_filtered", True), ("pinger_filtered_track", True),
                ("pinger", True), ("pinger_track", True), ("pinger_fixes", False),
                ("pinger_ellipse", False), ("pinger_legend", True)):
    assert _plb[_k].isChecked() == _on, _k
    assert _pmv.pinger_layers().get(_k, _pmv._pinger_legend_enabled) == _on, _k
w.store.reset_experiment()
w.store.geo = GeoReferencer(cfg.geo)          # identity anchor in a non-GPS sim
w.store.mission.simulation, w.store.mission.launch_running = True, True
_pmv.set_time_window(0.0, 0.0, True)
_pnow = time.monotonic()
w.store.on_odom(_pnow, [0.0, 0.0, 0, 0, 0, 0.0], [0] * 6)
_pe1 = {"status": "tracking", "x": 6.0, "y": 2.0, "range_m": 6.3, "fix_age": 0.4,
        "fix_rate": 1.5, "r95": 3.0, "vx": 0.3, "vy": 0.4, "source": "filter",
        "ellipse": {"a": 3.0, "b": 1.0, "theta": 0.5},
        "stats": {"window_s": 60.0, "pct_downweighted": 12.5, "pct_set_aside": 2.0}}
w.store.on_pinger_estimate(_pnow, _pe1)
w.store.on_pinger_estimate(_pnow + 0.1, dict(_pe1, x=6.5, y=2.2))
w.store.on_pinger_body(_pnow, [1.0, 1.0, 0.0])
for _dec, _xy in (("accepted", [6.1, 2.1]), ("downweighted", [6.6, 1.9]),
                  ("set_aside", [9.0, 5.0]), ("reinit", [7.0, 2.0])):
    w.store.on_pinger_fix(_pnow + 0.2, {"decision": _dec, "world": _xy})
_pmv.refresh()
assert _pmv.pinger_filtered_marker.isVisible()
assert _pmv.pinger_filtered_marker.scene_pos() == _pmv._to_scene(6.5, 2.2)
assert _pmv.pinger_marker.isVisible()                      # legacy, its own marker
assert _pmv.pinger_filtered_track.isVisible()
assert _pmv.pinger_filtered_track.path().elementCount() == 2
assert not _pmv.pinger_fixes.isVisible() and not _pmv.pinger_ellipse.isVisible()
assert _pmv.legend.isVisibleTo(_pmv)
assert _pmv.legend.visible_texts() == ["pinger, filtered", "filtered track",
                                       "pinger, legacy", "legacy track"]
_plb["pinger_fixes"].setChecked(True)
_plb["pinger_ellipse"].setChecked(True)
_pmv.refresh()
assert _pmv.pinger_fixes.isVisible() and _pmv.pinger_fixes.point_count() == 4
assert sorted(_pmv.pinger_fixes.codes()) == [0, 1, 2, 6]
assert _pmv.pinger_ellipse.isVisible()
assert _pmv.pinger_ellipse.geometry() == (6.5, 2.2, 3.0, 1.0, 0.5)
_ptip = _pmv.pinger_ellipse.mapToScene(QPointF(3.0, 0.0))  # the major axis, CCW from east
assert abs(_ptip.x() - (6.5 + 3.0 * math.cos(0.5))) < 1e-6
assert abs(_ptip.y() - (2.2 + 3.0 * math.sin(0.5))) < 1e-6
assert "fix set aside" in _pmv.legend.visible_texts()
assert "95 % uncertainty" in _pmv.legend.visible_texts()
_plb["pinger_filtered"].setChecked(False)
_pmv.refresh()
assert not _pmv.pinger_filtered_marker.isVisible()
assert "pinger, filtered" not in _pmv.legend.visible_texts()
_plb["pinger_legend"].setChecked(False)
_pmv.refresh()
assert not _pmv.legend.isVisibleTo(_pmv)
_plb["pinger_legend"].setChecked(True)
_plb["pinger_filtered"].setChecked(True)
# The PINGER panel reads the estimate as published.
w.left_panel.refresh()
_pg = w.left_panel.pinger_grid._values
assert _pg["Status"].text() == "tracking" and theme.OK in _pg["Status"].styleSheet()
assert _pg["World (x, y)"].text().split() == ["+6.50,", "+2.20", "m"]
assert _pg["Distance"].text().strip() == "6.30 m"
assert _pg["Fix rate"].text().strip() == "1.50 /s" and _pg["95 % radius"].text().strip() == "3.00 m"
assert _pg["Speed"].text().strip() == "0.50 m/s"
assert _pg["Down-weighted"].text().strip() == "12.5 % / 60 s"
assert _pg["Set aside"].text().strip() == "2.0 % / 60 s"
assert _pg["Legacy (x, y)"].text().split() == ["+1.00,", "+1.00", "m"]
w.store.on_pinger_estimate(_pnow + 0.3, dict(_pe1, status="coasting"))
w.left_panel.refresh()
assert theme.WARN in _pg["Status"].styleSheet()
w.store.pinger_est.t = time.monotonic() - 30.0               # the estimator went silent
w.left_panel.refresh()
assert _pg["Status"].text().startswith("no estimate for") and theme.ERR in _pg["Status"].styleSheet()
# Nothing pinger is drawn before the map frame is anchored.
w.store.mission.simulation = False
_pmv.refresh()
for _it in (_pmv.pinger_filtered_marker, _pmv.pinger_filtered_track, _pmv.pinger_ellipse,
            _pmv.pinger_fixes, _pmv.pinger_marker, _pmv.pinger_track):
    assert not _it.isVisible(), _it
assert not _pmv.legend.isVisibleTo(_pmv)
_plb["pinger_fixes"].setChecked(False)
_plb["pinger_ellipse"].setChecked(False)
w.store.mission.launch_running = False
w.store.reset_experiment()
print("pinger layers ok")

# --- Designer: "Return to start" and "Repeat forever" are two options ---
_dsp_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_dsp_"))
try:
    _old = MissionModel()
    _old.from_dict({"name": "old", "speed": 0.5, "loop": True, "items": []})
    assert (_old.close_path, _old.repeat) == (True, True)     # an old loop: both on
    _old.from_dict({"name": "old", "speed": 0.5, "loop": False, "items": []})
    assert (_old.close_path, _old.repeat) == (False, False)
    assert (MissionModel().close_path, MissionModel().repeat) == (False, False)
    _dm = MissionModel()
    _dm.from_dict({"name": "sq", "speed": 0.5, "close_path": False, "repeat": False,
                   "items": []})
    for _x, _y in ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0)):
        _dm.add_waypoint(_x, _y)
    _dopen = sample_mission(_dm, 0.25)
    io_yaml.save_mission(_dsp_dir, "sq", _dm, _dopen)
    _dmeta = _yaml.safe_load((_dsp_dir / "sq.meta.yaml").read_text())
    assert (_dmeta["model"]["close_path"], _dmeta["model"]["repeat"]) == (False, False)
    assert "loop" not in _dmeta["model"]
    # A .meta.yaml written before the split: loop: true -> both on.
    _dmeta["model"].pop("close_path")
    _dmeta["model"].pop("repeat")
    _dmeta["model"]["loop"] = True
    (_dsp_dir / "sq.meta.yaml").write_text(_yaml.safe_dump(_dmeta))
    _dback = MissionModel()
    io_yaml.load_mission(_dsp_dir, "sq", _dback)
    assert (_dback.close_path, _dback.repeat) == (True, True)
    # Return to start only: the closing leg, but the runtime file ends.
    _dm.close_path, _dm.repeat = True, False
    _dclosed = sample_mission(_dm, 0.25)
    assert abs(_dclosed.length_m - (_dopen.length_m + math.hypot(10.0, 10.0))) < 1e-6
    assert np.allclose(_dclosed.xy[-1], _dclosed.xy[0])
    _drt = io_yaml.save_mission(_dsp_dir, "closed", _dm, _dclosed)
    assert _yaml.safe_load(_drt.read_text())["loop"] is False
    assert io_yaml.read_path_ending(_drt) == (False, True)
    # Repeat forever only: loop: true, no closing leg.
    _dm.close_path, _dm.repeat = False, True
    _drep = sample_mission(_dm, 0.25)
    assert abs(_drep.length_m - _dopen.length_m) < 1e-9
    _drt2 = io_yaml.save_mission(_dsp_dir, "rep", _dm, _drep)
    assert _yaml.safe_load(_drt2.read_text())["loop"] is True
    assert io_yaml.read_path_ending(_drt2) == (True, False)
    _drb = MissionModel()
    io_yaml.load_mission(_dsp_dir, "rep", _drb)
    assert (_drb.close_path, _drb.repeat) == (False, True)
    # Without its .meta.yaml the samples already hold the closing leg.
    (_dsp_dir / "closed.meta.yaml").unlink()
    _drc = MissionModel()
    io_yaml.load_mission(_dsp_dir, "closed", _drc)
    assert (_drc.close_path, _drc.repeat) == (False, False)
    # The window: two boxes, each driving only its own option.
    _dsp_cfg = AppConfig()
    _dsp_cfg.designer.trajectories_dir = str(_dsp_dir)
    _dsw = DesignerWindow(_dsp_cfg, w.store)
    try:
        assert not _dsw._close_path.isChecked() and not _dsw._repeat.isChecked()
        assert "loop: true" in _dsw._repeat.toolTip()
        assert "closing leg" in _dsw._close_path.toolTip()
        _dsw._close_path.setChecked(True)
        assert (_dsw.model.close_path, _dsw.model.repeat) == (True, False)
        _dsw._repeat.setChecked(True)
        assert (_dsw.model.close_path, _dsw.model.repeat) == (True, True)
        _dsw._close_path.setChecked(False)
        assert (_dsw.model.close_path, _dsw.model.repeat) == (False, True)
        _dsw.model.from_dict({"name": "x", "speed": 0.5, "loop": True, "items": []})
        assert _dsw._close_path.isChecked() and _dsw._repeat.isChecked()
    finally:
        _dsw._dirty = False
        _dsw.close()
finally:
    shutil.rmtree(_dsp_dir, ignore_errors=True)
print("designer split ok")

# --- Safety way back (2026-11-25, owner order): a second, hand-drawn polyline of a
# GPS-anchored mission; saved in lat/lon, handed to the link guardian at START RUN,
# cleared at STOP RUN; the GUARDIAN box says which way back a link loss would use ---
from mcs.models.store import NextMission as _SWNext
from mcs.ros.run_session import RunSession as _SWRunSession

_sw_dir = Path(tempfile.mkdtemp(prefix="mcs_smoke_sw_"))
try:
    # Model: round-trip, an old meta without the key, rigid Align to Start.
    _swm = MissionModel()
    assert _swm.safety_way_back == []
    _swm.from_dict({"name": "old", "speed": 0.5, "items": []})
    assert _swm.safety_way_back == []
    for _x, _y in ((0.0, 0.0), (40.0, 0.0), (40.0, 20.0)):
        _swm.add_waypoint(_x, _y)
    _swm.add_safety_point(40.0, 25.0)
    _swm.add_safety_point(0.0, 25.0)
    _swm.add_safety_point(0.0, 0.0)
    assert abs(_swm.safety_length_m() - 65.0) < 1e-9
    _swm2 = MissionModel()
    _swm2.from_dict(_swm.to_dict())
    assert _swm2.safety_way_back == [[40.0, 25.0], [0.0, 25.0], [0.0, 0.0]]
    _swm2.remove_safety_points([1])
    assert _swm2.safety_way_back == [[40.0, 25.0], [0.0, 0.0]]
    _swm2.clear_safety_way_back()
    assert _swm2.safety_way_back == []

    # Save: lat/lon block only when anchored and >= 2 points.
    _sw_s = sample_mission(_swm, 0.25)
    _sw_anchor = {"lat0": 33.66, "lon0": 130.65, "theta_deg": 0.0}
    _sw_src = io_yaml.save_mission(_sw_dir, "sw", _swm, _sw_s, geo_anchor=_sw_anchor)
    _sw_rt = _yaml.safe_load(_sw_src.read_text())
    assert _sw_rt["safety_way_back"]["format"] == "blueboat_safety_way_back/1"
    _sw_pts = io_yaml.read_safety_way_back(_sw_src)
    assert len(_sw_pts) == 3
    for (_la, _lo), (_x, _y) in zip(_sw_pts, _swm.safety_way_back, strict=True):
        _e, _n = latlon_to_local_en(_la, _lo, 33.66, 130.65)
        assert abs(_e - _x) < 0.01 and abs(_n - _y) < 0.01, (_e, _n, _x, _y)
    _sw_meta = _yaml.safe_load((_sw_dir / "sw.meta.yaml").read_text())
    assert _sw_meta["model"]["safety_way_back"] == [[40.0, 25.0], [0.0, 25.0], [0.0, 0.0]]
    _sw_plain = io_yaml.save_mission(_sw_dir, "sw_plain", _swm, _sw_s)
    assert "safety_way_back" not in _yaml.safe_load(_sw_plain.read_text())
    assert io_yaml.read_safety_way_back(_sw_plain) is None
    _swm3 = MissionModel()
    _swm3.from_dict(_swm.to_dict())
    _swm3.safety_way_back = [[1.0, 1.0]]
    _sw_one = io_yaml.save_mission(_sw_dir, "sw_one", _swm3, _sw_s, geo_anchor=_sw_anchor)
    assert io_yaml.read_safety_way_back(_sw_one) is None
    # Deployment keeps it unchanged (lat/lon does not depend on the run's frame).
    _sw_dst = _sw_dir / ".session" / "run.yaml"
    io_yaml.deploy_mission(_sw_src, _GeoFit(tx=3.0, ty=-2.0, lat0=33.66, lon0=130.65,
                                            rms_m=0.1, n_pairs=10), _sw_dst)
    assert io_yaml.read_safety_way_back(_sw_dst) == _sw_pts

    # Run session: safety_load at START RUN of an anchored path with one,
    # safety_clear at STOP RUN; nothing for a path without one.
    class _SWCommands:
        def __init__(self):
            self.sent = []

        def send_guardian_command(self, cmd, **extra):
            self.sent.append((cmd, extra))
            return len(self.sent)

        def send_run_command(self, payload):
            return True

        def set_before_terminate(self, fn):
            pass

        def estop_latched(self):
            return False

    _sw_cfg = AppConfig()
    _sw_store = _RSStore(_sw_cfg)
    _sw_cmd = _SWCommands()
    _sw_rs = _SWRunSession(_sw_cfg, SignalBus(), _sw_store, _sw_cmd)
    _sw_rs._send_safety_way_back(_SWNext(source=str(_sw_src), name="sw", anchored=True))
    assert _sw_cmd.sent[-1][0] == "safety_load", _sw_cmd.sent
    assert _sw_cmd.sent[-1][1]["run"] == "sw"
    assert _sw_cmd.sent[-1][1]["points"] == [[la, lo] for la, lo in _sw_pts]
    assert _sw_store.session.safety_way_back == _sw_pts
    _sw_store.session.active = True
    _sw_store.session.run_active = True
    assert _sw_rs.stop_run()
    assert _sw_cmd.sent[-1] == ("safety_clear", {}) and not _sw_store.session.safety_way_back
    _n_sent = len(_sw_cmd.sent)
    _sw_rs._send_safety_way_back(_SWNext(source=str(_sw_plain), name="p", anchored=False))
    assert len(_sw_cmd.sent) == _n_sent          # nothing loaded, nothing to clear

    # GUARDIAN box: the Way back row and the state line.
    def _swr(safety):
        return _g.GuardianReadout.from_json(
            {"connected": True, "armed": True, "mode": "MANUAL", "want_on": True,
             "guardian_on": True, "check": _ready, "safety": safety},
            received_mono=_now)

    _v = _sum(_swr(None))
    assert _v.way_back == ("its own trail", "ok") and "retraces its path" in _v.state
    _v = _sum(_swr({"state": "ready", "n": 3, "run": "sw", "detail": "loaded"}))
    assert _v.way_back[0].startswith("safety way back (3 pts)"), _v.way_back
    assert "follows the safety way back after 15 s" in _v.state, _v.state
    _v = _sum(_swr({"state": "failed", "n": 3, "detail": "mission upload refused"}))
    assert _v.way_back[1] == "err" and "mission upload refused" in _v.way_back[0]
    assert _v.level == "warn" and "NOT loaded" in _v.state
    _v = _sum(_swr({"state": "loading", "n": 3}))
    assert _v.way_back[1] == "info"
    _v = _sum(_swr({"state": "ready", "n": 3}), fcu_connected=False)
    assert "follows the safety way back on its own" in _v.state, _v.state

    # The station's map draws the run's way back (through the live fit's origin).
    w.store.reset_georeference()
    _t_sw = time.monotonic()
    for i in range(20):
        w.bus.odom_received.emit(_t_sw + i * 0.05, [0.0, 0.0, 0, 0, 0, 0.0], [0] * 6)
        w.bus.gps_received.emit(_t_sw + i * 0.05, *local_en_to_latlon(0.0, 0.0, 33.66, 130.65))
    app.processEvents()
    assert w.store.geo.is_valid and w.store.geo.fit is not None
    w.store.session.safety_way_back = list(_sw_pts)
    w.map_view._refresh_safety_path(w.store)
    assert w.map_view.safety_path.isVisible() and w.map_view.safety_end.isVisible()
    _fit = w.store.geo.fit
    _end = latlon_to_local_en(*_sw_pts[-1], _fit.lat0, _fit.lon0)
    _pos = w.map_view.safety_end.scene_pos()
    assert abs(_pos[0] - _end[0]) < 0.01 and abs(_pos[1] - _end[1]) < 0.01, (_pos, _end)
    assert w.map_view.safety_path.path().elementCount() == 3
    assert w.map_view.safety_points.point_count() == 3     # its points, as in the designer
    w.store.session.safety_way_back = []
    w.map_view._refresh_safety_path(w.store)
    assert not w.map_view.safety_path.isVisible()

    # (2026-11-26) The path's way back is drawn before its run too (planned), on its
    # own layer (ON by default), independent of the mission-path layer.
    _sw_rs.plan_safety_way_back(str(_sw_src), True)
    assert _sw_store.session.planned_safety_way_back == _sw_pts
    _sw_rs.plan_safety_way_back(str(_sw_plain), False)
    assert _sw_store.session.planned_safety_way_back == []
    _sw_rs.plan_safety_way_back("", True)
    assert _sw_store.session.planned_safety_way_back == []
    assert w.right_panel._layer_boxes["safety_way_back"].isChecked()
    assert w.right_panel._layer_boxes["guardian_home"].isChecked()
    w.store.session.planned_safety_way_back = list(_sw_pts)
    w.map_view._refresh_safety_path(w.store)
    assert w.map_view.safety_path.isVisible() and w.map_view.safety_end.isVisible()
    w.map_view.set_layer_visible("mission_path", False)
    w.map_view._refresh_safety_path(w.store)
    assert w.map_view.safety_path.isVisible()              # not the mission-path layer
    w.map_view.set_layer_visible("mission_path", True)
    w.map_view.set_layer_visible("safety_way_back", False)
    assert not w.map_view.safety_path.isVisible()
    w.map_view._refresh_safety_path(w.store)
    assert not w.map_view.safety_path.isVisible() and not w.map_view.safety_points.isVisible()
    w.map_view.set_layer_visible("safety_way_back", True)
    w.store.session.planned_safety_way_back = []
    w.map_view._refresh_safety_path(w.store)
    assert not w.map_view.safety_path.isVisible()

    # (2026-11-26) The Guardian Home marker, placed from the companion's lat/lon.
    _gh = local_en_to_latlon(12.0, -7.0, _fit.lat0, _fit.lon0)
    w.store.guardian = _g.GuardianReadout.from_json(
        {"connected": True, "guardian_on": True, "check": _ready,
         "home": {"lat": _gh[0], "lon": _gh[1], "source": "Set Home"}},
        received_mono=_now)
    w.map_view._refresh_guardian_home(w.store)
    assert w.map_view.guardian_home.isVisible()
    _pos = w.map_view.guardian_home.scene_pos()
    assert abs(_pos[0] - 12.0) < 0.01 and abs(_pos[1] + 7.0) < 0.01, _pos
    w.map_view.set_layer_visible("guardian_home", False)
    w.map_view._refresh_guardian_home(w.store)
    assert not w.map_view.guardian_home.isVisible()
    w.map_view.set_layer_visible("guardian_home", True)
    w.store.guardian = None
    w.map_view._refresh_guardian_home(w.store)
    assert not w.map_view.guardian_home.isVisible()

    # Designer window: the tool needs an anchor; add / undo / delete.
    _swd = DesignerWindow(cfg, w.store)
    _swd._dir = _sw_dir
    try:
        assert not _swd._safety_act.isEnabled()
        _swd._safety_act.setChecked(True)
        _swd._toggle_add_safety(True)
        assert not _swd._safety_act.isChecked()       # refused without an anchor
        _swd._set_anchor(_GeoFit(tx=0.0, ty=0.0, lat0=33.66, lon0=130.65,
                                 rms_m=0.0, n_pairs=0), "typed")
        assert _swd._safety_act.isEnabled() and not _swd._safety_clear_act.isEnabled()
        _swd._on_safety_point_added(0.0, 10.0)
        _swd._on_safety_point_added(10.0, 10.0)
        _swd._on_safety_point_added(10.0, 0.0)
        assert _swd.model.safety_way_back == [[0.0, 10.0], [10.0, 10.0], [10.0, 0.0]]
        assert len(_swd.map._safety_items) == 3 and _swd._safety_clear_act.isEnabled()
        _swd._undo_op()
        assert len(_swd.model.safety_way_back) == 2 and len(_swd.map._safety_items) == 2
        _swd.map._safety_items[0].setSelected(True)
        _swd._on_action("delete", None)
        assert _swd.model.safety_way_back == [[10.0, 10.0]]
        _swd._clear_safety()
        assert _swd.model.safety_way_back == [] and not _swd._safety_clear_act.isEnabled()
    finally:
        _swd._dirty = False
        _swd.close()
finally:
    shutil.rmtree(_sw_dir, ignore_errors=True)
print("safety way back ok")

# --- Shared display helpers: one elapsed-time format, one middle elision,
# one "a run is in progress" rule (every read-out and gate uses these) ---
from mcs.core.clock import format_clock
from mcs.gui.widgets import elide_middle
from mcs.models.store import SessionState

assert format_clock(None) == "0:00" and format_clock(-5.0) == "0:00"
assert format_clock(65.9) == "1:05" and format_clock(3725) == "1:02:05"
assert elide_middle("short", 30) == "short"
_el = elide_middle("2026_11_02-10_00_00-harbour-survey-poslog.csv", 30)
assert len(_el) == 30, _el
assert _el.startswith("2026_11_02-10_") and _el.endswith("-poslog.csv"), _el
_ss = SessionState()
assert not _ss.run_in_progress
_ss.run_pending = "start"
assert _ss.run_in_progress
_ss.run_pending, _ss.run_active = "stop", False
assert not _ss.run_in_progress
_ss.run_active = True
assert _ss.run_in_progress
print("helpers ok")

w.close()
print("window ok")
print("SMOKE TEST PASSED")
