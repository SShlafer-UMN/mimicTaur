"""
Play arm_trajectory.py on both Taurus arms in Isaac Sim, record data exactly
every 0.02 s (like the Corke run), and save a video that plays at true speed.

Run it from VS Code (Isaac Sim VS Code Edition -> Run) with Taurus_USD_v8's
taurus.usd open and the simulation STOPPED. It presses Play itself. Set up the
viewport camera the way you want the video framed before you run it.

Timing
  Physics is set to 100 steps per second for this session, and the script keeps
  every physics step. Rows every 0.02 s are therefore measured, not interpolated.
  Physics stays at 100 Hz until you reopen the file or restart Isaac Sim.

Outputs, in isaac_runs/, named with "v2" instead of a timestamp
  <name>_v2.csv                every 0.02 s from -1.00 s (settle) to the end + 1 s:
                               commanded and actual angles (rad), gripper pose
  <name>_v2_corke_format.csv   the same rows and columns as the Corke file
                               (Forward_Kinematics.csv): 853 rows from 0 to 17 s,
                               actual angles, gripper x/y/z (m) and roll/pitch/yaw (rad).
                               805 of its rows fall on physics steps; the 48 "hold"
                               rows that Corke spaced 0.25/13 s apart are interpolated
                               across one 0.01 s step while the robot holds still.
  <name>_v2.json               settings, physics rate, file list, notes
  <name>_v2.mp4 + _v2_frames/  video at VIDEO_FPS, one frame per 1/VIDEO_FPS s of
                               simulation time (made if ffmpeg is installed;
                               otherwise _v2_frames/make_video.sh does it)

Nothing is ever overwritten: if any v2 output already exists the script stops
before running. Rename or move the old v2 files to run it again.

The keyboard teleop is switched off for the run; run its script again afterwards.
A small "Trajectory run (v2)" window shows progress and results (VS Code only shows
output printed while Run is executing). Stopping the simulation during the run
ends it early and saves nothing.
"""

import asyncio
import bisect
import builtins
import csv
import importlib.util
import json
import math
import os
import shutil
import subprocess
import time

import carb
import numpy as np
import omni.kit.app
import omni.physics.tensors as tensors
import omni.physx
import omni.timeline
import omni.ui as ui
import omni.usd
from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
from pxr import PhysxSchema, Usd, UsdPhysics

# ---------------------------------------------------------------- settings --
FOLDER = "/home/rutav/UMN/ME8284"
TRAJ_FILE = os.path.join(FOLDER, "arm_trajectory.py")
TRAJECTORY = dict(                          # must match what Corke was given
    amplitude_deg=15.0,
    move_duration_s=2.0,
    sample_rate_hz=50.0,
    hold_duration_s=0.25,
    joint_scales=(1, 1, 1, 1, 1, 1, 1),
)
ARMS = ("L", "R")                           # arms that follow the trajectory; both are recorded
SETTLE_S = 1.0                              # hold at zero before starting
TAIL_S = 1.0                                # keep recording after the end
SAMPLE_S = 0.02                             # data row spacing
PHYSICS_HZ = 100                            # physics steps per second (2 steps per row)
VIDEO = True                                # set False to skip the video
VIDEO_FPS = 25                              # one frame every 0.04 s = every 2nd data row
VIDEO_CRF = 18                              # H.264 quality (lower = better, bigger)
GPU_AGGREGATE_PAIRS = 65536                 # PhysX asked for up to 12525 with v8's colliders
ROBOT_PATH = "/taurus"
GRIPPER_LINK = "{arm}_Grippers"
OUT_DIR = os.path.join(FOLDER, "isaac_runs")
RUN_NAME = "taurus_traj_{amp:g}deg_{dur:g}s_v2"
# ------------------------------------------------------------------------------

ALL_ARMS = ("L", "R")
SIDE = {"L": "left", "R": "right"}


class _Status:
    """Small window with progress and results."""

    def __init__(self):
        self.window = ui.Window("Trajectory run (v2)", width=620, height=340)
        self.lines = []
        with self.window.frame:
            with ui.VStack(spacing=6, height=0):
                self.head = ui.Label("starting", style={"font_size": 22})
                self.body = ui.Label("", word_wrap=True, style={"font_size": 14})

    def headline(self, text):
        self.head.text = text

    def log(self, text, error=False):
        print("[traj v2] " + text)
        (carb.log_error if error else carb.log_info)("[traj v2] " + text)
        self.lines.append(text)
        self.body.text = "\n".join(self.lines[-15:])

    def destroy(self):
        if self.window is not None:
            self.window.destroy()
            self.window = None


# ------------------------------------------------------------ trajectory --
def load_samples():
    if not os.path.isfile(TRAJ_FILE):
        raise FileNotFoundError(f"{TRAJ_FILE} not found")
    spec = importlib.util.spec_from_file_location("arm_trajectory", TRAJ_FILE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)  # fresh load each run, so edits are picked up
    return mod.generate_trajectory(**TRAJECTORY)


class Lookup:
    """Commanded angles at any time t (linear between the 50 Hz samples)."""

    def __init__(self, samples):
        self.t = [float(s["time_s"]) for s in samples]
        self.q = np.array([s["positions_rad"] for s in samples], dtype=float)
        self.g = [s["active_group"] for s in samples]
        self.p = [s["phase"] for s in samples]
        self.end = self.t[-1]

    def __call__(self, t):
        if t < 0.0:
            return self.q[0], "none", "settle"
        if t >= self.end:
            return self.q[-1], "none", "done"
        i = bisect.bisect_right(self.t, t) - 1
        t0, t1 = self.t[i], self.t[i + 1]
        a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        return self.q[i] + a * (self.q[i + 1] - self.q[i]), self.g[i + 1], self.p[i + 1]


def corke_rows(samples):
    """Timestamps and labels exactly as in Forward_Kinematics.csv: the generator's
    samples with repeated timestamps dropped (the first one kept)."""
    rows, seen = [], set()
    for s in samples:
        key = round(float(s["time_s"]), 9)
        if key not in seen:
            seen.add(key)
            rows.append((float(s["time_s"]), s["active_group"], s["phase"]))
    return rows


# ------------------------------------------------------------- helpers --
def joint_names(arm):
    return [f"q{i}{arm}" for i in range(1, 8)]


def quat_to_rpy(w, x, y, z):
    """Roll/pitch/yaw about fixed x, y, z (Corke's convention), radians."""
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def find_articulation_root(stage):
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    raise RuntimeError(f"No articulation root under {ROBOT_PATH}")


def prepare_physics_scene(stage):
    """100 Hz physics and big enough GPU pair buffers, in the session layer only."""
    scenes = [p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)]
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        prim = scenes[0] if scenes else UsdPhysics.Scene.Define(stage, "/physicsScene").GetPrim()
        api = PhysxSchema.PhysxSceneAPI.Apply(prim)
        rate = api.CreateTimeStepsPerSecondAttr()
        previous_rate = rate.Get()
        rate.Set(PHYSICS_HZ)
        for attr in (api.CreateGpuFoundLostAggregatePairsCapacityAttr(),
                     api.CreateGpuTotalAggregatePairsCapacityAttr()):
            attr.Set(max(int(attr.Get() or 0), GPU_AGGREGATE_PAIRS))
    return str(prim.GetPath()), bool(scenes), previous_rate


def zero_usd_drive_targets(stage):
    """Teleop may have left targets in USD; PhysX reads them at Play."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT_PATH)):
        if prim.IsA(UsdPhysics.RevoluteJoint):
            attr = UsdPhysics.DriveAPI(prim, "angular").GetTargetPositionAttr()
            if attr and attr.Get():
                attr.Set(0.0)


def v2_paths():
    name = RUN_NAME.format(amp=TRAJECTORY["amplitude_deg"], dur=TRAJECTORY["move_duration_s"])
    p = os.path.join(OUT_DIR, name)
    return {"name": name, "csv": p + ".csv", "corke": p + "_corke_format.csv", "json": p + ".json",
            "mp4": p + ".mp4", "frames": p + "_frames"}


def ffmpeg_command(ffmpeg, paths):
    return [ffmpeg, "-n", "-loglevel", "error", "-framerate", str(VIDEO_FPS),
            "-i", os.path.join(paths["frames"], "frame_%05d.png"),
            "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", "-c:v", "libx264", "-preset", "veryfast",
            "-crf", str(VIDEO_CRF), "-pix_fmt", "yuv420p", paths["mp4"]]


async def encode_video(app, paths, status):
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None:
        script = os.path.join(paths["frames"], "make_video.sh")
        cmd = " ".join(f'"{c}"' if " " in c or "%" in c or "(" in c else c for c in ffmpeg_command("ffmpeg", paths))
        with open(script, "x") as f:
            f.write("#!/bin/sh\n# Joins the frames into a video at true speed. Needs: sudo apt install ffmpeg\n" + cmd + "\n")
        os.chmod(script, 0o755)
        status.log("ffmpeg not found. Install it (sudo apt install ffmpeg), then run:")
        status.log(script)
        return None
    status.headline("making video")
    log_path = os.path.join(paths["frames"], "ffmpeg_log.txt")
    with open(log_path, "x") as log:
        proc = subprocess.Popen(ffmpeg_command(ffmpeg, paths), stdout=log, stderr=log)
        while proc.poll() is None:  # keep Isaac Sim responsive while it encodes
            await app.next_update_async()
    if proc.returncode != 0 or not os.path.isfile(paths["mp4"]):
        status.log(f"ffmpeg failed (code {proc.returncode}); see {log_path}", error=True)
        return None
    return paths["mp4"]


# ------------------------------------------------------------------ run --
async def run(status):
    job = {"frames": None, "saved": False}
    try:
        await _run(status, job)
    finally:
        # a run that ends before its data is saved leaves no half-filled v2 frames folder behind
        # (only the folder this run created; it would otherwise block the next run)
        if job["frames"] and not job["saved"] and os.path.isdir(job["frames"]):
            shutil.rmtree(job["frames"], ignore_errors=True)
            status.log("removed this run's unfinished frames folder")


async def _run(status, job):
    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    if not timeline.is_stopped():
        status.headline("not started")
        status.log("Press Stop first, then run this again.", error=True)
        return

    paths = v2_paths()
    wanted = [paths["csv"], paths["corke"], paths["json"]] + ([paths["mp4"], paths["frames"]] if VIDEO else [])
    existing = [os.path.basename(p) for p in wanted if os.path.exists(p)]
    if existing:
        status.headline("not started")
        status.log("These v2 files already exist and would be overwritten: " + ", ".join(existing), error=True)
        status.log("Rename or move them out of isaac_runs, then run again.", error=True)
        return
    steps_per_row = round(SAMPLE_S * PHYSICS_HZ)
    if abs(steps_per_row - SAMPLE_S * PHYSICS_HZ) > 1e-9:
        raise ValueError("SAMPLE_S must be a whole number of physics steps")
    steps_per_frame = round(PHYSICS_HZ / VIDEO_FPS)
    if VIDEO and abs(steps_per_frame - PHYSICS_HZ / VIDEO_FPS) > 1e-9:
        raise ValueError("PHYSICS_HZ / VIDEO_FPS must be a whole number")

    stop_teleop = getattr(builtins, "stop_teleop", None)
    if stop_teleop:
        stop_teleop()
        status.log("keyboard teleop switched off for this run")

    samples = load_samples()
    lookup = Lookup(samples)
    stage = omni.usd.get_context().get_stage()
    root = find_articulation_root(stage)
    zero_usd_drive_targets(stage)
    scene_path, existed, previous_rate = prepare_physics_scene(stage)
    status.log(f"physics {PHYSICS_HZ} Hz (was {previous_rate or 'default 60'}), scene {scene_path}, "
               f"GPU pair buffers {GPU_AGGREGATE_PAIRS}")
    status.log(f"{len(samples)} samples, {lookup.end:.2f} s long; arms following it: {', '.join(ARMS)}")
    status.log(f"amplitude {TRAJECTORY['amplitude_deg']:g} deg, {TRAJECTORY['move_duration_s']:g} s per move, "
               f"hold {TRAJECTORY['hold_duration_s']:g} s, scales {TRAJECTORY['joint_scales']}")

    os.makedirs(OUT_DIR, exist_ok=True)
    viewport = None
    if VIDEO:
        os.makedirs(paths["frames"])  # fails rather than reuse an existing folder
        job["frames"] = paths["frames"]
        viewport = get_active_viewport()
        if viewport is None:
            raise RuntimeError("No active viewport to capture")
        omni.usd.get_context().get_selection().clear_selected_prim_paths()  # no selection outline
        status.log(f"video: {VIDEO_FPS} frames per simulated second")

    timeline.play()
    for _ in range(3):
        await app.next_update_async()

    sim = tensors.create_simulation_view("numpy")
    sim.set_subspace_roots("/")
    art = sim.create_articulation_view(root)
    if art is None or art.count != 1:
        raise RuntimeError(f"Could not create an articulation view for {root}")
    dofs = list(art.shared_metatype.dof_names)
    links = list(art.shared_metatype.link_names)
    jidx = {arm: [dofs.index(n) for n in joint_names(arm)] for arm in ALL_ARMS}
    gidx = {arm: links.index(GRIPPER_LINK.format(arm=arm)) for arm in ALL_ARMS}
    which = np.array([0], dtype=np.int32)

    dt_nominal = 1.0 / PHYSICS_HZ
    n_total = int(round((SETTLE_S + lookup.end + TAIL_S) / dt_nominal))
    state = {"n": 0, "done": False, "error": None}
    rec = {"cmd": [], "act": [], "grip": []}   # one entry per physics step

    def step_time(n):
        return -SETTLE_S + n * dt_nominal

    def on_step(dt):
        if state["done"]:
            return
        try:
            if abs(dt - dt_nominal) > 1e-6:
                raise RuntimeError(f"physics is stepping at {1 / dt:.1f} Hz, not {PHYSICS_HZ} Hz")
            t = step_time(state["n"])
            q_cmd, _, _ = lookup(t)
            target = np.zeros((1, len(dofs)), dtype=np.float32)
            for arm in ARMS:
                target[0, jidx[arm]] = q_cmd
            art.set_dof_position_targets(target, which)
            q = np.asarray(art.get_dof_positions(), dtype=float).reshape(-1)
            tf = np.asarray(art.get_link_transforms(), dtype=float).reshape(-1, 7)  # x y z qx qy qz qw
            rec["cmd"].append([q_cmd[i] if arm in ARMS else 0.0 for arm in ALL_ARMS for i in range(7)])
            rec["act"].append([q[i] for arm in ALL_ARMS for i in jidx[arm]])
            rec["grip"].append([tf[gidx[arm]] for arm in ALL_ARMS])
            state["n"] += 1
            if state["n"] > n_total:
                state["done"] = True
        except Exception as exc:  # stop cleanly instead of erroring every step
            state["error"], state["done"] = exc, True

    frames = []          # (frame index, simulation time shown, captured (False = repeated))
    next_frame = 0
    wall0 = time.perf_counter()
    sub = omni.physx.get_physx_interface().subscribe_physics_step_events(on_step)
    while not state["done"]:
        if timeline.is_stopped():
            state["done"] = True
            sub = None
            status.headline("stopped")
            status.log("Simulation stopped before the end; nothing saved.", error=True)
            return
        n = state["n"]
        if VIDEO and n >= next_frame * steps_per_frame:
            timeline.pause()                      # freeze the robot at this simulation time
            await app.next_update_async()
            n_shown = state["n"]
            path = os.path.join(paths["frames"], f"frame_{next_frame:05d}.png")
            await capture_viewport_to_file(viewport, file_path=path).wait_for_result()
            frames.append((next_frame, step_time(n_shown), True))
            next_frame += 1
            while next_frame * steps_per_frame <= n_shown:  # physics jumped past a frame: repeat this image
                shutil.copyfile(path, os.path.join(paths["frames"], f"frame_{next_frame:05d}.png"))
                frames.append((next_frame, step_time(n_shown), False))
                next_frame += 1
            if not state["done"]:
                timeline.play()
        t = step_time(n)
        status.headline("settling at zero" if t < 0 else
                        f"running  {min(t, lookup.end):5.2f} / {lookup.end:.2f} s"
                        + (f"   (frame {next_frame})" if VIDEO else ""))
        await app.next_update_async()
    sub = None
    wall = time.perf_counter() - wall0
    if state["error"] is not None:
        raise state["error"]

    # ------------------------------------------------ data: every 0.02 s --
    cmd = np.array(rec["cmd"])                 # [steps, 14]
    act = np.array(rec["act"])                 # [steps, 14]
    grip = np.array(rec["grip"])               # [steps, 2, 7]
    steps = np.arange(len(act))
    keep = steps[steps % steps_per_row == 0]
    header = ["time_s", "phase", "active_group"]
    header += [f"cmd_{n}" for arm in ALL_ARMS for n in joint_names(arm)]
    header += [f"act_{n}" for arm in ALL_ARMS for n in joint_names(arm)]
    for arm in ALL_ARMS:
        header += [f"{arm}_grip_{c}" for c in ("x", "y", "z", "qw", "qx", "qy", "qz")]
    with open(paths["csv"], "x", newline="") as f:  # save the data first; "x": never overwrite
        w = csv.writer(f)
        w.writerow(header)
        for k in keep:
            t = round(step_time(k), 9)
            _, group, phase = lookup(t)
            row = [t, phase, group] + list(cmd[k]) + list(act[k])
            for a in range(2):
                x, y, z, qx, qy, qz, qw = grip[k, a]
                row += [x, y, z, qw, qx, qy, qz]
            w.writerow(row)

    job["saved"] = True

    # ------------------------------------- data: Corke's rows and columns --
    crow = corke_rows(samples)
    interpolated = 0
    with open(paths["corke"], "x", newline="") as f:
        w = csv.writer(f)
        cols = ["time_s", "active_group", "phase"]
        cols += [f"{n}_rad" for arm in ALL_ARMS for n in joint_names(arm)]
        for arm in ALL_ARMS:
            cols += [f"{SIDE[arm]}_{c}" for c in ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")]
        w.writerow(cols)
        for t, group, phase in crow:
            u = (t + SETTLE_S) * PHYSICS_HZ
            k0 = int(math.floor(u + 1e-9))
            a = u - k0
            if a < 1e-6:                       # on a physics step: measured value
                q, g = act[k0], grip[k0]
            else:                              # between two steps 0.01 s apart (hold rows only)
                interpolated += 1
                q = (1 - a) * act[k0] + a * act[k0 + 1]
                g = (1 - a) * grip[k0] + a * grip[k0 + 1]
            row = [t, group, phase] + list(q)
            for arm_i in range(2):
                x, y, z, qx, qy, qz, qw = g[arm_i]
                qn = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
                roll, pitch, yaw = quat_to_rpy(qw / qn, qx / qn, qy / qn, qz / qn)
                row += [x, y, z, float(roll), float(pitch), float(yaw)]
            w.writerow(row)

    # -------------------------------------------------------------- video --
    video = None
    if VIDEO:
        shown = np.array([fr[1] for fr in frames])
        slots = np.array([-SETTLE_S + fr[0] / VIDEO_FPS for fr in frames])
        video = {"fps": VIDEO_FPS, "frames": len(frames), "repeated_frames": sum(1 for fr in frames if not fr[2]),
                 "duration_s": len(frames) / VIDEO_FPS, "first_frame_sim_time_s": -SETTLE_S,
                 "max_frame_timing_error_s": float(np.abs(shown - slots).max()) if len(frames) else None,
                 "frames_folder": paths["frames"]}
        video["mp4"] = await encode_video(app, paths, status)
    if not timeline.is_stopped() and not timeline.is_playing():  # left paused after the last frame
        timeline.play()

    shoulders = {arm: [float(v) for v in np.asarray(art.get_link_transforms(), dtype=float).reshape(-1, 7)
                       [links.index(f"{arm}_Shoulder")][:3]] for arm in ALL_ARMS}
    meta = {
        "trajectory_settings": {k: list(v) if isinstance(v, tuple) else v for k, v in TRAJECTORY.items()},
        "arms_following_trajectory": list(ARMS), "arms_recorded": list(ALL_ARMS),
        "joint_map": {arm: dict(zip([f"joint_{i}" for i in range(1, 8)], joint_names(arm))) for arm in ALL_ARMS},
        "physics_hz": PHYSICS_HZ, "physics_rate_before_run": previous_rate, "sample_interval_s": SAMPLE_S,
        "rows": len(keep), "physics_steps": len(act), "settle_s": SETTLE_S, "tail_s": TAIL_S,
        "trajectory_end_s": lookup.end, "wall_clock_s": wall,
        "corke_format": {"rows": len(crow), "measured_rows": len(crow) - interpolated,
                         "interpolated_hold_rows": interpolated,
                         "note": "hold rows spaced 0.25/13 s are interpolated between two physics steps 0.01 s apart",
                         "rpy": "roll, pitch, yaw about fixed x, y, z axes (as in the Corke file)"},
        "usd": stage.GetRootLayer().realPath, "articulation_root": root,
        "units": {"angles": "rad", "positions": "m (robot base frame)"},
        "gripper_link": GRIPPER_LINK, "shoulder_origin_at_zero_pose_m": shoulders,
        "files": {k: v for k, v in paths.items() if k != "name"}, "video": video,
    }
    with open(paths["json"], "x") as f:
        json.dump(meta, f, indent=2)

    status.headline("done")
    status.log(f"{len(keep)} rows every {SAMPLE_S} s (physics {PHYSICS_HZ} Hz) -> {os.path.basename(paths['csv'])}")
    status.log(f"Corke format: {len(crow)} rows ({interpolated} hold rows interpolated) -> "
               f"{os.path.basename(paths['corke'])}")
    if video:
        status.log(f"video: {video['frames']} frames = {video['duration_s']:.1f} s at {VIDEO_FPS} fps"
                   + (f" -> {os.path.basename(video['mp4'])}" if video["mp4"] else ""))
    status.log(f"folder: {OUT_DIR}   (run took {wall:.0f} s)")
    errs = np.degrees(np.abs(cmd[keep] - act[keep]).max(axis=0))
    status.log("largest |commanded - actual| per joint, deg:")
    for a, arm in enumerate(ALL_ARMS):
        if arm in ARMS:
            status.log("   " + "   ".join(f"{n} {e:.2f}" for n, e in zip(joint_names(arm), errs[7 * a:7 * a + 7])))


def _finished(task, status):
    if task.cancelled():
        status.headline("cancelled")
    elif task.exception() is not None:
        status.headline("error")
        status.log(f"{type(task.exception()).__name__}: {task.exception()}", error=True)


old_task = getattr(builtins, "_trajv2_task", None)
if old_task is not None and not old_task.done():
    old_task.cancel()
old_status = getattr(builtins, "_trajv2_status", None)
if old_status is not None:
    old_status.destroy()
builtins._trajv2_status = _Status()
builtins._trajv2_task = asyncio.ensure_future(run(builtins._trajv2_status))
builtins._trajv2_task.add_done_callback(lambda t, s=builtins._trajv2_status: _finished(t, s))
