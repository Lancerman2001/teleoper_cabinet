"""Export contiguous, dual-RGB RML63 demonstrations for a fixed-gripper policy."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from functools import partial
import json
from pathlib import Path
import re
import tempfile

import numpy as np
from PIL import Image

from . import time_alignment as alignment


FPS = 15
CAMERAS = ("cam1", "cam2")
JOINTS = [f"joint_{i}_deg" for i in range(1, 7)]
NS = 1_000_000_000
PAIR_LIMIT_NS = 18_000_000
STATE_LIMIT_NS = 50_000_000
ACCEPTED_TIMING_ESTIMATE = {"physical_calibration_missing"}


class FixedGripperCommands(alignment.Commands):
    def action(self, decision, end):
        return self.arm_action(decision, end)


def ordered_source_files(episode):
    return [episode / name for name in ("episode.json", "frames.jsonl", "states.jsonl",
                                       "../../events.jsonl")]


def plan_episode(episode, *, trim_offset=None):
    source_files = ordered_source_files(episode)
    manifest_file, frames_file, states_file, events_file = source_files
    signature = [alignment._fingerprint(file) for file in source_files]
    manifest = alignment._json(manifest_file)
    if (manifest["mode"] != "rgb" or set(manifest["cameras"]) != set(CAMERAS)
            or not manifest["finished"] or not manifest["data_complete"]
            or manifest["result"] != "completed"):
        raise ValueError(f"Expected a completed dual-RGB recording: {episode}")

    history = alignment.StateHistory(states_file, STATE_LIMIT_NS)
    commands = FixedGripperCommands(events_file)
    origin = manifest["actual_start_ns"]
    stop = manifest["requested_stop_ns"]
    trim_after = origin + trim_offset if trim_offset is not None else origin
    manual_commands = [row for row in commands.arms
                       if trim_after <= row["started_ns"] < stop and row["success"] and row["joint_deg"]]
    if not manual_commands:
        raise ValueError(f"No acknowledged manual joint commands: {episode}")
    first_decision = manual_commands[0]["started_ns"]
    home_requests = [row["requested_ns"] for _, row in alignment._rows(events_file)
                     if row.get("event") == "return_home_requested"
                     and first_decision <= row.get("requested_ns", 0) < stop]
    last_interval = min(stop, manual_commands[-1]["started_ns"] + NS // 3, *home_requests)

    by_camera = defaultdict(list)
    for index, row in alignment._rows(frames_file):
        by_camera[row["camera_id"]].append((index, row))
    frames = {
        camera: list(alignment._aligned_frames(
            episode, history,
            alignment.Calibration(None, alignment._camera_manifest(manifest, camera), 20.),
            camera, rows=by_camera[camera]))
        for camera in CAMERAS
    }
    groups = list(alignment._multiview_rows(
        frames, "cam1", ("rgb",), PAIR_LIMIT_NS / 1e6, commands))
    frames_by_index = {row["alignment_index"]: row for rows in frames.values() for row in rows}

    segments = []
    rejects = Counter()
    previous = None
    for row in alignment._training_rows(groups, history, commands, manifest, FPS, 100_000_000, 200_000_000):
        decision = row["decision_timestamp_ns"]
        if decision < first_decision or row["interval_end_ns"] > last_interval:
            continue
        reasons = set(row["invalid_reasons"]) - ACCEPTED_TIMING_ESTIMATE
        if reasons:
            rejects.update(sorted(reasons))
            continue
        views = {camera: frames_by_index[row["views"][f"{camera}/rgb"]["alignment_index"]]
                 for camera in CAMERAS}
        if trim_offset is not None and any(v["sample_timestamp_ns"] < trim_after for v in views.values()):
            rejects["observation_before_requested_trim"] += 1
            continue
        segment = views["cam1"]["state_segment"]
        arm = row["action"]["arm_command"]
        action_time = max(decision, arm["finished_ns"])
        # An observation from before a state gap cannot label an action taken in
        # or after the gap. The next valid state segment starts a new episode.
        if segment + 1 < len(history.times):
            right_edge = history.times[segment][-1]
            next_sample = history.times[segment + 1][0]
            if action_time >= next_sample or (
                    next_sample - right_edge > STATE_LIMIT_NS and action_time > right_edge):
                rejects["action_crosses_state_segment"] += 1
                continue
        sample = dict(grid=row["step_index"], decision_ns=decision,
                      interval_end_ns=row["interval_end_ns"], state_segment=segment,
                      state=row["joint_deg"], action=row["action"]["joint_deg"],
                      action_source=row["action"]["source"], arm_event_index=arm["source_event_index"],
                      views={camera: dict(file=view["file"], timestamp_ns=view["sample_timestamp_ns"],
                                          state_indices=view["state_indices"],
                                          state_timestamps_ns=view["state_timestamps_ns"],
                                          available_ns=view["available_timestamp_ns"])
                             for camera, view in views.items()})
        if (previous is None or previous["grid"] + 1 != sample["grid"]
                or previous["state_segment"] != segment):
            segments.append([])
        segments[-1].append(sample)
        previous = sample

    if not segments:
        raise ValueError(f"No contiguous training samples: {episode}")

    state_gaps = [(a[-1], b[0]) for a, b in zip(history.times, history.times[1:])
                  if b[0] - a[-1] > STATE_LIMIT_NS]
    raw_camera_rejects = [
        dict(cam1_timestamp_ns=row["sample_timestamp_ns"], span_ms=row["camera_span_ms"],
             inside_manual=first_decision <= row["sample_timestamp_ns"] <= manual_commands[-1]["started_ns"])
        for row in groups if "camera_group_span_exceeded" in row["invalid_reasons"]
    ]
    return dict(episode=episode, signature=signature, origin=origin, trim_offset=trim_offset,
                manual_start_ns=first_decision, manual_end_ns=last_interval, segments=segments,
                state_gaps=state_gaps, raw_camera_rejects=raw_camera_rejects, rejects=dict(rejects))


def video_key(camera):
    return f"observation.images.{camera}"


def add_segment(dataset, plan, segment, mappings):
    episode = plan["episode"]
    episode_index = dataset.num_episodes
    singleton_stats = {}
    if len(segment) == 1:
        from lerobot.datasets.compute_stats import RunningQuantileStats, auto_downsample_height_width

    for frame_index, sample in enumerate(segment):
        entry = {"task": "开门操作", "observation.state": np.asarray(sample["state"], dtype=np.float32),
                 "action": np.asarray(sample["action"], dtype=np.float32)}
        for camera, view in sample["views"].items():
            with Image.open(episode / view["file"]) as image:
                rgb = np.asarray(image.convert("RGB"))
            key = video_key(camera)
            entry[key] = rgb
            if len(segment) == 1:
                reduced = auto_downsample_height_width(rgb.transpose(2, 0, 1))
                tracker = RunningQuantileStats()
                tracker.update(reduced.transpose(1, 2, 0).reshape(-1, 3))
                singleton_stats[key] = tracker.get_statistics()
        dataset.add_frame(entry)
        mapping = dict(sample, episode_index=episode_index, frame_index=frame_index,
                       source_episode=str(episode))
        mappings.write(json.dumps(mapping, ensure_ascii=False) + "\n")
    if singleton_stats:
        # LeRobot 0.7.0's streaming writer omits video statistics when a
        # segment has one frame. Supply the same pixel statistics separately.
        encoder = dataset._require_writer("save_episode")._streaming_encoder
        finish = encoder.finish_episode

        def finish_with_statistics():
            return {key: (path, stats if stats is not None else singleton_stats[key])
                    for key, (path, stats) in finish().items()}

        encoder.finish_episode = finish_with_statistics
        try:
            dataset.save_episode()
        finally:
            del encoder.finish_episode
    else:
        dataset.save_episode()


def write_dataset(root, repo_id, plans):
    import av
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    av.logging.set_level(av.logging.ERROR)
    features = {
        "observation.state": {"dtype": "float32", "shape": (6,), "names": JOINTS},
        "action": {"dtype": "float32", "shape": (6,), "names": JOINTS},
        **{video_key(camera): {"dtype": "video", "shape": (480, 640, 3),
                               "names": ["height", "width", "channel"]}
           for camera in CAMERAS},
    }
    dataset = LeRobotDataset.create(
        repo_id=repo_id, root=root, fps=FPS, features=features, robot_type="rml63", use_videos=True,
        streaming_encoding=True, video_backend="pyav", encoder_threads=2,
        # Give each segment its own shard. Concatenating short H.264 clips can
        # overlap decode timestamps at joins, depending on the encoder's B-frame count.
        video_files_size_in_mb=1 / 1024,
        rgb_encoder=RGBEncoderConfig(vcodec="h264", crf=19, g=15, preset="veryfast"),
    )
    summaries = []
    with (root / "source_frames.jsonl").open("x", encoding="utf-8") as mappings:
        for i, plan in enumerate(plans, 1):
            source_episodes = []
            for segment in plan["segments"]:
                source_episodes.append(dataset.num_episodes)
                add_segment(dataset, plan, segment, mappings)
            summaries.append(dict(source_episode=str(plan["episode"]), source_manifest=plan["signature"],
                                  output_episodes=source_episodes, recording_start_ns=plan["origin"],
                                  manual_start_ns=plan["manual_start_ns"], manual_end_ns=plan["manual_end_ns"],
                                  trim_offset_ns=plan["trim_offset"], rejected_training_rows=plan["rejects"],
                                  state_gaps_ns=plan["state_gaps"],
                                  rejected_camera_pairs=plan["raw_camera_rejects"]))
            print(f"[{i}/{len(plans)}] {plan['episode'].name} · {dataset.num_episodes} output episodes",
                  flush=True)
    dataset.finalize()
    dataset.meta.update_chunk_settings(video_files_size_in_mb=200)
    for plan in plans:
        if [alignment._fingerprint(p) for p in ordered_source_files(plan["episode"])] != plan["signature"]:
            raise RuntimeError(f"Source changed during export: {plan['episode']}")
    report = dict(fps=FPS, cameras=CAMERAS, state_gap_limit_ns=STATE_LIMIT_NS,
                  camera_pair_limit_ns=PAIR_LIMIT_NS, original_recordings=len(plans),
                  output_episodes=dataset.num_episodes, frames=sum(len(s) for p in plans for s in p["segments"]),
                  timing="Host-mapped camera timestamps. No physical timing calibration.",
                  policy="Fixed gripper. Six measured joint angles and six SDK-acknowledged absolute joint targets, in degrees.",
                  sources=summaries)
    alignment._write_json(root / "conversion_report.json", report)


def find_source_episodes(source, *, session_pattern="session-*", date_folder=None):
    if date_folder is None:
        roots = [source, *(p for p in source.glob("[0-9][0-9][0-9][0-9]") if p.is_dir() and not p.is_symlink())]
    else:
        if re.fullmatch(r"[0-9]{4}", date_folder) is None:
            raise ValueError("--date must be in MMDD format")
        try:
            datetime.strptime("2000" + date_folder, "%Y%m%d")
        except ValueError:
            raise ValueError("--date must be a valid month and day in MMDD format") from None
        date_path = source / date_folder
        roots = [date_path] if date_path.is_dir() and not date_path.is_symlink() else []

    by_recording = {}
    for root in roots:
        for path in root.glob(f"{session_pattern}/episodes/episode-*/episode.json"):
            episode = path.parent
            key = (episode.parents[1].name, episode.name)
            if key in by_recording:
                raise ValueError(f"Source recording appears in multiple folders: {key[0]}/{key[1]}")
            by_recording[key] = episode
    return [by_recording[key] for key in sorted(by_recording)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repo-id", default="local/open_door_rgb2_15hz")
    parser.add_argument("--session", help="Export one source session by name.")
    parser.add_argument("--date", help="Export one MMDD folder under the source task directory.")
    parser.add_argument("--trim-start-s", type=float,
                        help="Start this number of seconds after the selected recording begins. Requires exactly one source episode.")
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    if output.exists() or output.is_relative_to(source):
        parser.error("Output must be a new directory outside the source data")
    try:
        paths = find_source_episodes(source, session_pattern=args.session or "session-*", date_folder=args.date)
    except ValueError as exc:
        parser.error(str(exc))
    if not paths:
        parser.error("No source episodes found")
    trim_offset = None
    if args.trim_start_s is not None:
        offset_ns = args.trim_start_s * NS
        if len(paths) != 1 or not np.isfinite(offset_ns) or offset_ns < 0:
            parser.error("--trim-start-s requires one source episode and a finite, nonnegative offset")
        trim_offset = round(offset_ns)
    with ThreadPoolExecutor(max_workers=4) as pool:
        plans = list(pool.map(partial(plan_episode, trim_offset=trim_offset), paths))
    print(f"Prepared {len(plans)} source recordings", flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f".{output.name}-", dir=output.parent) as temporary:
        staging = Path(temporary) / "dataset"
        write_dataset(staging, args.repo_id, plans)
        if output.exists():
            raise FileExistsError(output)
        staging.rename(output)


if __name__ == "__main__":
    main()
