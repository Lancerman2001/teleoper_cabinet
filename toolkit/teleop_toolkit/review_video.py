"""OpenCV review video with per-image joint pairing and causal jaw feedback."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import uuid

import numpy as np

from .camera_profiles import episode_camera
from .gripper_opening import CLOSED_OPENING, MAX_OPENING, opening_percent
from .time_alignment import StateHistory


def frame_values(frame, history, *, max_gripper_age_ms=200):
    stamp = int(frame['timestamp_ns'])
    generation = frame.get('xr_connection_generation')
    recorded = frame.get('pairing') or {}
    q = recorded.get('joint_deg_estimate')
    method = 'recorded_frame_pairing'
    if (recorded.get('status') == 'unpaired' or not isinstance(q, list)
            or len(q) != 6 or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in q)):
        pair, _ = history.pair(stamp, generation)
        q = None if pair is None else pair['joint_deg']
        method = 'unpaired' if pair is None else 'timestamp_interpolation'
    available = (frame.get('frame_timing') or {}).get('available_timestamp_ns')
    available = available or frame.get('pc_received_ns') or stamp
    grip = history.gripper(stamp, int(available), generation, round(max_gripper_age_ms * 1e6))
    return dict(joint_deg=q, joint_source=method, gripper=grip)


def draw_overlay(image, values, *, index, total, camera_number, relative_s):
    import cv2
    q = values['joint_deg']
    lines = [f'Frame {index + 1}/{total}  cam={camera_number}  t={relative_s:.3f}s']
    if q is None:
        lines += ['J1..J6: N/A (no timestamp match)']
    else:
        lines += [f'J{i+1}: {q[i]:+8.2f}   J{i+2}: {q[i+1]:+8.2f} deg' for i in (0, 2, 4)]
    grip = values['gripper']
    if grip is None:
        lines += ['Grip: N/A (missing/stale feedback)']
    else:
        opening, raw = grip['position'], grip['actpos']
        percent = opening_percent(opening)
        display = 'percentage unavailable' if percent is None else f'{percent:.1f}% open'
        lines += [f'Grip: {opening:g}/{MAX_OPENING}  {display}  age={grip["age_ms"]:.0f}ms']
        actual = 'N/A' if raw is None else f'{raw:g}'
        offset = f'  closed zero offset {raw-CLOSED_OPENING:+g}' if grip['mode'] == 2 and raw is not None else ''
        lines += [f'Raw actpos: {actual}{offset}']
    lines += ['Joint values: timestamp estimate']
    scale, spacing, margin = .43, 18, 8
    width = min(image.shape[1], max(cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0]
                                  for s in lines) + 2*margin)
    height = min(image.shape[0], len(lines)*spacing + margin)
    y0 = image.shape[0] - height
    roi = image[y0:, :width]
    roi[:] = cv2.addWeighted(roi, .35, np.zeros_like(roi), .65, 0)
    for i, text in enumerate(lines):
        cv2.putText(image, text, (margin, y0 + margin + 12 + i*spacing),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, (240, 255, 240), 1, cv2.LINE_AA)
    return image


def make_review_video(episode, output=None, *, fps=None, camera=None):
    import cv2
    episode = Path(episode).expanduser().resolve()
    manifest = json.loads((episode/'episode.json').read_text())
    camera_id = episode_camera(manifest, camera)
    camera_metadata = manifest['cameras'][camera_id] if camera_id else manifest.get('camera', {})
    with (episode / 'frames.jsonl').open() as stream:
        frames = [json.loads(line) for line in stream if line.strip()]
    frames = sorted((frame for frame in frames if frame['stream'] == 'rgb' and frame.get('camera_id') == camera_id),
                    key=lambda r: (r['timestamp_ns'], r['frame_index']))
    if not frames:
        raise ValueError('该段录制没有RGB图像')
    fps = float(camera_metadata.get('requested_profile', {}).get('fps', 30) if fps is None else fps)
    if not math.isfinite(fps) or not 1 <= fps <= 120:
        raise ValueError('视频帧率必须介于1和120')
    name = f'{episode.name}-{camera_id}-overlay.mp4' if camera_id else f'{episode.name}-overlay.mp4'
    output = (Path(output).expanduser().resolve() if output else episode.parent.parent/'reviews'/name)
    if output.suffix.lower() != '.mp4':
        raise ValueError('输出视频需要.mp4后缀')
    index_path = output.with_suffix('.frames.jsonl')
    report_path = output.with_suffix('.json')
    if any(path.exists() for path in (output, index_path, report_path)):
        raise FileExistsError(f'输出已存在：{output}')
    history = StateHistory(episode/'states.jsonl', 100_000_000)
    output.parent.mkdir(parents=True, exist_ok=True)
    temp = output.with_name(f'.{output.stem}-{uuid.uuid4().hex[:8]}.mp4')
    temp_index = temp.with_suffix('.frames.jsonl')
    writer = None
    first_ns = frames[0]['timestamp_ns']
    brightness, missing_joint, missing_gripper = [], 0, 0
    frame_size = None
    try:
        with temp_index.open('x', encoding='utf-8') as sidecar:
            for i, frame in enumerate(frames):
                source = (episode/frame['file']).resolve()
                if not source.is_relative_to(episode):
                    raise ValueError('图像路径超出了录制目录')
                image = cv2.imread(str(source), cv2.IMREAD_COLOR)
                if image is None:
                    raise OSError(f'无法读取图像：{source}')
                size = image.shape[1], image.shape[0]
                if writer is None:
                    frame_size = size
                    writer = cv2.VideoWriter(str(temp), cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
                    if not writer.isOpened():
                        raise RuntimeError('OpenCV无法创建MP4视频')
                elif size != frame_size:
                    raise ValueError('图像分辨率在录制中发生变化')
                gray = float(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).mean())
                brightness.append(gray)
                values = frame_values(frame, history)
                missing_joint += values['joint_deg'] is None
                missing_gripper += values['gripper'] is None
                relative_s = (frame['timestamp_ns']-first_ns)/1e9
                draw_overlay(image, values, index=i, total=len(frames), camera_number=frame['frame_number'],
                             relative_s=relative_s)
                writer.write(image)
                sidecar.write(json.dumps(dict(video_frame_index=i, source_frame_index=frame['frame_index'],
                    camera_frame_number=frame['frame_number'], file=frame['file'],
                    timestamp_ns=frame['timestamp_ns'], relative_s=relative_s, gray_mean=gray, **values),
                    ensure_ascii=False, allow_nan=False)+'\n')
        writer.release()
        writer = None
        reader = cv2.VideoCapture(str(temp))
        decoded = 0
        try:
            while True:
                ok, _ = reader.read()
                if not ok:
                    break
                decoded += 1
        finally:
            reader.release()
        if decoded != len(frames):
            raise RuntimeError(f'视频校验帧数不符：{decoded}/{len(frames)}')
        temp.rename(output)
        temp_index.rename(index_path)
    finally:
        if writer is not None:
            writer.release()
        temp.unlink(missing_ok=True)
        temp_index.unlink(missing_ok=True)
    report = dict(episode=str(episode), video=str(output), per_frame_index=str(index_path),
        codec='mp4v', fps=fps, resolution=list(frame_size), frames=len(frames), decoded_frames=decoded,
        video_duration_s=len(frames)/fps, source_timestamp_span_s=(frames[-1]['timestamp_ns']-first_ns)/1e9,
        missing_joint_frames=missing_joint, missing_gripper_frames=missing_gripper,
        gripper_percent_definition=f'100*(opening-{CLOSED_OPENING})/({MAX_OPENING}-{CLOSED_OPENING}); '
            'mode=2 gives opening=1, otherwise use raw actpos; SDK units',
        joint_units='deg', joint_alignment='per-image recorded pairing or bounded timestamp interpolation',
        gripper_alignment='latest feedback at or before image time; <=200ms old; available by frame receipt',
        raw_images_changed=False, brightness_first_frame=brightness[0],
        brightness_near_one_second=brightness[min(len(brightness)-1, round(fps))],
        hardware_synchronized=False)
    if camera_id is not None:
        report['camera_id'] = camera_id
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description='OpenCV逐帧叠加关节和夹爪反馈，生成录制回看视频；不连接设备')
    parser.add_argument('episode', help='包含episode.json、frames.jsonl和states.jsonl的目录')
    parser.add_argument('--output')
    parser.add_argument('--fps', type=float)
    parser.add_argument('--camera', help='多相机录制的视角，例如 cam2，默认取首个已录制视角')
    args = parser.parse_args(argv)
    try:
        print(json.dumps(make_review_video(args.episode, args.output, fps=args.fps, camera=args.camera),
                         ensure_ascii=False, indent=2))
    except (ValueError, OSError, RuntimeError) as exc:
        parser.exit(1, f'错误：{exc}\n')


if __name__ == '__main__':
    main()
