"""Camera IDs used by recording profiles and episode readers."""

CAMERA_IDS = ('cam1', 'cam2', 'cam3', 'cam4')


def validate_camera_serials(cameras):
    if not isinstance(cameras, dict) or not cameras or set(cameras) - set(CAMERA_IDS):
        raise ValueError('recording.episodes.cameras 须配置 cam1 至 cam4 中的至少一路')
    serials = list(cameras.values())
    if any(not isinstance(s, str) or not s.strip() or s != s.strip() for s in serials):
        raise ValueError('相机序列号须为非空字符串，不能包含首尾空格')
    if len(set(serials)) != len(serials):
        raise ValueError('每个相机视角须使用不同的序列号')


def episode_camera(manifest, requested=None):
    cameras = manifest.get('cameras') or {}
    camera_id = requested if requested is not None else next(iter(sorted(cameras)), None)
    if camera_id is not None and camera_id not in cameras:
        raise ValueError(f'录制中没有相机 {camera_id}')
    return camera_id
