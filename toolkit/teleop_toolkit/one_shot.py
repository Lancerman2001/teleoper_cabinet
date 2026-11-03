"""Single-use authority for a temporary free-workspace configuration.

The normal configuration is never overwritten. The consumed marker survives a
process crash, so an interrupted free-workspace run cannot be armed twice.
"""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

from .config import load_config


class OneShotRun:
    def __init__(self, config):
        self.profile = Path(config['_config_path']).expanduser().resolve()
        restore = Path(config['control']['one_shot_restore_config']).expanduser()
        self.restore_profile = (self.profile.parent / restore if not restore.is_absolute() else restore).resolve()
        self.marker = self.profile.with_name(self.profile.name + '.consumed.json')
        self.record = None

    @staticmethod
    def _hash(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    def claim(self):
        if self.record is not None:
            raise RuntimeError('One-shot run has already been claimed')
        if self.restore_profile == self.profile:
            raise ValueError('One-shot restore configuration must be a different normal profile')
        normal = load_config(self.restore_profile)
        if normal['control'].get('one_shot_free_workspace', False):
            raise ValueError('One-shot restore configuration cannot itself be a one-shot profile')
        self.record = {
            'one_shot_profile': str(self.profile), 'restore_config': str(self.restore_profile),
            'normal_config_sha256': self._hash(self.restore_profile),
            'phase': 'claimed', 'claimed_utc': datetime.now(timezone.utc).isoformat(),
            'normal_configuration_modified': False,
        }
        try:
            with self.marker.open('x', encoding='utf-8') as stream:
                stream.write(json.dumps(self.record, ensure_ascii=False, indent=2) + '\n')
        except FileExistsError as exc:
            self.record = None
            raise RuntimeError('This one-shot free-workspace profile has already been consumed; '
                               'prepare a fresh profile (use ./full_test.sh for full-function tests)') from exc
        except BaseException:
            self.record = None
            raise
        return dict(self.record)

    def finish(self, result, error=None):
        if self.record is None:
            return None
        unchanged = self.restore_profile.exists() and self._hash(self.restore_profile) == self.record['normal_config_sha256']
        self.record.update(phase='finished', finished_utc=datetime.now(timezone.utc).isoformat(),
                           result=result, error=error, normal_config_unchanged=unchanged,
                           temporary_mode_authority_expired=True,
                           restore_mechanism='Normal profile remained unchanged; temporary profile is consumed')
        temporary = self.marker.with_name(self.marker.name + '.tmp')
        temporary.write_text(json.dumps(self.record, ensure_ascii=False, indent=2) + '\n')
        temporary.replace(self.marker)
        if not unchanged:
            raise RuntimeError('Normal restore configuration changed or disappeared during the one-shot test')
        return dict(self.record)
