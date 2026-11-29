# Copyright 2025-2026 Lucy Robotics Team
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Where a preset's files live, and the small metadata file that points at one."""

from __future__ import annotations

from datetime import datetime
from datetime import timezone
from pathlib import Path

import yaml


def now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec='microseconds').replace('+00:00', 'Z')


def template_config(package_root: Path, stock_preset_name: str) -> Path:
    """Stock template to read (never written by the default apply path)."""
    return package_root / "config/hardware/configs" / f"{stock_preset_name}.yaml"


def preset_path(hardware_dir: Path, preset_name: str) -> Path:
    return hardware_dir / "configs" / f"{preset_name}.yaml"


def stock_joint_limits(package_root: Path) -> dict[str, tuple[float, float]]:
    path = package_root / "config/hardware/urdf_limits_stock.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8")) if path.is_file() else None
    joints = data.get("joints") if isinstance(data, dict) else None
    if not isinstance(joints, dict):
        return {}
    return {str(j): (float(v[0]), float(v[1])) for j, v in joints.items()}


def joint_limits_text(limits: dict[str, tuple[float, float]]) -> str:
    return yaml.safe_dump(
        {"joints": {j: [float(f"{lo:g}"), float(f"{hi:g}")] for j, (lo, hi) in limits.items()}},
        sort_keys=False,
        default_flow_style=None,
    )


def write_active_meta(hardware_dir: Path, preset_name: str) -> None:
    meta = hardware_dir / 'active_meta.yaml'
    payload = {}
    if meta.is_file():
        payload = yaml.safe_load(meta.read_text(encoding='utf-8')) or {}
    payload.update({'name': preset_name, 'activated_at': now()})
    meta.write_text(yaml.safe_dump(payload, sort_keys=False), encoding='utf-8')
