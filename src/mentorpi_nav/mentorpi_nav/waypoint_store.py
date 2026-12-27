"""Atomic JSON waypoint persistence for MentorPi navigation."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import time
from typing import Any
import uuid

from .planner import normalize_angle


DEFAULT_WAYPOINTS_PATH = Path.home() / 'maps' / 'waypoints.json'
MAX_WAYPOINT_NAME_LEN = 64


def _validate_name(name: str) -> str:
    if not isinstance(name, str):
        raise ValueError('waypoint name must be a string')
    cleaned = name.strip()
    if not cleaned:
        raise ValueError('waypoint name cannot be empty')
    if len(cleaned) > MAX_WAYPOINT_NAME_LEN:
        cleaned = cleaned[:MAX_WAYPOINT_NAME_LEN].strip()
    return cleaned


def _validate_coord(value: Any, label: str) -> float:
    try:
        num = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'invalid {label}: {value!r}') from exc
    if not math.isfinite(num):
        raise ValueError(f'non-finite {label}: {value!r}')
    return num


class WaypointStore:
    """Thread-safe-friendly atomic JSON store for named 2D map waypoints."""

    def __init__(self, path: Path | str = DEFAULT_WAYPOINTS_PATH) -> None:
        self._path = Path(path).expanduser()
        self._waypoints: list[dict[str, Any]] = []
        self._load_error: str | None = None
        self.load()

    @property
    def path(self) -> Path:
        return self._path

    @property
    def load_error(self) -> str | None:
        return self._load_error

    def load(self) -> list[dict[str, Any]]:
        """Load waypoints from disk; missing or corrupt files degrade gracefully."""
        self._load_error = None
        if not self._path.exists():
            self._waypoints = []
            return self.list_waypoints()

        try:
            raw = json.loads(self._path.read_text(encoding='utf-8'))
            entries = raw.get('waypoints', []) if isinstance(raw, dict) else []
            loaded: list[dict[str, Any]] = []
            seen_ids: set[str] = set()
            for item in entries:
                if not isinstance(item, dict):
                    continue
                try:
                    wp_id = str(item.get('id', '')).strip() or self._new_id()
                    if wp_id in seen_ids:
                        continue
                    name = _validate_name(item.get('name', ''))
                    x = round(_validate_coord(item.get('x'), 'x'), 4)
                    y = round(_validate_coord(item.get('y'), 'y'), 4)
                    yaw = round(normalize_angle(_validate_coord(item.get('yaw', 0.0), 'yaw')), 4)
                    created_at_raw = item.get('created_at', time.time())
                    created_at = round(_validate_coord(created_at_raw, 'created_at'), 2)
                except ValueError:
                    continue
                seen_ids.add(wp_id)
                loaded.append(
                    {
                        'id': wp_id,
                        'name': name,
                        'x': x,
                        'y': y,
                        'yaw': yaw,
                        'created_at': created_at,
                    }
                )
            self._waypoints = loaded
        except (OSError, json.JSONDecodeError) as exc:
            self._load_error = str(exc)
            self._waypoints = []
        return self.list_waypoints()

    def _new_id(self) -> str:
        return f'wp_{int(time.time() * 1000)}_{uuid.uuid4().hex[:6]}'

    def _persist(self) -> None:
        self._path.parent.mkdir(parents=True, exist_ok=True)
        payload = json.dumps(
            {'waypoints': self._waypoints},
            ensure_ascii=False,
            indent=2,
        )
        tmp_path = self._path.with_name(
            f'.{self._path.name}.tmp.{os.getpid()}.{uuid.uuid4().hex[:6]}'
        )
        try:
            with tmp_path.open('w', encoding='utf-8') as fh:
                fh.write(payload)
                fh.write('\n')
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp_path, self._path)
        finally:
            if tmp_path.exists():
                try:
                    tmp_path.unlink()
                except OSError:
                    pass

    def list_waypoints(self) -> list[dict[str, Any]]:
        return [dict(wp) for wp in self._waypoints]

    def get_waypoint(self, waypoint_id: str) -> dict[str, Any] | None:
        target = str(waypoint_id).strip()
        for wp in self._waypoints:
            if wp['id'] == target:
                return dict(wp)
        return None

    def save_waypoint(
        self,
        *,
        name: str,
        x: float,
        y: float,
        yaw: float = 0.0,
        waypoint_id: str | None = None,
        created_at: float | None = None,
    ) -> dict[str, Any]:
        """Insert or update (by ``waypoint_id``) a waypoint and persist atomically."""
        cleaned_name = _validate_name(name)
        x_val = round(_validate_coord(x, 'x'), 4)
        y_val = round(_validate_coord(y, 'y'), 4)
        yaw_val = round(normalize_angle(_validate_coord(yaw, 'yaw')), 4)
        ts_val = round(
            _validate_coord(time.time() if created_at is None else created_at, 'created_at'),
            2,
        )

        wp_id = str(waypoint_id).strip() if waypoint_id else self._new_id()
        for existing in self._waypoints:
            if existing['id'] == wp_id:
                existing['name'] = cleaned_name
                existing['x'] = x_val
                existing['y'] = y_val
                existing['yaw'] = yaw_val
                self._persist()
                return dict(existing)

        record = {
            'id': wp_id,
            'name': cleaned_name,
            'x': x_val,
            'y': y_val,
            'yaw': yaw_val,
            'created_at': ts_val,
        }
        self._waypoints.append(record)
        self._persist()
        return dict(record)

    def delete_waypoint(self, waypoint_id: str) -> bool:
        target = str(waypoint_id).strip()
        if not target:
            return False
        before = len(self._waypoints)
        self._waypoints = [wp for wp in self._waypoints if wp['id'] != target]
        if len(self._waypoints) == before:
            return False
        self._persist()
        return True

    def rename_waypoint(self, waypoint_id: str, new_name: str) -> dict[str, Any] | None:
        target = str(waypoint_id).strip()
        cleaned = _validate_name(new_name)
        for wp in self._waypoints:
            if wp['id'] == target:
                wp['name'] = cleaned
                self._persist()
                return dict(wp)
        return None

    def to_json(self) -> str:
        return json.dumps(
            {'waypoints': self._waypoints},
            ensure_ascii=False,
            separators=(',', ':'),
        )
