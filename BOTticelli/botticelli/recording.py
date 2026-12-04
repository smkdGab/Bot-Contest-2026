"""Bounded asynchronous JSONL writer and a streaming, network-free reader."""
from dataclasses import asdict
from importlib.metadata import distributions
import json
from pathlib import Path
import platform
import queue
import threading
import time

from .config import Config
from .protocol import LidarFrame
from .control import Observation

IR_SIM_REVISION = "96e3d6454dbb6a2bbedeee18bf77e685f4071d3d"


def versions():
    return {d.metadata["Name"]: d.version for d in distributions()}


class Recorder:
    def __init__(self, path: str, config: Config | None, backend: str, *, setup=None,
                 sensor_metadata=None, origin=None):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.file = open(path, "x", encoding="utf8")
        self.queue = queue.Queue(maxsize=256)
        self.error = None
        self.closing = threading.Event()
        self.origin = time.monotonic() if origin is None else origin
        self.sensor_recording = sensor_metadata is not None
        self.path = Path(path)
        self.frames = self.path.with_name(self.path.name + '.frames')
        self.frame_number = 0
        # Config is reconstructed from known dataclasses: token and arbitrary YAML keys cannot leak.
        metadata = {"type": "metadata", "schema": 1, "time": 0, "backend": backend,
                    "monotonic_origin": self.origin,
                    "config": asdict(config) if config is not None else None, "python": platform.python_version(),
                    "dependencies": versions(), "ir_sim_revision": IR_SIM_REVISION}
        if setup is not None:
            metadata.update(schema=2, backend="battle", setup=setup)
            metadata.pop("config")
        if self.sensor_recording:
            metadata.update(schema=3, backend='sensors', session=sensor_metadata)
            metadata.pop('config')
        self.file.write(json.dumps(metadata, allow_nan=False) + "\n")
        self.thread = threading.Thread(target=self._write, name="jsonl-writer", daemon=True)
        self.thread.start()

    def emit(self, kind: str, data, now=None):
        if self.closing.is_set():
            raise RuntimeError("Recording is already closed")
        if self.error is not None:
            raise RuntimeError("Recording failed") from self.error
        item = {"type": kind, "time": (time.monotonic() if now is None else now)-self.origin, "data": data}
        try:
            self.queue.put_nowait(item)
        except queue.Full as error:
            if self.sensor_recording:
                self.error = RuntimeError('Recording queue overflow; recording incomplete')
                self.closing.set()
                raise RuntimeError(str(self.error)) from error
            # Stop the session rather than blocking control or silently losing records.
            raise RuntimeError("Recording cannot keep up; session stopped") from error

    def emit_image(self, data, jpeg, now=None):
        """Sidecar writes are performed exclusively by the existing writer thread."""
        self.emit('camera', dict(data, _jpeg=jpeg), now)

    def _write(self):
        try:
            while not self.closing.is_set() or not self.queue.empty():
                try:
                    item = self.queue.get(timeout=0.05)
                except queue.Empty:
                    continue
                if self.sensor_recording and item['type'] == 'camera':
                    jpeg = item['data'].pop('_jpeg', None)
                    if jpeg is not None:
                        self.frames.mkdir(exist_ok=True)
                        self.frame_number += 1
                        name = f'{self.frame_number:08d}.jpg'
                        with (self.frames / name).open('xb') as frame:
                            frame.write(jpeg)
                        item['data']['image'] = self.frames.name + '/' + name
                self.file.write(json.dumps(item, allow_nan=False, separators=(",", ":")) + "\n")
            if self.sensor_recording:
                self.file.flush()
                self.file.write(json.dumps(dict(type='recording_end', time=time.monotonic()-self.origin,
                    data=dict(complete=self.error is None))) + '\n')
        except Exception as error:
            self.error = error
        finally:
            try:
                self.file.close()
            except OSError as error:
                self.error = error
            if self.sensor_recording and self.error is not None:
                try:
                    with self.path.with_name(self.path.name + '.incomplete').open('x') as marker:
                        marker.write('Recording incomplete\n')
                except OSError:
                    pass  # absence of a successful recording_end still signals failure

    def close(self):
        self.closing.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            self.error = RuntimeError("Recording writer did not finish within 2 seconds")
            raise self.error
        if self.error is not None:
            raise RuntimeError("Recording failed") from self.error


def read(path):
    """Yield one record at a time; no backend is imported or constructed by replay."""
    with open(path, encoding="utf8") as source:
        for line in source:
            item = json.loads(line)
            if item.get("type") not in {"metadata", "command", "state", "observation", "lidar", "setup", "commands", "snapshot", "contact", "damage", "pop", "elimination", "pause", "result", "sensor", "camera", "logs", "health", "session", "recording_end"}:
                raise ValueError("Unknown recording record type")
            yield item


def observation_from_dict(data):
    data = dict(data)
    from .protocol import SensorReading
    data["sensors"] = tuple(SensorReading(**item) for item in data.get("sensors", []))
    if data.get("lidar") is not None:
        data["lidar"] = lidar_from_dict(data["lidar"])
    return Observation(**data)


def lidar_from_dict(data):
    data = dict(data)
    data["values_mm"] = tuple(data["values_mm"])
    if len(data["values_mm"]) != 512:
        raise ValueError("Recording LiDAR must have 512 values")
    return LidarFrame(**data)
