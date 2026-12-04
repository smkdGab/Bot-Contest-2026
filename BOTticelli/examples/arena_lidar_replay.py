"""Generate a network-free dashboard replay of two bots in a 1.5 m arena."""
import argparse
from dataclasses import replace
import math

import numpy as np

from botticelli.config import Arena, Lidar
from botticelli.recording import Recorder
from botticelli.simulation import RayCaster


# Time, then the two scripted (x, y, heading in degrees) poses. Positions are in meters.
KEYFRAMES = (
    (0, (0.24, 0.66, 3), (1.19, 0.88, 171)),
    (3, (0.34, 0.69, 5), (1.03, 0.79, 166)),
    (5, (0.43, 0.70, 2), (0.92, 0.75, 174)),
    (7, (0.48, 0.70, 0), (0.856, 0.70, 180)),
    (9, (0.48, 0.69, 4), (0.871, 0.76, 187)),
    (10.5, (0.478, 0.70, -3), (0.861, 0.71, 177)),
    (12, (0.38, 0.69, 3), (1.11, 0.85, 195)),
)


def poses_at(seconds):
    times = [row[0] for row in KEYFRAMES]
    poses = []
    for index in (1, 2):
        x, y, degrees = (np.interp(seconds, times, column)
                         for column in zip(*(row[index] for row in KEYFRAMES)))
        poses.append((x, y, math.radians(degrees)))
    return poses


def sensor_to_chassis(pose, lidar, opposing_pose, size):
    x, y, yaw = pose
    ox, oy, heading = opposing_pose
    dx = x + lidar.x * math.cos(yaw) - ox
    dy = y + lidar.x * math.sin(yaw) - oy
    co, si = math.cos(heading), math.sin(heading)
    local_x, local_y = co * dx + si * dy, -si * dx + co * dy
    return math.hypot(max(0, abs(local_x) - size[0] / 2),
                      max(0, abs(local_y) - size[1] / 2))


def preview_geometry(pose, opponent, scene, size, depth, blind, gap):
    x, y, yaw = pose
    co, si = math.cos(yaw), math.sin(yaw)
    sensor = np.array([x + scene.config.x * co, y + scene.config.x * si])
    # The upper row reaches the arena walls before the floor on most beams.
    columns = np.arange(1, 64, 3)
    directions = scene.rays[columns, :2] @ np.array([[co, si], [-si, co]])
    endpoints = sensor + directions * depth[columns, None] / 1000
    rays = [[round(float(x), 4), round(float(y), 4), bool(blind[col])]
            for col, (x, y) in zip(columns, endpoints)]
    return dict(bots=[list(pose), list(opponent)], chassis=list(size[:2]), sensor=sensor.tolist(),
                rays=rays, blind_count=int(blind.sum()), gap_mm=round(gap * 1000))


def write_arena_replay(path):
    arena = Arena(width=1.5, height=1.5, obstacles=[])
    lidar = Lidar(tilt_deg=-12)
    size = (arena.opponent_length, arena.opponent_width, arena.opponent_height)
    scene = RayCaster(replace(lidar, minimum=0), arena.boxes())
    background = RayCaster(lidar, arena.boxes())
    rng = np.random.default_rng(lidar.seed)
    bias = rng.normal(0, 7, 512)
    with_caption = {'replay_caption': 'Simulated LiDAR · 1.50 × 1.50 m arena'}
    recorder = Recorder(path, None, 'sensors', sensor_metadata=with_caption)
    try:
        recorder.emit('session', {'state': 'LIVE'}, now=recorder.origin)
        for frame_id in range(round(KEYFRAMES[-1][0] * lidar.hz) + 1):
            seconds = frame_id / lidar.hz
            now = recorder.origin + seconds
            pose, opponent = poses_at(seconds)
            frame = scene.scan(pose, now, seconds, opponent, size)
            depth = np.asarray(frame.values_mm)
            empty = np.asarray(background.scan(pose, now, seconds).values_mm)
            facing_bot = (depth > 0) & (depth < empty)
            blind = (depth > 0) & (depth < lidar.minimum * 1000)
            valid = (depth > 0) & ~blind & (rng.random(512) >= np.where(facing_bot, .025, .04))
            # Illustrative measurement noise and signal with weaker chassis returns.
            jitter = bias + rng.normal(0, 20, 512)
            measured = np.where(valid, np.clip(np.rint(depth + jitter), 100, 5000), 0)
            signal = np.where(facing_bot, 68, 180) / (1 + (depth / 900)**2)
            strength = np.where(valid, np.clip(np.rint(signal + rng.normal(0, 18, 512)), 0, 1024), 0)
            gap = sensor_to_chassis(pose, lidar, opponent, size)
            geometry = preview_geometry(pose, opponent, scene, size, depth, blind & facing_bot, gap)
            recorder.emit('session', {'metadata': {'arena_preview': geometry}}, now=now)
            for channel, samples in [('lidar', measured), ('intensity', strength)]:
                values = {'frame_id': frame_id, 'timestamp_ms': frame.timestamp_ms,
                          'values_mm': samples.astype(int).tolist()}
                recorder.emit('sensor', {'name': channel, 'values': values}, now=now)
    finally:
        recorder.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', help='New schema-3 JSONL file')
    write_arena_replay(parser.parse_args().output)
