"""One stationary RGB-D window for both planning and execution."""

import hashlib
from collections import Counter
from contextlib import closing, contextmanager
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from scripts.tools.jasmine_edge_kit.runtime import run_vision

from . import inference
from .surface import Surface, guide, locate

WINDOW = 6
MIN_OBSERVATIONS = 3


def check_worker(info):
    def sha(module):
        return hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()

    if (
        info.get('model_version') != run_vision.MODEL_VERSION
        or not info.get('cuda_bytes')
        or not info.get('gpu')
        or info.get('worker_sha256') != sha(inference)
        or info.get('runtime_sha256') != sha(run_vision)
        or info.get('report_confidence') != 0.25
    ):
        raise ValueError('需要本项目同版本 GPU 茉莉花服务')


@contextmanager
def memory_worker():
    with TemporaryDirectory(prefix='jasmine-', dir='/dev/shm') as tmp:
        channel = Path(tmp)
        with inference.worker_session(channel):
            yield channel


class Unconfirmed(ValueError):
    """No unambiguous visual measurement in this exposure window."""


@dataclass
class Bud:
    view: Surface
    pixel: np.ndarray
    exposures: tuple = ()
    box: tuple = ()
    confidence: float = 0.0
    support: int = 0


def separate(a, b):
    """Count simultaneous views with two well-separated detections."""
    other = {p.view.serial: p for p in b}
    votes = 0
    for p in a:
        q = other.get(p.view.serial)
        if q is None or not p.box or not q.box:
            continue
        left, right = np.array(p.box), np.array(q.box)
        size = (left[2:] - left[:2] + right[2:] - right[:2]) / 2
        delta = (left[:2] + left[2:] - right[:2] - right[2:]) / 2
        if (
            np.all(size > 0)
            and np.linalg.norm(delta / size) >= 0.65
            and run_vision.ious(p.box, [q.box])[0] <= 0.15
            and np.linalg.norm(p.view.surface - q.view.surface) >= 0.004
        ):
            votes += 1
    return votes


def fuse_surfaces(frames, rejected=None, decisions=None):
    """Keep an actual depth sample near the median of each unique track."""
    if rejected is None:
        rejected = Counter()
    groups = {}
    for frame in frames:
        for bud in frame:
            groups.setdefault(bud.view.track, []).append(bud)
    stable = []
    for track, group in groups.items():
        serials = tuple(b.view.serial for b in group)
        if track is None or len(group) < MIN_OBSERVATIONS:
            rejected['insufficient_frames'] += 1
            continue
        if len(set(serials)) != len(group):
            rejected['duplicate_exposure'] += 1
            continue
        points = np.array([b.view.surface for b in group])
        if not np.isfinite(points).all():
            rejected['invalid_position'] += 1
            continue
        distance = np.linalg.norm(points - np.median(points, axis=0), axis=1)
        best = group[int(distance.argmin())]
        if np.max(np.linalg.norm(points - best.view.surface, axis=1)) > 0.002:
            rejected['unstable_position'] += 1
            continue
        stable.append(
            Bud(
                best.view,
                best.pixel,
                serials,
                best.box,
                float(np.median([b.confidence for b in group])),
                int(np.median([b.support for b in group])),
            )
        )
    # Greedy suppression compares only retained tracks, never a transitive cluster.
    stable.sort(key=lambda b: (-len(b.exposures), -b.confidence, -b.support, b.view.track))
    unique = []
    for b in stable:
        for o in unique:
            distance = np.linalg.norm(o.view.surface - b.view.surface)
            if distance > 0.012:
                continue
            votes = separate(groups[o.view.track], groups[b.view.track])
            distinct = distance >= 0.004 and votes >= MIN_OBSERVATIONS
            if decisions is not None:
                decisions.append(
                    dict(
                        reference=o.view.track,
                        candidate=b.view.track,
                        distance_mm=float(distance * 1000),
                        separate_frames=votes,
                        distinct=bool(distinct),
                    )
                )
            if not distinct:
                rejected['duplicate_position'] += 1
                break
        else:
            unique.append(b)
    return sorted(unique, key=lambda b: tuple(b.pixel))


def surface_buds(rows, serial, frame):
    return [
        Bud(
            Surface(serial, np.asarray(r[frame]), r['track']),
            np.asarray(r['pixel']),
            box=tuple(r['box']),
            confidence=r['confidence'],
            support=r['support'],
        )
        for r in rows
        if not r['reason'] and r['track'] is not None
    ]


def capture(source, log, name):
    frames = []
    last_stamp = None
    display = getattr(source, 'display_result', None)
    rejected = Counter()
    source.reset()
    with closing(inference.Client(source.channel)) as detector:
        check_worker(detector.info)
        for i in range(WINDOW):
            image, depth, meta, pose = source.frame()
            if last_stamp is not None and not 0 < meta.exposure_s - last_stamp <= 0.18:
                raise Unconfirmed('彩深曝光乱序或间隔过长，重新采集完整窗口')
            last_stamp = meta.exposure_s
            response = detector.predict(image, meta.serial)
            samples = locate(depth, source.optics, response, pose)
            rows = surface_buds(samples, meta.serial, 'base_m')
            frames.append(rows)
            reasons = Counter(r['reason'] for r in samples if r['reason'])
            if not samples:
                reasons['no_mature_detection'] += 1
            rejected.update(reasons)
            why = f'RGB-D {i+1}/{WINDOW}  tracked: {len(rows)}  ' + ' '.join(reasons)
            if display:
                response['guide'] = guide(source.optics)
                response['surfaces'] = samples
                display(image, response, [], why, name, meta.serial)
            if not getattr(source, 'searching', False):
                log.event(
                    'exposure',
                    stage=name,
                    serial=meta.serial,
                    stamp=meta.exposure_s,
                    detections=len(response['detections']),
                    valid=len(rows),
                    reason=why,
                )
    fusion = Counter()
    decisions = []
    buds = fuse_surfaces(frames, fusion, decisions)
    log.write(
        'surfaces.json',
        dict(
            stage=name,
            serial=meta.serial,
            rows=samples,
            valid_per_frame=[len(f) for f in frames],
            rejected=dict(rejected),
            fusion_rejected=dict(fusion),
            close_pairs=decisions,
            stable=len(buds),
        ),
    )
    log.write(
        name + '.json',
        [
            dict(
                pixel=b.pixel.tolist(),
                surface=b.view.surface.tolist(),
                track=b.view.track,
                exposures=list(b.exposures),
                box=list(b.box),
                confidence=b.confidence,
                support=b.support,
                axis=None,
                apex=None,
            )
            for b in buds
        ],
    )
    status = 'Fused surface targets' if buds else 'Waiting: ' + ' '.join(fusion or rejected)
    if display:
        display(image, response, [b.pixel for b in buds], status, name, meta.serial, True)
    if not buds:
        raise Unconfirmed(f'六帧无稳定目标，测深与检测拒绝 {dict(rejected)}，融合拒绝 {dict(fusion)}')
    print('有效目标', len(buds), flush=True)
    return buds
