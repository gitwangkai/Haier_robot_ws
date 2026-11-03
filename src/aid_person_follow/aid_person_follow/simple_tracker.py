"""Dependency-free multi-object tracker (ByteTrack-style two-stage IoU).

The board image has no PyTorch/BoxMOT, so BoT-SORT cannot run on-board. This
tracker keeps only what the identity layer needs: short-term association that
yields stable track ids. It performs greedy IoU matching with constant-velocity
prediction, optionally assisted by ReID cosine similarity when boxes barely
overlap, plus a low-confidence recovery stage (the "BYTE" idea).

``update`` deliberately mirrors the BoxMOT return contract used elsewhere in
this package: an ``(N, 8)`` float32 array

    [x1, y1, x2, y2, track_id, score, class, feature_index]

where ``feature_index`` indexes the ``features`` array passed in for this frame.
That lets it drop into the existing ``infer``/``candidates_from`` code paths
unchanged.
"""
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np


def iou_matrix(boxes_a: np.ndarray, boxes_b: np.ndarray) -> np.ndarray:
    """Pairwise IoU between two ``(N, 4)`` xyxy arrays."""
    if len(boxes_a) == 0 or len(boxes_b) == 0:
        return np.zeros((len(boxes_a), len(boxes_b)), dtype=np.float32)
    a = boxes_a[:, None, :]
    b = boxes_b[None, :, :]
    lower = np.maximum(a[..., :2], b[..., :2])
    upper = np.minimum(a[..., 2:], b[..., 2:])
    inter = np.clip(upper - lower, 0.0, None).prod(-1)
    area_a = np.clip(a[..., 2:] - a[..., :2], 0.0, None).prod(-1)
    area_b = np.clip(b[..., 2:] - b[..., :2], 0.0, None).prod(-1)
    return (inter / np.maximum(area_a + area_b - inter, 1e-6)).astype(np.float32)


@dataclass
class _Track:
    track_id: int
    box: np.ndarray
    score: float
    cls: float
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2, dtype=np.float32))
    lost: int = 0
    hits: int = 1
    feature: Optional[np.ndarray] = None
    feature_index: Optional[int] = None

    def predict(self) -> np.ndarray:
        center = (self.box[:2] + self.box[2:]) / 2.0
        predicted_center = center + self.velocity
        half = (self.box[2:] - self.box[:2]) / 2.0
        return np.concatenate([predicted_center - half, predicted_center + half]).astype(np.float32)


class SimpleTracker:
    """Greedy two-stage IoU tracker with constant-velocity prediction."""

    def __init__(
        self,
        track_high_thresh: float = 0.50,
        track_low_thresh: float = 0.10,
        new_track_thresh: float = 0.60,
        match_iou: float = 0.30,
        match_iou_low: float = 0.20,
        max_lost: int = 30,
        max_tracks: int = 32,
        appearance_weight: float = 0.40,
        appearance_gate: float = 0.70,
        velocity_smoothing: float = 0.60,
    ):
        self.track_high_thresh = float(track_high_thresh)
        self.track_low_thresh = float(track_low_thresh)
        self.new_track_thresh = float(new_track_thresh)
        self.match_iou = float(match_iou)
        self.match_iou_low = float(match_iou_low)
        self.max_lost = int(max_lost)
        self.max_tracks = int(max_tracks)
        self.appearance_weight = float(appearance_weight)
        self.appearance_gate = float(appearance_gate)
        self.velocity_smoothing = float(velocity_smoothing)
        self.tracks: List[_Track] = []
        self._next_id = 1

    # -- association helpers -------------------------------------------------
    def _appearance_similarity(self, det_features: np.ndarray) -> Optional[np.ndarray]:
        if det_features.ndim != 2 or det_features.shape[1] == 0 or not self.tracks:
            return None
        width = det_features.shape[1]
        stored = np.zeros((len(self.tracks), width), dtype=np.float32)
        valid = np.zeros(len(self.tracks), dtype=bool)
        for index, track in enumerate(self.tracks):
            if track.feature is not None and track.feature.shape[0] == width:
                stored[index] = track.feature
                valid[index] = True
        stored /= np.maximum(np.linalg.norm(stored, axis=1, keepdims=True), 1e-12)
        det_norm = det_features / np.maximum(
            np.linalg.norm(det_features, axis=1, keepdims=True), 1e-12)
        similarity = stored @ det_norm.T
        similarity[~valid] = 0.0
        return similarity.astype(np.float32)

    def _associate(
        self,
        ious: np.ndarray,
        sims: Optional[np.ndarray],
        det_indices: np.ndarray,
        track_indices: np.ndarray,
        min_iou: float,
    ) -> List[tuple]:
        if len(det_indices) == 0 or len(track_indices) == 0:
            return []
        sub_iou = ious[np.ix_(track_indices, det_indices)]
        sub_sim = sims[np.ix_(track_indices, det_indices)] if sims is not None else None
        cost = sub_iou.copy()
        if sub_sim is not None:
            cost = cost + self.appearance_weight * np.clip(sub_sim, 0.0, 1.0)

        pairs: List[tuple] = []
        used_tracks, used_dets = set(), set()
        order = np.argsort(-cost, axis=None)
        for flat in order:
            t_local, d_local = divmod(int(flat), cost.shape[1])
            if t_local in used_tracks or d_local in used_dets:
                continue
            iou = float(sub_iou[t_local, d_local])
            similarity = float(sub_sim[t_local, d_local]) if sub_sim is not None else 0.0
            # Accept on geometry, or re-link a barely-overlapping box only when
            # the appearance is a confident match.
            if iou < min_iou and not (
                sub_sim is not None and iou >= 0.05 and similarity >= self.appearance_gate
            ):
                continue
            used_tracks.add(t_local)
            used_dets.add(d_local)
            pairs.append((int(det_indices[d_local]), int(track_indices[t_local])))
        return pairs

    def _update_track(self, track: _Track, det_index: int, dets: np.ndarray,
                      features: np.ndarray) -> None:
        box = dets[det_index, :4]
        old_center = (track.box[:2] + track.box[2:]) / 2.0
        new_center = (box[:2] + box[2:]) / 2.0
        velocity = new_center - old_center
        smoothing = self.velocity_smoothing
        track.velocity = (smoothing * velocity + (1.0 - smoothing) * track.velocity).astype(np.float32)
        track.box = box.astype(np.float32).copy()
        track.score = float(dets[det_index, 4])
        track.cls = float(dets[det_index, 5])
        track.lost = 0
        track.hits += 1
        track.feature_index = det_index
        if features.ndim == 2 and features.shape[0] > det_index and features.shape[1] > 0:
            track.feature = features[det_index].astype(np.float32).copy()

    # -- public API ----------------------------------------------------------
    def update(self, dets, frame=None, features=None) -> np.ndarray:
        dets = np.asarray(dets, dtype=np.float32).reshape(-1, 6)
        features = np.asarray(features, dtype=np.float32) if features is not None else np.zeros((0, 0), np.float32)
        if features.ndim != 2 or features.shape[0] != dets.shape[0]:
            features = np.zeros((dets.shape[0], 0), dtype=np.float32)

        for track in self.tracks:
            track.feature_index = None

        predicted = np.asarray([t.predict() for t in self.tracks], dtype=np.float32).reshape(-1, 4)
        ious = iou_matrix(predicted, dets[:, :4]) if len(self.tracks) and len(dets) else np.zeros(
            (len(self.tracks), len(dets)), dtype=np.float32)
        sims = self._appearance_similarity(features)

        scores = dets[:, 4] if len(dets) else np.zeros(0, dtype=np.float32)
        high = np.where(scores >= self.track_high_thresh)[0]
        low = np.where((scores >= self.track_low_thresh) & (scores < self.track_high_thresh))[0]

        all_track_indices = np.arange(len(self.tracks))
        matched: List[tuple] = self._associate(ious, sims, high, all_track_indices, self.match_iou)
        matched_dets = {det for det, _ in matched}
        matched_tracks = {track for _, track in matched}

        # Stage 2: recover still-active tracks with low-confidence detections.
        active_unmatched = np.asarray(
            [i for i in all_track_indices if i not in matched_tracks and self.tracks[i].lost == 0],
            dtype=np.int64)
        remaining_low = np.asarray([d for d in low if d not in matched_dets], dtype=np.int64)
        stage_two = self._associate(ious, sims, remaining_low, active_unmatched, self.match_iou_low)
        matched.extend(stage_two)
        matched_dets.update(det for det, _ in stage_two)
        matched_tracks.update(track for _, track in stage_two)

        for det_index, track_index in matched:
            self._update_track(self.tracks[track_index], det_index, dets, features)

        # Unmatched high-confidence detections start new tracks. They are marked
        # as updated so the aging pass below does not immediately age them out.
        updated = {id(track) for track in (self.tracks[i] for _, i in matched)}
        new_dets = [d for d in high if d not in matched_dets and scores[d] >= self.new_track_thresh]
        for det_index in new_dets:
            if len([t for t in self.tracks if t.lost == 0]) >= self.max_tracks:
                break
            track = _Track(
                track_id=self._next_id,
                box=dets[det_index, :4],
                score=float(scores[det_index]),
                cls=float(dets[det_index, 5]),
            )
            self.tracks.append(track)
            self._update_track(track, int(det_index), dets, features)
            updated.add(id(track))
            self._next_id += 1

        # Age tracks that were not matched and drop the stale ones.
        survivors = []
        for track in self.tracks:
            if id(track) not in updated:
                track.lost += 1
            if track.lost <= self.max_lost:
                survivors.append(track)
        self.tracks = survivors

        rows = []
        for track in self.tracks:
            if track.lost != 0 or track.feature_index is None:
                continue
            rows.append([*track.box, float(track.track_id), track.score, track.cls,
                         float(track.feature_index)])
        return np.asarray(rows, dtype=np.float32).reshape(-1, 8)
