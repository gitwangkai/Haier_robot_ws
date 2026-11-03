"""Conservative online memory for one selected person's ReID features."""
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class Candidate:
    track_id: int
    box: np.ndarray
    confidence: float
    feature: np.ndarray
    clean: bool = True


def normalize(feature):
    feature = np.asarray(feature, dtype=np.float32)
    return feature / max(float(np.linalg.norm(feature)), 1e-12)


def box_iou(a, b):
    lo = np.maximum(a[:2], b[:2])
    hi = np.minimum(a[2:], b[2:])
    inter = float(np.maximum(hi - lo, 0).prod())
    area_a = float(np.maximum(a[2:] - a[:2], 0).prod())
    area_b = float(np.maximum(b[2:] - b[:2], 0).prod())
    return inter / max(area_a + area_b - inter, 1e-6)


class TargetIdentity:
    def __init__(self, fps=30, reacquire_threshold=0.82, keep_threshold=0.45,
                 margin=0.08, confirm_frames=8, gallery_size=60):
        self.fps = fps
        self.reacquire_threshold = reacquire_threshold
        self.keep_threshold = keep_threshold
        self.margin = margin
        self.confirm_frames = confirm_frames
        self.gallery = deque(maxlen=gallery_size)
        self.anchors = []
        self.state = "WAITING"
        self.track_id = None
        self.last_box = None
        self.last_seen = None
        self.selected_frame = None
        self.last_memory_frame = -100000
        self.pending_id = None
        self.pending_count = 0
        self.stable_count = 0
        self.events = []

    def event(self, kind, frame, **extra):
        self.events.append(dict(event=kind, frame=int(frame),
                                time_s=round(frame / self.fps, 3), **extra))

    def reset(self):
        """Forget the enrolled person, keeping only the event history.

        Used when tracking is stopped: re-arming must enroll whoever is in front
        of the camera now, not re-acquire the person from before.
        """
        self.gallery.clear()
        self.anchors = []
        self.state = "WAITING"
        self.track_id = None
        self.last_box = None
        self.last_seen = None
        self.selected_frame = None
        self.pending_id = None
        self.pending_count = 0
        self.stable_count = 0

    def select(self, candidate, frame):
        self.gallery.clear()
        self.gallery.append(normalize(candidate.feature))
        self.anchors = [normalize(candidate.feature)]
        self.track_id = candidate.track_id
        self.last_box = candidate.box.copy()
        self.last_seen = frame
        self.selected_frame = frame
        self.last_memory_frame = frame
        self.state = "TRACKING"
        self.stable_count = 1
        self.pending_id, self.pending_count = None, 0
        self.event("selected", frame, track_id=self.track_id, person_id=1)

    def similarity(self, feature):
        if not self.gallery:
            return 0.0
        scores = np.asarray(self.gallery) @ normalize(feature)
        return float(np.sort(scores)[-min(3, len(scores)):].mean())

    def _remember(self, candidate, frame, similarity, separation):
        interval = max(1, round(self.fps / 3))
        if (not candidate.clean or candidate.confidence < 0.65
                or frame - self.last_memory_frame < interval
                or self.stable_count < self.confirm_frames
                or similarity < 0.60 or separation < self.margin):
            return
        feature = normalize(candidate.feature)
        if float(np.max(np.asarray(self.anchors) @ feature)) < 0.42:
            return
        if len(self.anchors) < 12 and frame - self.selected_frame < 3 * self.fps:
            self.anchors.append(feature)
        if len(self.gallery) == self.gallery.maxlen:
            del self.gallery[min(len(self.anchors), len(self.gallery) - 1)]
        self.gallery.append(feature)
        self.last_memory_frame = frame

    def update(self, candidates, frame):
        scores = {candidate.track_id: self.similarity(candidate.feature) for candidate in candidates}
        result = dict(state=self.state, target=None, candidate=None, scores=scores,
                      similarity=None, pending_frames=0)
        if self.track_id is None:
            return result

        current = next((candidate for candidate in candidates if candidate.track_id == self.track_id), None)
        if current is not None and self.state == "TRACKING":
            similarity = scores[current.track_id]
            competitors = [scores[candidate.track_id] for candidate in candidates
                           if candidate.track_id != current.track_id]
            separation = similarity - max(competitors, default=-1.0)
            motion_ok = self.last_box is None or box_iou(current.box, self.last_box) > 0.05
            ambiguous = competitors and separation < self.margin and not current.clean
            if similarity >= self.keep_threshold and motion_ok and not ambiguous:
                self.stable_count += 1
                self.last_box, self.last_seen = current.box.copy(), frame
                self._remember(current, frame, similarity, separation)
                result.update(state="TRACKING", target=current, similarity=similarity)
                return result

        if self.state == "TRACKING":
            self.event("lost", frame, track_id=self.track_id)
        self.stable_count = 0
        ranked = sorted((candidate for candidate in candidates if candidate.confidence >= 0.45),
                        key=lambda candidate: scores[candidate.track_id], reverse=True)
        best = ranked[0] if ranked else None
        best_score = scores[best.track_id] if best else 0.0
        second = scores[ranked[1].track_id] if len(ranked) > 1 else -1.0
        if (best is not None and best_score >= self.reacquire_threshold
                and best_score - second >= self.margin and best.clean):
            self.pending_count = self.pending_count + 1 if self.pending_id == best.track_id else 1
            self.pending_id = best.track_id
            self.state = "CONFIRMING"
            if self.pending_count >= self.confirm_frames:
                old_id = self.track_id
                gap_s = (frame - self.last_seen) / self.fps
                self.track_id = best.track_id
                self.last_box, self.last_seen = best.box.copy(), frame
                self.state = "TRACKING"
                self.stable_count = 1
                self.event("reacquired", frame, old_track_id=old_id,
                           track_id=self.track_id, person_id=1,
                           gap_s=round(gap_s, 3), similarity=round(best_score, 4))
                self.pending_id, self.pending_count = None, 0
                result.update(target=best)
            else:
                result.update(candidate=best)
        else:
            self.state = "LOST"
            self.pending_id, self.pending_count = None, 0
        result.update(state=self.state, similarity=best_score if best else None,
                      pending_frames=self.pending_count)
        return result
