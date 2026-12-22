"""Per-pick state machine. Positive results require a completed test lift."""

from collections import deque
from dataclasses import dataclass
import math

from .vision import Observation


@dataclass(frozen=True)
class TrackingConfig:
    confirm_frames: int = 5
    loss_frames: int = 3
    max_depth_change_m: float = 0.025

    def __post_init__(self):
        if min(self.confirm_frames, self.loss_frames) < 1:
            raise ValueError('Frame counts must be positive')
        if not math.isfinite(self.max_depth_change_m) or self.max_depth_change_m <= 0:
            raise ValueError('max_depth_change_m must be positive')


@dataclass(frozen=True)
class Decision:
    status: str
    reason: str


class GraspTracker:
    def __init__(self, cfg=TrackingConfig()):
        self.cfg = cfg
        self.history = deque(maxlen=cfg.confirm_frames)
        self.reset()

    def reset(self):
        self.interrupt()
        self.held = None
        self.dropped = False

    def interrupt(self):
        """Discard partial counts without undoing a latched drop or changing picks."""
        self.history.clear()
        self.far_count = 0

    def update(self, obs: Observation, lifted: bool) -> Decision:
        if not lifted:
            self.reset()
            return Decision('UNKNOWN', 'waiting_for_lift')
        if self.dropped:
            return Decision('DROPPED', 'reset_required')
        if obs.evidence != 'NEAR':
            self.history.clear()
        if obs.evidence == 'FAR':
            self.far_count += 1
            if self.far_count < self.cfg.loss_frames:
                return Decision('UNKNOWN', 'checking_loss')
            if self.held is not None:
                self.dropped = True
                return Decision('DROPPED', 'object_lost')
            return Decision('NOT_GRASPED', 'far')
        self.far_count = 0
        if obs.evidence != 'NEAR':
            return Decision('UNKNOWN', obs.reason)
        if self.held is not None:
            drift = abs(obs.distance_m - self.held.distance_m)
            if obs.color != self.held.color or drift > self.cfg.max_depth_change_m:
                self.history.clear()
                return Decision('UNKNOWN', 'object_changed')
        if self.history and obs.color != self.history[-1].color:
            self.history.clear()
        self.history.append(obs)
        if len(self.history) < self.cfg.confirm_frames:
            return Decision('UNKNOWN', 'confirming')
        depths = [frame.distance_m for frame in self.history]
        if max(depths) - min(depths) > self.cfg.max_depth_change_m:
            return Decision('UNKNOWN', 'depth_changing')
        if self.held is None:
            self.held = obs
        return Decision('GRASPED', 'stable')
