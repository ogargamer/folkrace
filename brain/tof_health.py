"""
ToF health monitor: decides which physical ToF sensors are usable and how fast the car may go.

The 16 zones come from 4 physical sensors (4 zones each, same ids as the ESP32/bridge):
    id 2 -> zones 0..3   front-left   (front, critical)
    id 4 -> zones 8..11  front-right  (front, critical)
    id 1 -> zones 4..7   left side
    id 3 -> zones 12..15 right side
A range <= 0 means the bridge reports the sensor offline (a live sensor never reads below 30 mm).

Speed policy while sensors are missing:
    both front sensors offline -> 0
    one front sensor offline   -> cruise minimum
    any side sensor offline    -> 1.5 x cruise minimum
The lowest applicable limit wins.

Two guards keep a missing sensor from looking like open space:
  * Short hold: a side sensor that blinks out keeps its last reading for SIDE_HOLD_S. Front sensors never
    hold, because driving on old front distances is exactly what the failsafe exists to prevent.
  * Suspect side sensor: a firmware that reports "no target" as 3 m is indistinguishable from open space,
    so a side sensor that reads max range on all zones for SUSPECT_OPEN_S while the car is moving and the
    opposite wall is close is treated as offline until it sees something again.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

SENSOR_SLOTS: Dict[int, Tuple[int, ...]] = {
    2: (0, 1, 2, 3),
    1: (4, 5, 6, 7),
    4: (8, 9, 10, 11),
    3: (12, 13, 14, 15),
}
FRONT_IDS: Tuple[int, ...] = (2, 4)
SIDE_IDS: Tuple[int, ...] = (1, 3)
OPPOSITE_SIDE: Dict[int, int] = {1: 3, 3: 1}

SIDE_SPEED_MULT = 1.5        # side sensor offline: this x cruise minimum
SIDE_HOLD_S = 0.10           # a side sensor keeps its last reading this long after dropping out
SUSPECT_OPEN_S = 1.5         # all zones at max range this long (see conditions below) -> suspect
SUSPECT_MIN_SPEED_MPS = 0.8
SUSPECT_OPPOSITE_WALL_M = 0.8
SUSPECT_OPEN_RANGE_M = 2.39
SUSPECT_RELEASE_RANGE_M = 2.0
SUSPECT_RELEASE_FRAMES = 3


@dataclass
class ToFHealth:
    ranges: List[float]                       # 16 zones, 0.0 where the sensor is considered offline
    dead_ids: Tuple[int, ...] = ()            # offline sensors (reported offline, hold expired)
    suspect_ids: Tuple[int, ...] = ()         # side sensors treated as offline because they look blind
    speed_cap_mps: Optional[float] = None     # None = no limit
    reason: str = "OK"

    @property
    def offline_ids(self) -> Tuple[int, ...]:
        return tuple(sorted(set(self.dead_ids) | set(self.suspect_ids)))

    def to_dict(self) -> dict:
        return {
            "dead": list(self.dead_ids),
            "suspect": list(self.suspect_ids),
            "speed_cap_mps": None if self.speed_cap_mps is None else round(float(self.speed_cap_mps), 3),
            "reason": self.reason,
        }


@dataclass
class _SensorState:
    last_valid: Optional[List[float]] = None
    dead_age_s: float = 0.0
    open_run_s: float = 0.0
    suspect: bool = False
    release_frames: int = 0


class ToFHealthMonitor:
    def __init__(self, side_hold_s: float = SIDE_HOLD_S):
        self.side_hold_s = float(side_hold_s)
        self._state: Dict[int, _SensorState] = {sid: _SensorState() for sid in SENSOR_SLOTS}

    def reset(self) -> None:
        self._state = {sid: _SensorState() for sid in SENSOR_SLOTS}

    def update(self, ranges: Sequence[float], v_est: float, dt: float, v_cruise_min: float) -> ToFHealth:
        raw = [float(r) if (r is not None and r == r) else 0.0 for r in ranges[:16]]
        raw += [0.0] * (16 - len(raw))
        out = list(raw)
        dead: List[int] = []
        suspect: List[int] = []

        for sid, slots in SENSOR_SLOTS.items():
            st = self._state[sid]
            vals = [raw[i] for i in slots]
            if all(v <= 0.0 for v in vals):
                st.dead_age_s += dt
                st.open_run_s = 0.0
                st.suspect = False
                hold_s = self.side_hold_s if sid in SIDE_IDS else 0.0
                if st.last_valid is not None and st.dead_age_s < hold_s:
                    for i, v in zip(slots, st.last_valid):
                        out[i] = v
                else:
                    dead.append(sid)
                continue
            st.dead_age_s = 0.0
            st.last_valid = list(vals)

        for sid in SIDE_IDS:
            st = self._state[sid]
            if sid in dead:
                continue
            slots = SENSOR_SLOTS[sid]
            vals = [raw[i] for i in slots]
            opp = [raw[i] for i in SENSOR_SLOTS[OPPOSITE_SIDE[sid]] if raw[i] > 0.0]
            all_open = all(v >= SUSPECT_OPEN_RANGE_M for v in vals)
            if st.suspect:
                # Release only after it reports something real for a few frames in a row
                if min(vals) < SUSPECT_RELEASE_RANGE_M:
                    st.release_frames += 1
                    if st.release_frames >= SUSPECT_RELEASE_FRAMES:
                        st.suspect = False
                        st.open_run_s = 0.0
                else:
                    st.release_frames = 0
            else:
                walled_in = bool(opp) and min(opp) < SUSPECT_OPPOSITE_WALL_M
                if all_open and v_est >= SUSPECT_MIN_SPEED_MPS and walled_in:
                    st.open_run_s += dt
                    if st.open_run_s >= SUSPECT_OPEN_S:
                        st.suspect = True
                        st.release_frames = 0
                else:
                    st.open_run_s = 0.0
            if st.suspect:
                suspect.append(sid)
                for i in slots:
                    out[i] = 0.0

        offline = set(dead) | set(suspect)
        front_off = [sid for sid in FRONT_IDS if sid in offline]
        side_off = [sid for sid in SIDE_IDS if sid in offline]

        cap: Optional[float] = None
        reasons: List[str] = []
        if len(front_off) >= 2:
            cap = 0.0
            reasons.append("BOTH_FRONT_OFFLINE")
        elif len(front_off) == 1:
            cap = float(v_cruise_min)
            reasons.append(f"FRONT_{front_off[0]}_OFFLINE")
        if side_off:
            side_cap = SIDE_SPEED_MULT * float(v_cruise_min)
            cap = side_cap if cap is None else min(cap, side_cap)
            reasons.append("SIDE_" + "_".join(f"{s}{'S' if s in suspect else ''}" for s in side_off) + "_OFFLINE")

        return ToFHealth(
            ranges=out,
            dead_ids=tuple(sorted(dead)),
            suspect_ids=tuple(sorted(suspect)),
            speed_cap_mps=cap,
            reason="+".join(reasons) if reasons else "OK",
        )
