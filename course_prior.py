"""
course_prior.py  (v26)

Known VQ2 Arsenal track geometry -> feed-forward movement.

Inspiration: an RL pilot found on GitHub flies this course with a gate map
and starts every turn/climb from the MAP, not from vision. We keep our whole
stack; we just stop flying blind between gates. Track coordinates are
factual competition data (measurable in training flights); table transcribed
from the community map of Arsenal track 01 (NED, converted cm->m).

Everything here is a PRIOR, used only for anticipation (post-pass pre-turn,
pre-climb, entry-speed severity). Vision remains the authority the moment a
gate is in frame -- if the map is somewhat off, the visual loops correct it
exactly as before.
"""
import numpy as np

# gate_idx: (north_m, east_m, down_m)   [NED, down negative = higher]
GATES_NED = np.array([
    [ 97.99, -10.06, -1.10],
    [ 82.31, -18.92, -3.56],
    [ 74.11, -21.62, -2.86],
    [ 65.08, -13.46, -1.70],
    [ 50.40,   3.30, -1.00],
    [ 30.60,  11.80, -1.00],
    [ 15.70,  11.80, -6.10],
    [  5.30,   1.80, -6.50],
    [  1.80,  -9.40, -5.70],
    [ -5.40, -20.00, -5.20],
    [-15.28, -19.10, -4.60],
    [-30.40, -13.80, -1.10],
    [-43.60,  -0.70, -3.20],
    [-52.40,   9.10, -3.70],
    [-62.50,   3.30, -3.70],
    [-72.63,  -6.39, -1.64],
    [-93.20,  -7.80, -1.10],
], dtype=float)

N_GATES = len(GATES_NED)


def _heading(v):
    return float(np.arctan2(v[1], v[0]))          # NED: atan2(E, N)


def _wrap(a):
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def leg_change(new_active_idx: int):
    """Called at the moment active_gate_index becomes `new_active_idx`
    (i.e. we just crossed gate new_active_idx-1).

    Returns (turn_rad, climb_m, leg_len_m) for the upcoming leg:
      turn_rad : signed heading change from the leg just flown to the next
                 leg. Positive = turn RIGHT (clockwise, NED).
      climb_m  : altitude gain needed to the next gate (up positive).
      leg_len_m: straight-line length of the upcoming leg.
    Zeros if out of range (finish).
    """
    i = new_active_idx
    if i <= 0 or i >= N_GATES:
        return 0.0, 0.0, 0.0
    if i >= 2:
        prev_leg = GATES_NED[i - 1] - GATES_NED[i - 2]
    else:
        # incoming to gate 0 is the launch leg: straight at the start gate,
        # which faces yaw 180 deg (map) => approach heading is due -North.
        prev_leg = np.array([-1.0, 0.0, 0.0])
    next_leg = GATES_NED[i] - GATES_NED[i - 1]
    turn = _wrap(_heading(next_leg) - _heading(prev_leg))
    climb = float(-(GATES_NED[i][2] - GATES_NED[i - 1][2]))   # down neg = up
    leg_len = float(np.linalg.norm(next_leg))
    return turn, climb, leg_len


def upcoming_turn_severity(active_idx: int, full_turn_rad: float = 1.2):
    """Severity in [0,1] of the turn required AFTER crossing the currently
    active gate -- for entry-speed planning while approaching it."""
    i = active_idx + 1
    if i <= 0 or i >= N_GATES:
        return 0.0
    turn, _, _ = leg_change(i)
    return float(np.clip(abs(turn) / full_turn_rad, 0.0, 1.0))
