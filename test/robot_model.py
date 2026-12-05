# SPDX-License-Identifier: Apache-2.0
"""Bit-exact reference model of tt_um_luisangelfierro_robot_rl_itap.

The chip contains a 4x4 grid world, a robot and a learning core. Every time the
step trigger fires, the core does one of two things:

* if the configuration (goal cell + map) changed, or right after reset, it
  forgets everything it learned and places the robot on a random free cell;
* otherwise it takes one decision: it looks one step ahead in the four
  directions (in a random order, so ties are broken at random), updates the
  value of the current cell with the best of them
  (Real-Time Dynamic Programming / value-based reinforcement learning) and
  moves, exploring a random direction 1 time in 8.

The same model also renders the VGA picture, so the preview images match the
hardware pixel for pixel.
"""

# Obstacle maps (bit i = cell i is a wall). Cell index = row * 4 + col.
MAPS = (
    0x0000,  # 0: empty field
    0x0660,  # 1: 2x2 block in the middle (cells 5, 6, 9, 10)
    0x0700,  # 2: wall with a door on the right (cells 8, 9, 10)
    0xE070,  # 3: zigzag / snake (cells 4, 5, 6, 13, 14, 15)
)
LFSR_SEED = 0xACE
GOAL_REWARD = 15
MAX_STEPS = 63

N, S, E, W = 0, 1, 2, 3
ACTION_NAMES = ("N", "S", "E", "W")


def lfsr_next(x):
    """12-bit Fibonacci LFSR, polynomial x^12 + x^11 + x^10 + x^4 + 1 (period 4095)."""
    fb = ((x >> 11) ^ (x >> 10) ^ (x >> 9) ^ (x >> 3)) & 1
    return ((x << 1) | fb) & 0xFFF


def gamma(v):
    """Discount factor 7/8 implemented with a shift: v - v/8."""
    return v - (v >> 3)


def walls_for(cfg):
    goal = cfg & 15
    return MAPS[(cfg >> 4) & 3] & ~(1 << goal) & 0xFFFF


def next_cell(s, a, walls):
    row, col = s >> 2, s & 3
    if a == N:
        ok, t = row != 0, (s - 4) & 15
    elif a == S:
        ok, t = row != 3, (s + 4) & 15
    elif a == E:
        ok, t = col != 3, (s + 1) & 15
    else:
        ok, t = col != 0, (s - 1) & 15
    return t if ok and not (walls >> t) & 1 else s


class RobotCore:
    def __init__(self):
        self.V = [0] * 16
        self.robot = 0
        self.cfg = 0
        self.need_respawn = True
        self.steps = 0
        self.last_len = 0
        self.lfsr = LFSR_SEED
        self.last_act = 0
        self.step_tgl = 0
        self.goal_tgl = 0
        self.explored = 0

    @property
    def goal(self):
        return self.cfg & 15

    @property
    def walls(self):
        return walls_for(self.cfg)

    def _respawn(self):
        walls, goal = self.walls, self.goal
        c = self.lfsr & 15
        while ((walls >> c) & 1) or c == goal:  # every map leaves at least 9 free cells
            c = (c + 1) & 15
        self.robot = c
        self.steps = 0
        self.lfsr = lfsr_next(self.lfsr)

    def trigger(self, ui_cfg):
        """One step trigger. Returns a dict for a decision, or None for a respawn."""
        ui_cfg &= 0x3F
        if self.need_respawn or ui_cfg != self.cfg:
            if ui_cfg != self.cfg:
                self.V = [0] * 16
                self.cfg = ui_cfg
            self.need_respawn = False
            self._respawn()
            return None

        walls, goal, s, lf = self.walls, self.goal, self.robot, self.lfsr
        nxt = [next_cell(s, a, walls) for a in range(4)]
        qs = [GOAL_REWARD if sp == goal else gamma(self.V[sp]) for sp in nxt]
        # The four directions are evaluated in a random order (i XOR lfsr[1:0]);
        # the first one evaluated wins ties.
        order = [i ^ (lf & 3) for i in range(4)]
        best_q, best_a = qs[order[0]], order[0]
        for a in order[1:]:
            if qs[a] > best_q:
                best_q, best_a = qs[a], a
        explore = ((lf >> 4) & 7) == 0
        act = (lf >> 7) & 3 if explore else best_a

        self.V[s] = best_q
        s_next = nxt[act]
        self.lfsr = lfsr_next(lf)
        self.last_act = act
        self.step_tgl ^= 1
        self.explored = int(explore)
        steps_new = self.steps + 1
        reached = s_next == goal
        timeout = (not reached) and steps_new == MAX_STEPS
        self.robot = s_next
        if reached:
            self.last_len = steps_new
            self.goal_tgl ^= 1
            self._respawn()
        elif timeout:
            self.last_len = MAX_STEPS
            self._respawn()
        else:
            self.steps = steps_new
        return {"act": act, "explore": int(explore), "reached": reached, "timeout": timeout,
                "goal_tgl": self.goal_tgl, "step_tgl": self.step_tgl, "robot": self.robot}


# ----------------------------------------------------------------------------
# VGA renderer (640x480, RGB 2-2-2), identical to the Verilog renderer.
# ----------------------------------------------------------------------------
BOARD_X0, BOARD_Y0, CELL = 192, 96, 64


def heat_color(v):
    if v == 0:
        return (0, 0, 1)
    if v < 4:
        return (0, 1, 1)
    if v < 8:
        return (0, 1, 2)
    if v < 12:
        return (0, 2, 3)
    return (1, 3, 3)


def pixel(core, h, v):
    """RGB (2 bits per channel) of pixel (h, v) for the current core state.

    Board: 4x4 cells of 64x64 pixels at (192, 96). Status bar: v in [384, 400).
    Written with the same bit slices as the Verilog renderer.
    """
    if h >= 640 or v >= 480:
        return (0, 0, 0)
    dh, dv = (h - 192) & 0x3FF, (v - 96) & 0x3FF
    lx, ly = dh & 63, dv & 63
    cell = ((dv >> 6) & 3) * 4 + ((dh >> 6) & 3)
    if (dh >> 8) == 0 and (dv >> 8) == 0:
        if lx < 2 or ly < 2 or ((dh >> 1) & 0x7F) == 0x7F or ((dv >> 1) & 0x7F) == 0x7F:
            return (1, 1, 1)
        if cell == core.robot and 20 <= lx < 44 and 20 <= ly < 44:
            return (3, 0, 3) if core.explored else (3, 3, 3)
        if cell == core.goal:
            inner = 18 <= lx < 46 and 18 <= ly < 46
            if 10 <= lx < 54 and 10 <= ly < 54 and not inner:
                return (3, 3, 0)
            return (0, 3, 0)
        if (core.walls >> cell) & 1:
            return (2, 1, 0)
        return heat_color(core.V[cell])
    if (dv >> 4) == 18 and (dh >> 8) == 0:
        return (3, 1, 0) if (dh & 255) < (core.last_len << 2) else (1, 1, 1)
    return (0, 0, 0)


def render(core):
    """Whole frame as a numpy array (480, 640, 3) of 2-bit values (fast, vectorised)."""
    import numpy as np

    hh, vv = np.meshgrid(np.arange(640), np.arange(480))
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    dh, dv = (hh - 192) & 0x3FF, (vv - 96) & 0x3FF
    lx, ly = dh & 63, dv & 63
    cell = ((dv >> 6) & 3) * 4 + ((dh >> 6) & 3)
    board = ((dh >> 8) == 0) & ((dv >> 8) == 0)

    vals = np.array(core.V)[cell]
    heat = np.select([vals == 0, vals < 4, vals < 8, vals < 12], [0, 1, 2, 3], 4)
    palette = np.array([heat_color(x) for x in (0, 1, 4, 8, 12)], dtype=np.uint8)
    layer = palette[heat]
    wallbits = np.array([(core.walls >> c) & 1 for c in range(16)], dtype=bool)[cell]
    layer[wallbits] = (2, 1, 0)
    is_goal = cell == core.goal
    inner = (lx >= 18) & (lx < 46) & (ly >= 18) & (ly < 46)
    ring = is_goal & (lx >= 10) & (lx < 54) & (ly >= 10) & (ly < 54) & ~inner
    layer[is_goal] = (0, 3, 0)
    layer[ring] = (3, 3, 0)
    rob = (cell == core.robot) & (lx >= 20) & (lx < 44) & (ly >= 20) & (ly < 44)
    layer[rob] = (3, 0, 3) if core.explored else (3, 3, 3)
    grid = (lx < 2) | (ly < 2) | (((dh >> 1) & 0x7F) == 0x7F) | (((dv >> 1) & 0x7F) == 0x7F)
    layer[grid] = (1, 1, 1)
    img[board] = layer[board]

    bar = ((dv >> 4) == 18) & ((dh >> 8) == 0)
    filled = bar & ((dh & 255) < (core.last_len << 2))
    img[bar] = (1, 1, 1)
    img[filled] = (3, 1, 0)
    return img
