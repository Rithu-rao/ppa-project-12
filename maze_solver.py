#!/usr/bin/env python3
"""Flood Fill maze solver, live pygame map and built-in simulator (laptop side).

Install:      py -m pip install pyserial pygame
Find port:    py maze_solver.py --list-ports
Simulator:    py maze_solver.py --simulate
Real robot:   py maze_solver.py --port COM6
Extras:       --return-to-start  --speed-run  --no-gui  --swap-lr
              --grid-width 5 --grid-height 5 --goal-x 4 --goal-y 4

Coordinates: x grows east, y grows north. Start (0,0) facing north.
Directions: N=0 E=1 S=2 W=3.

Safety/robustness features
  * Every command is tied to a reply; a lost reply NEVER causes a re-sent move.
  * Walls the robot physically bumped into are locked; noisy scans cannot undo them.
  * A wall must be contradicted twice in a row before the map flips it.
  * If the goal looks unreachable the map is relaxed and the robot re-explores.
  * ESC / closing the window / Ctrl+C sends STOP to the robot.
  * Everything is logged to maze_run.log.
"""

from __future__ import annotations

import argparse
import copy
import logging
import math
import random
import sys
import textwrap
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Sequence, Set, Tuple

try:
    import serial  # pyserial (only needed for the real robot)
except ImportError:
    serial = None

log = logging.getLogger("maze")

# ============================================================
# CONSTANTS
# ============================================================
UNKNOWN, OPEN, WALL = -1, 0, 1
NO_ECHO_CM = 400.0
NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
DIRECTIONS: Tuple[Tuple[int, int], ...] = ((0, 1), (1, 0), (0, -1), (-1, 0))
DIRECTION_NAMES = ("N", "E", "S", "W")
RELATIVE_COMMANDS = {0: "F", 1: "R", 2: "B", 3: "L"}

Cell = Tuple[int, int]
EdgeKey = Tuple[int, int, int]


class RobotError(RuntimeError):
    """Anything that makes continuing unsafe."""


class RobotStopped(RobotError):
    """The robot confirmed it was stopped by a STOP command."""


@dataclass
class Config:
    width: int = 5
    height: int = 5
    cell_cm: float = 30.0
    start: Cell = (0, 0)
    goal: Cell = (4, 4)
    start_heading: int = NORTH
    wall_threshold_cm: float = 23.0
    open_threshold_cm: float = 28.0
    flip_confirmations: int = 2
    swap_lr: bool = False
    serial_port: str = "COM6"
    baud_rate: int = 115200
    serial_timeout_s: float = 0.2
    scan_timeout_s: float = 4.0
    scan_retries: int = 3
    move_timeout_s: float = 12.0
    ready_timeout_s: float = 12.0
    max_commands: int = 600
    simulation: bool = False
    sim_noise: float = 0.0
    sim_seed: Optional[int] = None
    sim_delay_s: float = 0.15
    return_to_start: bool = False
    speed_run: bool = False
    gui: bool = True
    auto_close_s: Optional[float] = None

    def validate(self) -> None:
        if self.width < 2 or self.height < 2:
            raise ValueError("Grid width and height must both be at least 2.")
        for name, (x, y) in (("start", self.start), ("goal", self.goal)):
            if not (0 <= x < self.width and 0 <= y < self.height):
                raise ValueError(f"{name} {(x, y)} is outside the grid.")
        if self.start == self.goal:
            raise ValueError("Start and goal must be different cells.")
        if not (0 < self.wall_threshold_cm < self.open_threshold_cm):
            raise ValueError("wall threshold must be smaller than open threshold.")


# ============================================================
# STATE SHARED WITH THE VISUALIZER
# ============================================================
class SharedState:
    def __init__(self, config: Config) -> None:
        w, h = config.width, config.height
        self._lock = threading.Lock()
        self._data: Dict[str, object] = {
            "width": w, "height": h, "cell_cm": config.cell_cm,
            "walls": [[[UNKNOWN] * 4 for _ in range(w)] for _ in range(h)],
            "distances": [[999] * w for _ in range(h)],
            "visits": [[0] * w for _ in range(h)],
            "position": config.start, "heading": config.start_heading,
            "goal": config.goal, "scan": (NO_ECHO_CM,) * 3,
            "status": "Starting", "phase": "init", "commands": 0,
            "inconsistencies": 0, "trail": [config.start],
            "finished": False, "error": "", "started": time.monotonic(),
        }

    def update(self, **values: object) -> None:
        with self._lock:
            self._data.update(values)

    def snapshot(self) -> Dict[str, object]:
        with self._lock:
            return copy.deepcopy(self._data)


# ============================================================
# MAZE MAP + FLOOD FILL
# ============================================================
class MazeMap:
    def __init__(self, config: Config) -> None:
        self.width, self.height = config.width, config.height
        self.goal = config.goal
        self.wall_cm = config.wall_threshold_cm
        self.open_cm = config.open_threshold_cm
        self.flip_confirmations = config.flip_confirmations

        self.walls: List[List[List[int]]] = [
            [[UNKNOWN] * 4 for _ in range(self.width)] for _ in range(self.height)]
        self.visits = [[0] * self.width for _ in range(self.height)]
        self.distances = [[999] * self.width for _ in range(self.height)]

        self.locked: Set[EdgeKey] = set()           # edges confirmed by the robot's body
        self.blocked_counts: Dict[EdgeKey, int] = {}
        self.contradictions: Dict[EdgeKey, int] = {}
        self.recovery_stage = 0
        self.inconsistencies = 0

        for y in range(self.height):
            for x in range(self.width):
                for d, (dx, dy) in enumerate(DIRECTIONS):
                    if not self.in_bounds(x + dx, y + dy):
                        self.walls[y][x][d] = WALL
        self.flood_fill()

    # ---- basic helpers ----
    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height

    def get_edge(self, x: int, y: int, d: int) -> int:
        return self.walls[y][x][d]

    @staticmethod
    def edge_key(x: int, y: int, d: int) -> EdgeKey:
        dx, dy = DIRECTIONS[d]
        return min((x, y, d), (x + dx, y + dy, (d + 2) % 4))

    def set_edge(self, x: int, y: int, d: int, value: int) -> bool:
        """Set an edge on BOTH neighbouring cells. True if a new wall was added."""
        dx, dy = DIRECTIONS[d]
        nx, ny = x + dx, y + dy
        if not self.in_bounds(nx, ny):
            value = WALL
        old = self.walls[y][x][d]
        self.walls[y][x][d] = value
        if self.in_bounds(nx, ny):
            self.walls[ny][nx][(d + 2) % 4] = value
        if old != value:
            self.flood_fill()
        return value == WALL and old != WALL

    # ---- evidence handling ----
    def classify(self, distance_cm: float) -> Optional[int]:
        if not math.isfinite(distance_cm) or distance_cm <= 0:
            return None
        if distance_cm <= self.wall_cm:
            return WALL
        if distance_cm >= self.open_cm:
            return OPEN
        return None                      # ambiguous band: ignore

    def observe_edge(self, x: int, y: int, d: int, observed: int) -> bool:
        dx, dy = DIRECTIONS[d]
        if not self.in_bounds(x + dx, y + dy):
            return False
        key = self.edge_key(x, y, d)
        if key in self.locked:
            return False
        current = self.get_edge(x, y, d)
        if current == observed:
            self.contradictions.pop(key, None)
            return False
        if current == UNKNOWN:
            return self.set_edge(x, y, d, observed)
        # the scan disagrees with what we believed: demand repeated evidence
        count = self.contradictions.get(key, 0) + 1
        self.inconsistencies += 1
        if count >= self.flip_confirmations:
            self.contradictions.pop(key, None)
            return self.set_edge(x, y, d, observed)
        self.contradictions[key] = count
        return False

    def integrate_scan(self, x: int, y: int, heading: int,
                       left: float, front: float, right: float) -> int:
        new_walls = 0
        for d, dist in (((heading - 1) % 4, left), (heading, front), ((heading + 1) % 4, right)):
            state = self.classify(dist)
            if state is not None and self.observe_edge(x, y, d, state):
                new_walls += 1
        return new_walls

    def mark_blocked(self, x: int, y: int, d: int) -> None:
        """The robot physically could not pass: that is the strongest evidence."""
        key = self.edge_key(x, y, d)
        self.blocked_counts[key] = self.blocked_counts.get(key, 0) + 1
        self.locked.add(key)
        self.contradictions.pop(key, None)
        self.set_edge(x, y, d, WALL)

    def mark_traversed(self, x: int, y: int, d: int) -> None:
        key = self.edge_key(x, y, d)
        self.locked.add(key)
        self.contradictions.pop(key, None)
        self.set_edge(x, y, d, OPEN)

    def _interior_edges(self) -> List[EdgeKey]:
        keys = set()
        for y in range(self.height):
            for x in range(self.width):
                for d, (dx, dy) in enumerate(DIRECTIONS):
                    if self.in_bounds(x + dx, y + dy):
                        keys.add(self.edge_key(x, y, d))
        return sorted(keys)

    def recover_from_no_route(self) -> str:
        """Loosen the map when the goal looks unreachable. '' = nothing left to try."""
        if self.recovery_stage == 0:
            self.recovery_stage = 1
            released = 0
            for key, count in list(self.blocked_counts.items()):
                if count == 1 and key in self.locked:
                    self.locked.discard(key)
                    self.set_edge(key[0], key[1], key[2], UNKNOWN)
                    released += 1
            if released:
                return f"released {released} wall(s) that were blocked only once"
        if self.recovery_stage <= 1:
            self.recovery_stage = 2
            relaxed = 0
            for key in self._interior_edges():
                if key not in self.locked and self.get_edge(*key) == WALL:
                    self.set_edge(key[0], key[1], key[2], UNKNOWN)
                    relaxed += 1
            if relaxed:
                return f"relaxed {relaxed} scanned wall(s) back to unknown"
        if self.recovery_stage <= 2:                       # last resort: forget every lock
            self.recovery_stage = 3
            freed = 0
            for key in list(self.locked):
                if self.get_edge(*key) == WALL:
                    self.set_edge(key[0], key[1], key[2], UNKNOWN)
                    freed += 1
            self.locked.clear()
            self.blocked_counts.clear()
            if freed:
                return f"forgot {freed} blocked wall(s) as a last resort"
        return ""

    # ---- Flood Fill ----
    def flood_fill(self, known_open_only: bool = False) -> List[List[int]]:
        dist = [[999] * self.width for _ in range(self.height)]
        gx, gy = self.goal
        dist[gy][gx] = 0
        queue = deque([(gx, gy)])
        while queue:
            x, y = queue.popleft()
            for d, (dx, dy) in enumerate(DIRECTIONS):
                edge = self.walls[y][x][d]
                if edge == WALL or (known_open_only and edge != OPEN):
                    continue
                nx, ny = x + dx, y + dy
                if self.in_bounds(nx, ny) and dist[ny][nx] == 999:
                    dist[ny][nx] = dist[y][x] + 1
                    queue.append((nx, ny))
        if not known_open_only:
            self.distances = dist
        return dist

    def choose_next_direction(self, x: int, y: int, heading: int) -> Optional[int]:
        dist = self.flood_fill()
        options = []
        for d, (dx, dy) in enumerate(DIRECTIONS):
            edge = self.get_edge(x, y, d)
            if edge == WALL:
                continue
            nx, ny = x + dx, y + dy
            if not self.in_bounds(nx, ny) or dist[ny][nx] == 999:
                continue
            turn_pref = {0: 0, 1: 1, 3: 2, 2: 3}[(d - heading) % 4]
            options.append(((dist[ny][nx], self.visits[ny][nx],
                             0 if edge == OPEN else 1, turn_pref), d))
        if not options:
            return None
        options.sort(key=lambda item: item[0])
        return options[0][1]

    def shortest_known_path(self, start: Cell, goal: Cell) -> Optional[List[Cell]]:
        if start == goal:
            return [start]
        prev: Dict[Cell, Optional[Cell]] = {start: None}
        queue = deque([start])
        while queue:
            x, y = queue.popleft()
            if (x, y) == goal:
                break
            for d, (dx, dy) in enumerate(DIRECTIONS):
                nxt = (x + dx, y + dy)
                if (self.get_edge(x, y, d) == OPEN and self.in_bounds(*nxt)
                        and nxt not in prev):
                    prev[nxt] = (x, y)
                    queue.append(nxt)
        if goal not in prev:
            return None
        path: List[Cell] = []
        cur: Optional[Cell] = goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        return path[::-1]

    @staticmethod
    def direction_between(a: Cell, b: Cell) -> int:
        return DIRECTIONS.index((b[0] - a[0], b[1] - a[1]))

    def export(self) -> Dict[str, object]:
        return {"walls": copy.deepcopy(self.walls),
                "distances": copy.deepcopy(self.distances),
                "visits": copy.deepcopy(self.visits)}


# ============================================================
# SIMULATOR (behaves like the firmware, including its rules)
# ============================================================
class SimulatedWorld:
    DEFAULT_WALLS: Sequence[Tuple[int, int, int]] = (
        (0, 0, EAST), (1, 0, NORTH), (2, 0, NORTH), (2, 1, EAST), (3, 1, NORTH),
        (0, 2, EAST), (1, 2, NORTH), (2, 2, EAST), (3, 2, NORTH), (1, 3, EAST),
        (2, 3, NORTH), (3, 3, EAST), (1, 1, EAST), (0, 3, NORTH), (3, 0, NORTH),
    )

    def __init__(self, config: Config) -> None:
        self.w, self.h = config.width, config.height
        self.position = config.start
        self.heading = config.start_heading
        self.noise = config.sim_noise
        self.rng = random.Random(config.sim_seed)
        self.edges: Set[EdgeKey] = set()
        for y in range(self.h):
            for x in range(self.w):
                for d, (dx, dy) in enumerate(DIRECTIONS):
                    if not (0 <= x + dx < self.w and 0 <= y + dy < self.h):
                        self._add(x, y, d)
        if (self.w, self.h) == (5, 5):
            walls = self.DEFAULT_WALLS
        else:
            walls = [(self.w // 2, y, EAST) for y in range(1, self.h - 1, 2)]
        for x, y, d in walls:
            self._add(x, y, d)

    def _add(self, x: int, y: int, d: int) -> None:
        self.edges.add(MazeMap.edge_key(x, y, d))

    def is_wall(self, cell: Cell, d: int) -> bool:
        return MazeMap.edge_key(cell[0], cell[1], d) in self.edges

    def reading(self, d: int) -> float:
        value = 15.0 if self.is_wall(self.position, d) else 60.0
        if self.noise > 0:
            value += self.rng.gauss(0, 1.0 * self.noise)
            roll = self.rng.random()
            if roll < 0.02 * self.noise:
                return NO_ECHO_CM if value < 30 else 12.0   # false open / false wall
        return max(2.0, value)

    def scan(self) -> Tuple[float, float, float]:
        return (self.reading((self.heading - 1) % 4), self.reading(self.heading),
                self.reading((self.heading + 1) % 4))

    def move(self, command: str) -> Tuple[str, float]:
        turn = {"F": 0, "R": 1, "B": 2, "L": 3}[command]
        self.heading = (self.heading + turn) % 4
        dx, dy = DIRECTIONS[self.heading]
        nx, ny = self.position[0] + dx, self.position[1] + dy
        slip = self.noise > 0 and self.rng.random() < 0.01 * self.noise
        if self.is_wall(self.position, self.heading) or slip:
            return "BLOCKED", 15.0
        self.position = (nx, ny)
        return "DONE", NO_ECHO_CM


class FakeSerial:
    """pySerial look-alike that speaks the firmware protocol."""

    def __init__(self, world: SimulatedWorld, delay_s: float) -> None:
        self.world, self.delay_s = world, delay_s
        self._replies: Deque[bytes] = deque([b"READY\n"])
        self._fresh = False

    def _q(self, line: str) -> None:
        self._replies.append((line + "\n").encode())

    def write(self, payload: bytes) -> int:
        for raw in payload.decode(errors="replace").splitlines():
            cmd = raw.strip().upper()
            if not cmd:
                continue
            if cmd == "PING":
                self._q("PONG")
            elif cmd == "STOP":
                self._q("DONE,STOP")
            elif cmd == "SCAN":
                time.sleep(self.delay_s / 2)
                l, f, r = self.world.scan()
                self._fresh = True
                self._q(f"SCAN,{l:.1f},{f:.1f},{r:.1f}")
            elif cmd in ("F", "L", "R", "B"):
                if not self._fresh:
                    self._q("ERR,SCAN_REQUIRED")
                    continue
                self._fresh = False
                time.sleep(self.delay_s)
                status, dist = self.world.move(cmd)
                self._q(f"DONE,{cmd}" if status == "DONE" else f"BLOCKED,{cmd},{dist:.1f}")
            else:
                self._q("ERR,UNKNOWN_COMMAND")
        return len(payload)

    def readline(self) -> bytes:
        if self._replies:
            return self._replies.popleft()
        time.sleep(0.01)
        return b""

    def reset_input_buffer(self) -> None:
        self._replies.clear()

    def flush(self) -> None:
        pass

    def close(self) -> None:
        pass


# ============================================================
# SERIAL LINK
# ============================================================
class RobotLink:
    def __init__(self, device: object, config: Config) -> None:
        self.device, self.config = device, config
        self._write_lock = threading.Lock()
        self._partial = b""

    def _write_line(self, command: str) -> None:
        with self._write_lock:
            self.device.write((command.strip() + "\n").encode())
            flush = getattr(self.device, "flush", None)
            if flush:
                flush()

    def _read_line(self) -> str:
        raw = self.device.readline()
        if not raw:
            return ""
        if not raw.endswith(b"\n"):          # partial line: keep until the rest arrives
            self._partial += raw
            return ""
        line, self._partial = self._partial + raw, b""
        return line.decode("utf-8", errors="replace").strip()

    def _drain(self) -> None:
        self._partial = b""
        reset = getattr(self.device, "reset_input_buffer", None)
        if reset:
            reset()

    def emergency_stop(self) -> None:
        """Write-only so it is safe to call from any thread."""
        try:
            self._write_line("STOP")
        except Exception as exc:
            log.error("Could not send STOP: %s", exc)

    def wait_until_ready(self) -> None:
        deadline = time.monotonic() + self.config.ready_timeout_s
        next_ping = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_ping:
                self._write_line("PING")
                next_ping = time.monotonic() + 1.0
            if self._read_line() in ("READY", "PONG"):
                self._drain()
                return
        raise RobotError(
            "No answer from the ESP32. Check: sketch uploaded, correct COM port, "
            "115200 baud, Arduino Serial Monitor closed, 'USB CDC On Boot' enabled "
            "if you use the native USB port.")

    def scan(self) -> Tuple[float, float, float]:
        for attempt in range(1, self.config.scan_retries + 1):
            self._drain()
            self._write_line("SCAN")
            deadline = time.monotonic() + self.config.scan_timeout_s
            while time.monotonic() < deadline:
                line = self._read_line()
                if not line:
                    continue
                if line.startswith("ERR,"):
                    raise RobotError(f"ESP32 error: {line}")
                parts = line.split(",")
                if parts[0] != "SCAN" or len(parts) != 4:
                    continue
                try:
                    values = tuple(float(p) for p in parts[1:])
                except ValueError:
                    continue
                if all(math.isfinite(v) and v > 0 for v in values):
                    return values  # type: ignore[return-value]
            log.warning("SCAN attempt %d got no valid reply", attempt)
        raise RobotError("No valid SCAN reply from the robot.")

    def move(self, command: str) -> Tuple[str, float]:
        """Returns ('DONE'|'BLOCKED', distance). A move is NEVER re-sent after a timeout."""
        if command not in ("F", "L", "R", "B"):
            raise ValueError(command)
        for _ in range(2):
            self._drain()
            self._write_line(command)
            status, dist = self._await_motion(command)
            if status == "SCAN_REQUIRED":        # nothing moved: safe to rescan and resend
                self.scan()
                continue
            return status, dist
        raise RobotError("Robot kept asking for a fresh SCAN.")

    def _await_motion(self, command: str) -> Tuple[str, float]:
        deadline = time.monotonic() + self.config.move_timeout_s
        while time.monotonic() < deadline:
            line = self._read_line()
            if not line:
                continue
            parts = line.split(",")
            tag = parts[0]
            if tag == "DONE" and len(parts) > 1 and parts[1] == command:
                return "DONE", NO_ECHO_CM
            if tag == "BLOCKED" and len(parts) > 1 and parts[1] == command:
                try:
                    return "BLOCKED", float(parts[2])
                except (IndexError, ValueError):
                    return "BLOCKED", self.config.wall_threshold_cm
            if tag == "STOPPED":
                raise RobotStopped(line)
            if tag == "ERR":
                if len(parts) > 1 and parts[1] == "SCAN_REQUIRED":
                    return "SCAN_REQUIRED", 0.0
                raise RobotError(f"ESP32 error: {line}")
        self.emergency_stop()
        raise RobotError(f"No reply to '{command}'. STOP sent. The robot's position is "
                         "unknown: put it back on the start cell and restart.")

    def close(self) -> None:
        self.emergency_stop()
        close = getattr(self.device, "close", None)
        if close:
            close()


# ============================================================
# SOLVER
# ============================================================
class MazeSolver:
    def __init__(self, config: Config, link: RobotLink, state: SharedState,
                 stop_event: threading.Event) -> None:
        self.config, self.link, self.state, self.stop_event = config, link, state, stop_event
        self.maze = MazeMap(config)
        self.position = config.start
        self.heading = config.start_heading
        self.maze.visits[self.position[1]][self.position[0]] += 1
        self.last_scan: Tuple[float, float, float] = (NO_ECHO_CM,) * 3
        self.commands = 0
        self.trail: List[Cell] = [self.position]
        self._publish("Ready", "waiting")

    def _publish(self, status: str, phase: str) -> None:
        log.info("[%s] %s", phase, status)
        exp = self.maze.export()
        self.state.update(
            walls=exp["walls"], distances=exp["distances"], visits=exp["visits"],
            position=self.position, heading=self.heading, scan=self.last_scan,
            status=status, phase=phase, commands=self.commands,
            inconsistencies=self.maze.inconsistencies, trail=list(self.trail))

    def _stopping(self) -> bool:
        if self.stop_event.is_set():
            self.link.emergency_stop()
            self._publish("Stopped by user", "stopped")
            return True
        return False

    def _scan_here(self) -> None:
        left, front, right = self.link.scan()
        if self.config.swap_lr:
            left, right = right, left
        self.last_scan = (left, front, right)
        x, y = self.position
        new_walls = self.maze.integrate_scan(x, y, self.heading, left, front, right)
        self._publish(f"Scan at {self.position}: L={left:.0f} F={front:.0f} R={right:.0f} cm, "
                      f"{new_walls} new wall(s)", "scanning")

    def _relative(self, absolute: int) -> str:
        return RELATIVE_COMMANDS[(absolute - self.heading) % 4]

    def _execute(self, command: str) -> bool:
        """One physical move. True = moved to the next cell, False = blocked."""
        self.commands += 1
        if self.commands > self.config.max_commands:
            raise RobotError("Command limit reached (possible loop or lost position).")
        before = self.position
        self._publish(f"Command {command} from {before}", "moving")
        status, distance = self.link.move(command)

        # the firmware turns first, so the heading changes even when it is then blocked
        if command == "L":
            self.heading = (self.heading - 1) % 4
        elif command == "R":
            self.heading = (self.heading + 1) % 4
        elif command == "B":
            self.heading = (self.heading + 2) % 4

        if status == "BLOCKED":
            self.maze.mark_blocked(before[0], before[1], self.heading)
            self._publish(f"Blocked at {before} facing {DIRECTION_NAMES[self.heading]} "
                          f"({distance:.0f} cm): wall locked, re-planning", "blocked")
            return False

        dx, dy = DIRECTIONS[self.heading]
        self.maze.mark_traversed(before[0], before[1], self.heading)
        self.position = (before[0] + dx, before[1] + dy)
        self.maze.visits[self.position[1]][self.position[0]] += 1
        self.trail.append(self.position)
        self.maze.flood_fill()
        self._publish(f"Now at {self.position}, heading {DIRECTION_NAMES[self.heading]}", "moving")
        return True

    def explore_to(self, target: Cell, label: str = "exploring") -> bool:
        """Flood Fill toward `target`, treating unknown edges as passable."""
        self.maze.goal = target
        self.maze.flood_fill()
        self.state.update(goal=target)
        self._publish(f"Heading for {target} with Flood Fill", label)
        while self.position != target:
            if self._stopping():
                return False
            self._scan_here()
            x, y = self.position
            direction = self.maze.choose_next_direction(x, y, self.heading)
            if direction is None:
                note = self.maze.recover_from_no_route()
                if not note:
                    self._publish(f"No route to {target}, even after relaxing the map", "no-route")
                    self.state.update(error=f"No route to {target}")
                    return False
                self._publish(f"{target} looked unreachable: {note}", "recovering")
                continue
            self._execute(self._relative(direction))
        self._publish(f"Reached {target}", label + "-done")
        return True

    def explore_to_goal(self) -> bool:
        ok = self.explore_to(self.config.goal)
        if ok:
            self._publish("GOAL REACHED", "goal-reached")
        return ok

    def navigate_known_path(self, target: Cell, label: str) -> bool:
        self.maze.goal = target
        self.maze.flood_fill()
        self.state.update(goal=target)
        self._publish(f"{label}: heading to {target} over confirmed-open edges", label)
        while self.position != target:
            if self._stopping():
                return False
            self._scan_here()
            path = self.maze.shortest_known_path(self.position, target)
            if path is None or len(path) < 2:
                self._publish(f"{label}: no confirmed-open path to {target}", "no-path")
                return False
            direction = self.maze.direction_between(path[0], path[1])
            self._execute(self._relative(direction))
        self._publish(f"{label}: reached {target}", label)
        return True

    def run(self) -> None:
        try:
            self.link.wait_until_ready()
            if not self.explore_to_goal():
                return
            complete = True
            if self.config.return_to_start or self.config.speed_run:
                complete = self.navigate_known_path(self.config.start, "return-to-start")
                if not complete:               # confirmed path missing: explore home instead
                    complete = self.explore_to(self.config.start, "return-to-start")
            if complete and self.config.speed_run:
                complete = self.navigate_known_path(self.config.goal, "speed-run")
                if not complete:
                    complete = self.explore_to(self.config.goal, "speed-run")
            if complete:
                self._publish(f"Finished at {self.position} after {self.commands} commands",
                              "finished")
        except RobotStopped as exc:
            self.link.emergency_stop()
            self.state.update(status=f"Robot stopped ({exc}). Position now unknown.",
                              phase="stopped", error=str(exc))
        except Exception as exc:                         # noqa: BLE001
            log.exception("Run failed")
            self.link.emergency_stop()
            self.state.update(status=f"ERROR: {exc}", phase="error", error=str(exc))
        finally:
            self.state.update(finished=True)


# ============================================================
# VISUALIZER (pygame, main thread)
# ============================================================
def _dashed(pygame, surface, color, a, b, dash=6, width=2) -> None:
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length <= 0:
        return
    ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    pos, on = 0.0, True
    while pos < length:
        end = min(pos + dash, length)
        if on:
            pygame.draw.line(surface, color, (int(a[0] + ux * pos), int(a[1] + uy * pos)),
                             (int(a[0] + ux * end), int(a[1] + uy * end)), width)
        pos, on = end, not on


def run_visualizer(state: SharedState, stop_event: threading.Event,
                   auto_close_s: Optional[float]) -> None:
    try:
        import pygame
    except ImportError as exc:
        raise RobotError("pygame is missing. Run: py -m pip install pygame") from exc

    pygame.init()
    first = state.snapshot()
    width, height = int(first["width"]), int(first["height"])
    cell_px = max(40, min(100, 640 // max(width, height)))
    margin, panel_w = 20, 350
    screen = pygame.display.set_mode((margin * 2 + width * cell_px + panel_w,
                                      max(600, margin * 2 + height * cell_px)))
    pygame.display.set_caption("ESP32-S3 Flood Fill Maze Solver")
    mono = "consolas,dejavusansmono,couriernew,monospace"
    font = pygame.font.SysFont(mono, 16)
    small = pygame.font.SysFont(mono, 13)
    title = pygame.font.SysFont(mono, 18, bold=True)
    clock = pygame.time.Clock()

    ink, wall_c, open_c, unk_c = (30, 38, 48), (25, 30, 38), (95, 180, 130), (125, 135, 148)

    def origin(x: int, y: int) -> Tuple[int, int]:
        return margin + x * cell_px, margin + (height - 1 - y) * cell_px

    def center(cell: Cell) -> Tuple[int, int]:
        px, py = origin(*cell)
        return px + cell_px // 2, py + cell_px // 2

    def render(s: Dict[str, object]) -> None:
        screen.fill((245, 247, 250))
        walls, dist, visits = s["walls"], s["distances"], s["visits"]
        pos, goal, heading = s["position"], s["goal"], int(s["heading"])

        for y in range(height):
            for x in range(width):
                px, py = origin(x, y)
                rect = pygame.Rect(px, py, cell_px, cell_px)
                fill = ((213, 245, 215) if (x, y) == goal else
                        (255, 226, 226) if (x, y) == pos else
                        (226, 239, 251) if visits[y][x] else (252, 252, 252))
                pygame.draw.rect(screen, fill, rect)
                pygame.draw.rect(screen, (205, 211, 219), rect, 1)
                label = "--" if dist[y][x] == 999 else str(dist[y][x])
                screen.blit(font.render(label, True, ink), (px + 6, py + 4))
                screen.blit(small.render(f"v{visits[y][x]}", True, (90, 100, 110)),
                            (px + 6, py + cell_px - 18))

        trail = s["trail"]
        if len(trail) > 1:
            pygame.draw.lines(screen, (120, 160, 220), False, [center(c) for c in trail], 3)

        for y in range(height):
            for x in range(width):
                px, py = origin(x, y)
                edges = (((px, py), (px + cell_px, py)),
                         ((px + cell_px, py), (px + cell_px, py + cell_px)),
                         ((px, py + cell_px), (px + cell_px, py + cell_px)),
                         ((px, py), (px, py + cell_px)))
                for d, (a, b) in enumerate(edges):
                    v = walls[y][x][d]
                    if v == WALL:
                        pygame.draw.line(screen, wall_c, a, b, 5)
                    elif v == UNKNOWN:
                        _dashed(pygame, screen, unk_c, a, b)
                    else:
                        pygame.draw.line(screen, open_c, a, b, 1)

        cx, cy = center(pos)
        radius = max(9, cell_px // 5)
        pygame.draw.circle(screen, (208, 48, 48), (cx, cy), radius)
        dx, dy = DIRECTIONS[heading]
        tip = (cx + dx * (radius + 10), cy - dy * (radius + 10))
        pygame.draw.line(screen, (25, 25, 25), (cx, cy), tip, 4)
        pygame.draw.circle(screen, (25, 25, 25), tip, 4)

        scan = s["scan"]
        elapsed = time.monotonic() - float(s["started"])
        lines: List[Tuple[object, str, Tuple[int, int, int]]] = [
            (title, "MAZE", ink),
            (font, f"Grid {width}x{height}  cell {s['cell_cm']:.0f} cm", ink),
            (font, f"Robot {pos}  facing {DIRECTION_NAMES[heading]}", ink),
            (font, f"Goal  {goal}", ink),
            (font, f"Commands {s['commands']}   time {elapsed:4.0f}s", ink),
            (font, f"Map conflicts {s['inconsistencies']}", ink),
            (font, "", ink),
            (title, "ULTRASONIC (cm)", ink),
            (font, f"Left {scan[0]:6.1f}  Front {scan[1]:6.1f}", ink),
            (font, f"Right {scan[2]:5.1f}", ink),
            (font, "", ink),
            (title, str(s["phase"]).upper(), ink),
        ]
        for chunk in textwrap.wrap(str(s["status"]), 40) or [""]:
            lines.append((small, chunk, ink))
        lines += [(font, "", ink), (title, "LEGEND", ink),
                  (font, "black  = wall", wall_c), (font, "green  = open edge", open_c),
                  (font, "dashed = unknown", unk_c), (font, "blue line = path taken", (75, 110, 155)),
                  (font, "number = flood-fill distance", ink), (font, "vN = visit count", ink),
                  (small, "ESC or close window = STOP robot", (160, 40, 40))]
        y = margin
        for fnt, text, color in lines:
            screen.blit(fnt.render(text, True, color), (margin * 2 + width * cell_px, y))
            y += 24 if fnt is title else 20
        pygame.display.flip()

    finished_at: Optional[float] = None
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT or (event.type == pygame.KEYDOWN
                                             and event.key == pygame.K_ESCAPE):
                stop_event.set()
                running = False
        snap = state.snapshot()
        render(snap)
        if snap["finished"]:
            finished_at = finished_at or time.monotonic()
            if auto_close_s is not None and time.monotonic() - finished_at >= auto_close_s:
                running = False
        clock.tick(30)
    pygame.quit()


# ============================================================
# ENTRY POINT
# ============================================================
def parse_args(argv: Optional[List[str]] = None) -> Tuple[Config, argparse.Namespace]:
    p = argparse.ArgumentParser(description="Flood Fill maze solver for the ESP32-S3 robot")
    p.add_argument("--simulate", action="store_true", help="use the built-in simulator")
    p.add_argument("--port", default="COM6")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    p.add_argument("--grid-width", type=int, default=5)
    p.add_argument("--grid-height", type=int, default=5)
    p.add_argument("--cell-cm", type=float, default=30.0)
    p.add_argument("--start-x", type=int, default=0)
    p.add_argument("--start-y", type=int, default=0)
    p.add_argument("--goal-x", type=int)
    p.add_argument("--goal-y", type=int)
    p.add_argument("--heading", default="N", choices=DIRECTION_NAMES)
    p.add_argument("--wall-threshold", type=float, default=23.0)
    p.add_argument("--open-threshold", type=float, default=28.0)
    p.add_argument("--swap-lr", action="store_true",
                   help="use if left and right are swapped on the map")
    p.add_argument("--max-commands", type=int, default=600)
    p.add_argument("--return-to-start", action="store_true")
    p.add_argument("--speed-run", action="store_true")
    p.add_argument("--no-gui", action="store_true")
    p.add_argument("--auto-close", type=float, help="close the window N seconds after finishing")
    p.add_argument("--sim-noise", type=float, default=0.0, help="0 = perfect, 1 = noisy, 3 = awful")
    p.add_argument("--sim-seed", type=int)
    p.add_argument("--sim-delay", type=float, default=0.15, help="seconds per simulated move")
    p.add_argument("--log", default="maze_run.log")
    a = p.parse_args(argv)

    cfg = Config(
        width=a.grid_width, height=a.grid_height, cell_cm=a.cell_cm,
        start=(a.start_x, a.start_y),
        goal=(a.grid_width - 1 if a.goal_x is None else a.goal_x,
              a.grid_height - 1 if a.goal_y is None else a.goal_y),
        start_heading=DIRECTION_NAMES.index(a.heading),
        wall_threshold_cm=a.wall_threshold, open_threshold_cm=a.open_threshold,
        swap_lr=a.swap_lr, serial_port=a.port, baud_rate=a.baud,
        max_commands=a.max_commands, simulation=a.simulate, sim_noise=a.sim_noise,
        sim_seed=a.sim_seed, sim_delay_s=a.sim_delay, return_to_start=a.return_to_start,
        speed_run=a.speed_run, gui=not a.no_gui, auto_close_s=a.auto_close)
    cfg.validate()
    return cfg, a


def open_link(config: Config) -> RobotLink:
    if config.simulation:
        return RobotLink(FakeSerial(SimulatedWorld(config), config.sim_delay_s), config)
    if serial is None:
        raise RobotError("pyserial is missing. Run: py -m pip install pyserial")
    try:
        dev = serial.Serial()
        dev.port, dev.baudrate = config.serial_port, config.baud_rate
        dev.timeout, dev.write_timeout = config.serial_timeout_s, 1.0
        dev.dtr = False          # do not reset the ESP32 just by opening the port
        dev.rts = False
        dev.open()
    except Exception as exc:                              # noqa: BLE001
        raise RobotError(f"Could not open {config.serial_port}: {exc}. Close the Arduino "
                         "Serial Monitor and check the port with --list-ports.") from exc
    time.sleep(1.5)
    return RobotLink(dev, config)


def main(argv: Optional[List[str]] = None) -> int:
    config, args = parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.StreamHandler(sys.stdout),
                                  logging.FileHandler(args.log, encoding="utf-8")])

    if args.list_ports:
        if serial is None:
            print("pyserial is not installed.")
            return 2
        from serial.tools import list_ports
        for port in list_ports.comports():
            print(port.device, "-", port.description)
        return 0

    try:
        link = open_link(config)
    except RobotError as exc:
        print(f"Startup error: {exc}", file=sys.stderr)
        return 2

    state = SharedState(config)
    stop_event = threading.Event()
    solver = MazeSolver(config, link, state, stop_event)
    worker = threading.Thread(target=solver.run, name="solver", daemon=True)
    worker.start()

    try:
        if config.gui:
            run_visualizer(state, stop_event, config.auto_close_s)
        else:
            while worker.is_alive():
                worker.join(timeout=0.3)
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        if stop_event.is_set() or worker.is_alive():
            link.emergency_stop()
        worker.join(timeout=15.0)
        link.close()

    snap = state.snapshot()
    print("Final status:", snap["status"])
    print("Final position:", snap["position"], "heading", DIRECTION_NAMES[int(snap["heading"])])
    return 1 if snap["error"] else 0


if __name__ == "__main__":
    raise SystemExit(main())