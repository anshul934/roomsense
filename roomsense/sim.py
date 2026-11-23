"""SIMULATED sensor data, for trying the hub before any hardware exists.

It invents people walking around the room and produces the same raw bytes a
real radar and real ESP32 nodes would send, so the real parsers, tracker and
fusion all run. It proves the software works; it proves nothing about how
real sensors behave in a real room.
"""

import math
import random

import numpy as np

from .protocols import (Ld2450Parser, Mr60Parser, encode_csi_packet, encode_ld2450,
                        encode_mr60, parse_csi_packet)


class Walker:
    def __init__(self, rng, room, enter_time, leave_time):
        self.rng, self.room = rng, room
        self.enter_time, self.leave_time = enter_time, leave_time
        self.x, self.y = rng.uniform(0.5, room["width"] - 0.5), rng.uniform(0.5, room["depth"] - 0.5)
        self.speed = 0.0
        self.pause_until = 0.0
        self._new_goal()

    def _new_goal(self):
        self.goal = (self.rng.uniform(0.4, self.room["width"] - 0.4),
                     self.rng.uniform(0.4, self.room["depth"] - 0.4))
        self.pace = self.rng.uniform(0.6, 1.2)

    def present(self, t):
        return self.enter_time <= t < self.leave_time

    def step(self, clock, t, dt):
        """clock is the time within the repeating schedule; t is running time."""
        self.speed = 0.0
        if not self.present(clock) or t < self.pause_until:
            return
        dx, dy = self.goal[0] - self.x, self.goal[1] - self.y
        distance = math.hypot(dx, dy)
        if distance < 0.1:
            self.pause_until = t + self.rng.uniform(0.5, 2.5)
            self._new_goal()
            return
        move = min(distance, self.pace * dt)
        self.x += dx / distance * move
        self.y += dy / distance * move
        self.speed = self.pace


class SimWorld:
    """People walking in the room. The room is empty for the first `quiet` seconds
    so Wi-Fi calibration sees an empty room, as it must with real hardware."""

    def __init__(self, config, seed=1, quiet=None):
        self.config = config
        self.rng = random.Random(seed)
        self.np_rng = np.random.default_rng(seed)
        quiet = config["wifi"]["calibration_seconds"] + 3.0 if quiet is None else quiet
        room = config["room"]
        self.walkers = [Walker(self.rng, room, quiet, quiet + 40.0),
                        Walker(self.rng, room, quiet + 12.0, quiet + 30.0)]
        self.cycle = quiet + 50.0
        self.quiet = quiet
        self.t = None

    def step_to(self, t):
        if self.t is None:
            self.t = t
            self.start = t
        while self.t + 0.05 <= t:
            self.t += 0.05
            for walker in self.walkers:
                walker.step(self._clock(self.t), self.t, 0.05)

    def _clock(self, t):
        elapsed = t - self.start
        if elapsed < self.cycle:
            return elapsed
        return self.quiet + (elapsed - self.quiet) % (self.cycle - self.quiet)

    def people(self, t):
        clock = self._clock(t)
        return [w for w in self.walkers if w.present(clock)]


class SimRadarSource:
    """Simulated LD2450: real frame bytes, with noise and an occasional ghost."""

    def __init__(self, world, radar):
        self.world, self.radar = world, radar
        self.parser = Ld2450Parser()
        self.next_time = None

    def read(self, now):
        if self.next_time is None:
            self.next_time = now
        frames = []
        while self.next_time <= now:
            self.world.step_to(self.next_time)
            frames.extend(self.parser.feed(self._frame(self.next_time)))
            self.next_time += 0.1
        return frames

    def _frame(self, t):
        radar, rng = self.radar, self.world.rng
        angle = math.radians(radar["facing_deg"])
        targets = []
        for person in self.world.people(t):
            dx, dy = person.x - radar["x"], person.y - radar["y"]
            forward = dx * math.cos(angle) + dy * math.sin(angle)
            side = dx * math.sin(angle) - dy * math.cos(angle)
            if radar.get("flip_x"):
                side = -side
            if forward <= 0.2 or math.hypot(forward, side) > radar["max_range"]:
                continue
            if abs(math.degrees(math.atan2(side, forward))) > radar["fov_deg"] / 2:
                continue
            targets.append((side + rng.gauss(0, 0.05), forward + rng.gauss(0, 0.05),
                            person.speed))
        if len(targets) < 3 and rng.random() < 0.05:
            # a reflection that appears beyond the far wall
            far = max(self.world.config["room"]["width"], self.world.config["room"]["depth"])
            targets.append((rng.uniform(-0.5, 0.5), far + rng.uniform(1.0, 1.5), 0.0))
        return encode_ld2450(targets)

    def close(self):
        pass


class SimCsiSource:
    """Simulated ESP32 nodes: real packet bytes whose signal wobbles when people move."""

    SUBCARRIERS = 64

    def __init__(self, world, node_ids=(1, 2)):
        self.world, self.node_ids = world, node_ids
        self.next_time = None
        self.sequence = 0
        k = np.arange(self.SUBCARRIERS)
        self.base = 22.0 + 8.0 * np.sin(k / 6.0)
        self.phase = np.linspace(0.0, 3.0 * np.pi, self.SUBCARRIERS)
        self.rate = 0.7 + 0.03 * k

    def read(self, now):
        if self.next_time is None:
            self.next_time = now
        frames = []
        while self.next_time <= now:
            t = self.next_time
            self.world.step_to(t)
            activity = min(2.0, sum(p.speed for p in self.world.people(t)))
            for node in self.node_ids:
                amplitude = (self.base
                             + self.world.np_rng.normal(0.0, 0.15, self.SUBCARRIERS)
                             + activity * 5.0 * np.sin(2 * np.pi * self.rate * t + self.phase + node))
                amplitude = np.clip(amplitude, 2.0, 120.0)
                iq = np.empty(self.SUBCARRIERS * 2)
                iq[0::2] = amplitude * np.cos(self.phase)
                iq[1::2] = amplitude * np.sin(self.phase)
                packet = encode_csi_packet(node, self.sequence, np.round(iq))
                self.sequence += 1
                frames.append(parse_csi_packet(packet))
            self.next_time += 0.05
        return frames

    def close(self):
        pass


class SimVitalsSource:
    """Simulated MR60BHA2: someone sits in front of it for part of each cycle."""

    def __init__(self, world):
        self.world = world
        self.parser = Mr60Parser()
        self.next_time = None
        self.frame_id = 0

    def _seated(self, t):
        clock = self.world._clock(t)
        return self.world.quiet + 4.0 <= clock < self.world.quiet + 34.0

    def read(self, now):
        if self.next_time is None:
            self.next_time = now
        readings = []
        while self.next_time <= now:
            t = self.next_time
            self.world.step_to(t)
            seated = self._seated(t)
            frames = [("presence", seated)]
            if seated:
                frames += [("breathing", 15.0 + 1.0 * math.sin(t * 0.07) + self.world.rng.gauss(0, 0.3)),
                           ("heart", 72.0 + 2.0 * math.sin(t * 0.1) + self.world.rng.gauss(0, 0.8)),
                           ("distance", 80.0 + self.world.rng.gauss(0, 2.0))]
            for kind, value in frames:
                readings.extend(self.parser.feed(encode_mr60(kind, value, self.frame_id)))
                self.frame_id += 1
            self.next_time += 1.0
        return readings

    def close(self):
        pass
