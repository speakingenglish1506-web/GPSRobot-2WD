#!/usr/bin/env python3
"""DRY-only manual gate with session, sequence and press identity."""
import json
import os
import re
import time


# Fixed, shared staged limits; fail closed if launch does not select a valid stage.
SPEED_STAGE = os.environ.get('GPSROBOT_SPEED_STAGE', '1')
STAGE_LIMITS = {'1': (25, 60), '2': (50, 80), '3': (75, 100), '4': (100, 120)}
if SPEED_STAGE not in STAGE_LIMITS:
    raise RuntimeError('Invalid speed stage')
V_LIMIT, W_LIMIT = STAGE_LIMITS[SPEED_STAGE]

class ManualGate:
    SPEEDS = {'STOP': (0,0), 'FORWARD': (1,0), 'BACK': (-1,0), 'LEFT': (0,1), 'RIGHT': (0,-1)}
    def __init__(self):
        self.command = (0.0, 0.0)
        self.received = None
        self.session = None
        self.retired = set()
        self.seq = -1
        self.press = 0
        self.blocked_press = 0
        self.needs_release = True
        self.locked = False
        self.event = None
        self.speed = 8
        self.turn = 40

    def stop(self, lock=False, reason=None):
        self.command = (0.0, 0.0)
        self.received = None
        self.blocked_press = max(self.blocked_press, self.press)
        self.needs_release = True
        self.locked = self.locked or lock
        if reason and self.session is not None:
            self.event = {'session': self.session, 'press': self.press, 'reason': reason}

    def expire(self, now):
        if self.received is not None and now - self.received >= 250_000_000:
            self.stop(reason='request watchdog')

    def accept(self, data, now):
        self.expire(now)
        if self.locked:
            return
        try:
            session, seq, press = data['session'], data['seq'], data['press']
            direction, released, stamp = data['dir'], data['released'], data['stamp_ns']
            speed, turn = data['speed'], data['turn']
            valid = (isinstance(session, str) and re.fullmatch(r'[0-9a-f]{32}', session)
                     and type(seq) is int and 1 <= seq <= 2**53-1
                     and type(press) is int and 0 <= press <= 2**53-1
                     and isinstance(direction, str) and direction in self.SPEEDS
                     and type(speed) is int and 8 <= speed <= V_LIMIT
                     and type(turn) is int and 20 <= turn <= W_LIMIT
                     and type(released) is bool and (not released or direction == 'STOP')
                     and type(stamp) is int and stamp >= 0)
        except (KeyError, TypeError):
            valid = False
        if not valid:
            self.stop(True, 'invalid request')
            return
        if session in self.retired:
            return
        fresh = 0 <= now-stamp <= 200_000_000
        if session != self.session:
            # No new peer may start by sending a movement command.
            if direction != 'STOP' or not fresh:
                self.stop(reason='unexpected session')
                return
            if self.session is not None:
                self.retired.add(self.session)
            self.stop()
            self.session, self.seq, self.press, self.blocked_press = session, -1, 0, 0
        if seq <= self.seq or press < self.press:
            return
        previous_press = self.press
        self.seq, self.press = seq, press
        if direction == 'STOP':
            self.stop()
            if released and fresh:
                self.needs_release = False
            return
        if not fresh:
            self.stop(reason='stale request')
            return
        if self.needs_release or press <= self.blocked_press:
            self.stop(reason='rearm required')
            return
        if press == previous_press and (speed != self.speed or turn != self.turn):
            self.stop(reason='speed changed during press')
            return
        self.speed, self.turn = speed, turn
        v,w = self.SPEEDS[direction]
        self.command = (v*speed/100, w*turn/100)
        self.received = now

    def output(self, now):
        self.expire(now)
        return (0.0, 0.0) if self.locked else self.command

