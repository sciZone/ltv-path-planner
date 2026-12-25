# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""Heights and slopes from an elevation grid.

The map has one height every few metres. Anything smaller than that (rocks,
ruts, small craters) is not in it.
"""

import math

import numpy as np


class Terrain:
    def __init__(self, heights, x0, y0, res):
        """heights: rows from the top of the map; x0, y0: its top left corner."""
        self.z = np.asarray(heights, float)
        self.x0, self.y0, self.res = x0, y0, res

    def height(self, x, y):
        """Smooth (Catmull-Rom) height at map positions; nan off the map."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        n, m = self.z.shape
        c, r = (x - self.x0) / self.res - 0.5, (self.y0 - y) / self.res - 0.5
        ok = (c >= 0) & (c <= m - 1) & (r >= 0) & (r <= n - 1)
        c, r = np.clip(c, 0, m - 1.000001), np.clip(r, 0, n - 1.000001)
        c0, r0 = np.floor(c).astype(int), np.floor(r).astype(int)

        def weights(t):
            return (0.5 * t * (-1 + t * (2 - t)), 1 + t * t * (1.5 * t - 2.5),
                    0.5 * t * (1 + t * (4 - 3 * t)), 0.5 * t * t * (t - 1))

        wc, wr = weights(c - c0), weights(r - r0)
        v = 0.0
        for i in range(4):
            ri = np.clip(r0 + i - 1, 0, n - 1)
            for j in range(4):
                v = v + self.z[ri, np.clip(c0 + j - 1, 0, m - 1)] * wr[i] * wc[j]
        return np.where(ok, v, np.nan)

    def slope(self, x, y, reach=1.0):
        """Steepness of the ground in degrees, over the length of a vehicle."""
        gx = (self.height(x + reach, y) - self.height(x - reach, y)) / (2 * reach)
        gy = (self.height(x, y + reach) - self.height(x, y - reach)) / (2 * reach)
        return np.degrees(np.arctan(np.hypot(gx, gy)))

    def in_contact(self, x, y, antenna, base, reach):
        """True where the local radio reaches: near enough, no ground between."""
        x, y = np.atleast_1d(np.asarray(x, float)), np.atleast_1d(np.asarray(y, float))
        bx, by, high = base
        top = float(self.height(bx, by)) + high
        end = self.height(x, y) + antenna
        far = np.hypot(x - bx, y - by)
        steps = max(2, int(math.ceil(np.nanmax(far) / (self.res / 2))) + 1)
        clear = np.ones(x.shape, bool)
        for t in np.linspace(0, 1, steps)[1:-1]:
            ground = self.height(bx + (x - bx) * t, by + (y - by) * t)
            clear &= ~(ground > top + (end - top) * t)
        return clear & (far <= reach)

    def belly_gap(self, points, headings, vehicle):
        """Smallest gap between the ground and the underside of the body."""
        half_l, half_t = vehicle.get("size.wheelbase_m") / 2, vehicle.get("size.track_m") / 2
        front, rear = vehicle.get("size.front_m"), vehicle.get("size.rear_m")
        p, a = np.asarray(points, float), np.radians(np.asarray(headings, float))

        def ground(along, across):
            return self.height(p[:, 0] + along * np.sin(a) + across * np.cos(a),
                               p[:, 1] + along * np.cos(a) - across * np.sin(a))

        fl, fr = ground(half_l, -half_t), ground(half_l, half_t)
        rl, rr = ground(-half_l, -half_t), ground(-half_l, half_t)
        mean = (fl + fr + rl + rr) / 4
        pitch = (fl + fr - rl - rr) / (4 * half_l)
        roll = (fr + rr - fl - rl) / (4 * half_t)
        worst = 0.0
        for along in np.linspace(-rear, front, 7):
            for across in (-half_t, 0.0, half_t):
                bump = ground(along, across) - (mean + pitch * along + roll * across)
                worst = max(worst, float(np.nanmax(bump)))
        return vehicle.get("size.ground_clearance_m") - worst
