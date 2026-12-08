# Copyright 2026 akun
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Reject isolated wheel-speed jumps and escalate persistent ones."""

import math


class WheelSpeedJumpGuard:
    """Validate distinct signed-wheel samples against the last trusted sample.

    A rejected sample never becomes the comparison baseline. This lets one
    corrupted frame be discarded and lets the next recovered frame resume
    normally, while a persistent step is escalated after a short bounded run.
    """

    ACCEPTED = 'accepted'
    DUPLICATE = 'duplicate'
    OUT_OF_ORDER = 'out_of_order'
    SUSPECT = 'suspect'
    PERSISTENT = 'persistent'

    def __init__(self, max_delta_mps=0.12, consecutive_limit=3,
                 sample_gap_limit=0.15):
        if (not math.isfinite(max_delta_mps) or max_delta_mps <= 0
                or isinstance(consecutive_limit, bool)
                or not isinstance(consecutive_limit, int) or consecutive_limit < 2
                or not math.isfinite(sample_gap_limit) or sample_gap_limit <= 0):
            raise ValueError('invalid wheel-speed jump guard limits')
        self.max_delta_mps = float(max_delta_mps)
        self.consecutive_limit = consecutive_limit
        self.sample_gap_limit = float(sample_gap_limit)
        self.reset()

    def reset(self):
        """Forget prior samples when starting a new feedback interval."""
        self.last_seen_stamp = None
        self.last_accepted_stamp = None
        self.last_accepted_speeds = None
        self.consecutive_outliers = 0

    def update(self, stamp, wheel_speeds):
        """Return accepted, duplicate, suspect, or persistent for one sample."""
        stamp = float(stamp)
        speeds = tuple(float(value) for value in wheel_speeds)
        if (not math.isfinite(stamp) or len(speeds) != 2
                or not all(math.isfinite(value) for value in speeds)):
            raise ValueError('wheel-speed guard requires finite timestamp and pair')
        if self.last_seen_stamp is not None:
            if stamp == self.last_seen_stamp:
                return self.DUPLICATE
            if stamp < self.last_seen_stamp:
                return self.OUT_OF_ORDER
            if stamp - self.last_seen_stamp > self.sample_gap_limit:
                self.last_accepted_stamp = None
                self.last_accepted_speeds = None
                self.consecutive_outliers = 0
        self.last_seen_stamp = stamp

        if self.last_accepted_speeds is None:
            self.last_accepted_stamp = stamp
            self.last_accepted_speeds = speeds
            return self.ACCEPTED

        delta = max(abs(current - previous)
                    for current, previous in zip(speeds, self.last_accepted_speeds))
        if delta > self.max_delta_mps:
            self.consecutive_outliers += 1
            if self.consecutive_outliers >= self.consecutive_limit:
                return self.PERSISTENT
            return self.SUSPECT

        self.last_accepted_stamp = stamp
        self.last_accepted_speeds = speeds
        self.consecutive_outliers = 0
        return self.ACCEPTED
