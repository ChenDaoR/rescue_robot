"""状态去抖：候选值稳定一段时间后才提交。"""


class StableValue(object):
    def __init__(self, debounce_sec, initial=None, fire_first=True):
        self.debounce_sec = float(debounce_sec)
        self.stable = initial
        self.candidate = initial
        self.since = None
        self.fire_first = bool(fire_first)
        self.last_change = None

    def update(self, value, now):
        if self.stable is None:
            self.stable = self.candidate = value
            self.since = None
            self.last_change = now
            return value, self.fire_first

        if self.last_change is None:
            self.last_change = now

        if value != self.candidate:
            self.candidate = value
            self.since = now
            return self.stable, False

        if self.candidate != self.stable:
            if self.since is None:
                self.since = now
                return self.stable, False
            if now - self.since >= self.debounce_sec:
                self.stable = self.candidate
                self.since = None
                self.last_change = now
                return self.stable, True
        return self.stable, False

    def force(self, value, now=None):
        changed = value != self.stable
        self.stable = self.candidate = value
        self.since = None
        if changed and now is not None:
            self.last_change = now
        return value, changed

    def stable_time(self, now):
        if self.last_change is None:
            return 0.0
        return max(0.0, now - self.last_change)
