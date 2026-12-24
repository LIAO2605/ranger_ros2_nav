"""Time filtering for the scan-to-map check. All times are monotonic seconds."""


class LocalizationState:
    LOW = .30
    GOOD = .55
    STALE = 1.2

    def __init__(self, latch=True):
        self.latch = latch
        self.authorized = False
        self.locked = False
        self.reason = ""
        self.score = None
        self.last_valid = None
        self.last_acceptable = None
        self.good_since = self.low_since = None
        self.good_count = self.low_count = 0

    def trip(self, reason):
        self.authorized = False
        self.locked = True
        self.reason = reason
        self.good_since = self.low_since = None
        self.good_count = self.low_count = 0

    def reset_pose(self):
        # Only an explicit localization request releases a trip. Movement still
        # needs a new series of matching scans and a new navigation goal.
        self.__init__(latch=self.latch)

    def tick(self, now):
        if self.last_valid is not None and now - self.last_valid > self.STALE:
            self.score = None
            self.good_since = self.low_since = None
            self.good_count = self.low_count = 0
            if self.authorized:
                self.trip("雷达或定位反馈不足")
        elif self.authorized and now - self.last_acceptable > self.STALE:
            # Sparse bad scans can refresh last_valid without ever reaching
            # the consecutive-scan threshold. They cannot keep motion enabled.
            self.trip("雷达与地图持续不匹配")

    def observe(self, now, score):
        self.tick(now)
        if score is None:
            return
        if self.last_valid is None or now - self.last_valid > .45:
            self.good_since = self.low_since = None
            self.good_count = self.low_count = 0
        self.score = score
        self.last_valid = now
        if score < self.LOW:
            if self.low_since is None:
                self.low_since = now
            self.low_count += 1
            if self.low_count >= 4 and now - self.low_since >= .55:
                self.trip("雷达与地图严重错位")
        else:
            self.last_acceptable = now
            self.low_since = None
            self.low_count = 0
        if score >= self.GOOD:
            if self.good_since is None:
                self.good_since = now
            self.good_count += 1
            if self.good_count >= 5 and now - self.good_since >= 1. and (not self.locked or not self.latch):
                self.locked = False
                self.reason = ""
                self.authorized = True
        else:
            self.good_since = None
            self.good_count = 0

    def status(self):
        if self.locked:
            return "lost", self.reason
        if not self.authorized:
            return ("checking", "正在核对雷达与地图") if self.score is not None else ("waiting", "等待雷达、地图和初始定位")
        if self.score < self.GOOD:
            return "warning", "雷达匹配偏低"
        return "valid", "定位匹配"
