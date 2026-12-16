"""A subscription that has a publisher but gets no message (run 20261216_134751).

In that run, drone_frames and slam_to_px4 were matched to MAVROS's
/drone/mavros/local_position/pose (`ros2 topic info -v` listed them), both ran (they answered
`ros2 param get`), and a new node with the very same subscription got the messages at once. The
two nodes got none for 10 minutes, so the drone sat on its dock with no word in any log. The
next run, with the same code, was fine: a race at startup, below this project's code (ROS 2 /
Fast DDS). Its cause is not known.

SilentTopic says when this happens, so it is never silent again, and the node then makes the
subscription again (a new reader is matched afresh; whether that clears the fault is not yet
seen in a run).
"""


class SilentTopic:
    """Feed it each message (got) and ask it (check) now and then."""

    def __init__(self, start_s, limit_s=10.0, repeat_s=30.0):
        self.start = float(start_s)
        self.limit = float(limit_s)
        self.repeat = float(repeat_s)
        self.received = False
        self.last_alarm = None

    def got(self):
        self.received = True

    def check(self, now_s, publishers):
        """True when it is time to say so (and to make the subscription again): no message
        yet, a publisher there, for limit_s; then again every repeat_s."""
        if self.received or publishers <= 0 or now_s - self.start < self.limit:
            return False
        if self.last_alarm is not None and now_s - self.last_alarm < self.repeat:
            return False
        self.last_alarm = now_s
        return True
