"""Exact ROS seconds/nanoseconds split from a simulator time in seconds."""


def split_time(seconds):
    if seconds < 0:
        raise ValueError('Simulation time must be nonnegative')
    return divmod(round(seconds * 1_000_000_000), 1_000_000_000)
