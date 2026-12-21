"""Independent boundary expectations, including nanosecond carry."""
from clock_math import split_time

for value, expected in [(0., (0, 0)), (.1, (0, 100_000_000)),
                        (1.9999999999, (2, 0)), (12.345, (12, 345_000_000))]:
    assert split_time(value) == expected, (value, split_time(value), expected)
try:
    split_time(-.1)
    raise AssertionError('Negative time accepted')
except ValueError:
    pass
# Deliberately wrong old carry rule must disagree with the boundary oracle.
value = 1.9999999999
wrong = (int(value), int(round((value-int(value))*1e9)) % 1_000_000_000)
assert wrong != (2, 0)
print('CLOCK_BOUNDARIES_PASS; OLD_CARRY_MUTATION_REJECTED')
