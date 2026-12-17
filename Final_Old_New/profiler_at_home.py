# "Mom can we stop and get profiler?"
# "No we have profiler at home."
# Profiler at home:

_PROF_HEADER = ('+-----------+---+-------+------+-----------------------+-----------------------+\n'
                '|           |   |       |      |     DURATION (ms)     |     LATENCY (ms)      |\n'
                '| TASK NAME |PRI|PERIOD | RUNS +-------+-------+-------+-------+-------+-------+\n'
                '|           |   | (ms)  |      |  AVG  |  MAX  | STDEV |  AVG  |  MAX  | STDEV |\n'
                '+-----------+---+-------+------+-------+-------+-------+-------+-------+-------+\n')
_PROF_FOOTER = ('+-----------+---+-------+------+-------+-------+-------+-------+-------+-------+\n')
_PROF_COL_FORMATS = ('{:<11.11s}',  # Name
                     '{:3d}',       # Priority
                     '{:7.1f}',     # Period
                     '{:6d}',       # Runs
                     '{:7.3f}',     # Avg Duration
                     '{:7.3f}',     # Max Duration
                     '{:7.3f}',     # St.Dev Duration
                     '{:7.3f}',     # Avg Latency
                     '{:7.3f}',     # Max Latency
                     '{:7.3f}')     # St.Dev Latency
# Derive widths by formatting an empty string or zero for each column.
_PROF_COL_WIDTHS = tuple(len(fmt.format('' if 's' in fmt else 0))
                         for fmt in _PROF_COL_FORMATS)
_PROF_NOTES = ('\n'
               'Profile Info:\n'
               '  TASK NAME:  Truncates to 11 characters.\n'
               '  PRI:        Priority; higher runs first.\n'
               '  PERIOD:     Release interval in ms; blank = triggered, 0 = idle.\n'
               '  RUNS:       Actual task iterations since profile reset; blank = unprofiled.\n'
               '  DURATION:   Run time in ms; blank = unprofiled.\n'
               '  LATENCY:    Release-to-start delay in ms for triggered or periodic tasks;\n'
               '              blank = unprofiled or idle.\n'
               '\n'
               'Duration stats skip the first two periodic/idle runs after each profile reset.\n'
               'AVG = average; MAX = maximum; STDEV = sample standard deviation (Welford).\n'
               '\n')

def print_profile(task_list):
    print(_PROF_HEADER, end="")
    for pri in task_list.pri_list:
        for task in pri[2:]:
            for fmt, width, value in zip(_PROF_COL_FORMATS,
                                            _PROF_COL_WIDTHS,
                                            task.profile()):
                print("|", end="")
                if value is None:
                    print(' ' * width, end="")
                else:
                    print(fmt.format(value), end="")
            print('│\n', end="")
    print(_PROF_FOOTER + _PROF_NOTES, end="")