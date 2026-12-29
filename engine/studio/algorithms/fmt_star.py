"""FMT*. The search itself is written in Rust: see core/src."""
NAME = 'FMT*'
ORDER = 8
ABOUT = 'Random places like PRM*, but a single wave builds the tree. Good in large open worlds.'
PARAMS = [
    {'key': 'samples', 'label': 'Samples', 'min': 1000, 'max': 30000, 'step': 1000, 'default': 8000, 'help': 'More samples give a shorter route and take longer.'},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('fmt_star', start, goal, p)
