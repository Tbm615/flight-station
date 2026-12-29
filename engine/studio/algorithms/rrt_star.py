"""RRT*. The search itself is written in Rust: see core/src."""
NAME = 'RRT*'
ORDER = 6
ABOUT = 'A random tree that keeps reconnecting itself to get shorter. Every seed gives a different route.'
PARAMS = [
    {'key': 'samples', 'label': 'Samples', 'min': 1000, 'max': 30000, 'step': 1000, 'default': 8000, 'help': 'More samples give a shorter route and take longer.'},
    {'key': 'reach', 'label': 'Branch length (m)', 'min': 0.5, 'max': 8, 'step': 0.5, 'default': 3, 'help': 'Use short branches in narrow places.'},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('rrt_star', start, goal, p)
