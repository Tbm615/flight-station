"""RRT-Connect. The search itself is written in Rust: see core/src."""
NAME = 'RRT-Connect'
ORDER = 5
ABOUT = 'Two random trees grow towards each other. Very fast, but the route is rarely the shortest.'
PARAMS = [
    {'key': 'reach', 'label': 'Branch length (m)', 'min': 0.5, 'max': 8, 'step': 0.5, 'default': 3, 'help': 'Use short branches in narrow places.'},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('rrt_connect', start, goal, p)
