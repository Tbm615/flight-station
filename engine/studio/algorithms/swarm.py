"""Particle swarm (PSO). The search itself is written in Rust: see core/src."""
NAME = 'Particle swarm (PSO)'
ORDER = 12
ABOUT = 'Many bent lines copy the best ideas from one another. Works where only a few obstacles are in the way, not in caves.'
PARAMS = [
    {'key': 'bends', 'label': 'Bends', 'min': 1, 'max': 15, 'step': 1, 'default': 5, 'help': 'More bends for more complicated worlds.'},
    {'key': 'size', 'label': 'Swarm size', 'min': 10, 'max': 300, 'step': 10, 'default': 60, 'help': ''},
    {'key': 'rounds', 'label': 'Rounds', 'min': 20, 'max': 1000, 'step': 20, 'default': 200, 'help': ''},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('swarm', start, goal, p)
