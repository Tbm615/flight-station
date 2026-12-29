"""A*. The search itself is written in Rust: see core/src."""
NAME = 'A*'
ORDER = 1
ABOUT = 'Shortest way through the 3D grid, bending away from obstacles where there is room. Always finds a way if there is one.'
PARAMS = [
    {'key': 'wide', 'label': 'Prefer open space', 'min': 0, 'max': 3, 'step': 0.1, 'default': 0.6, 'help': '0 is the shortest way. Higher values stay further from obstacles.'},
]


def plan(space, start, goal, p):
    return space.find('a_star', start, goal, p)
