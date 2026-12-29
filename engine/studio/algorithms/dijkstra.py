"""Dijkstra. The search itself is written in Rust: see core/src."""
NAME = 'Dijkstra'
ORDER = 9
ABOUT = 'Same result as A* without guessing where the goal is, so it looks at far more cells. Useful for comparison.'
PARAMS = [
    {'key': 'wide', 'label': 'Prefer open space', 'min': 0, 'max': 3, 'step': 0.1, 'default': 0.6, 'help': '0 is the shortest way. Higher values stay further from obstacles.'},
]


def plan(space, start, goal, p):
    return space.find('dijkstra', start, goal, p)
