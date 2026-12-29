"""Fast marching (FM²). The search itself is written in Rust: see core/src."""
NAME = 'Fast marching (FM²)'
ORDER = 3
ABOUT = 'A wave runs out from the goal, slower near obstacles. The route is smooth and stays in the middle of passages.'
PARAMS = [
    {'key': 'open', 'label': 'Keep away from walls (m)', 'min': 0.2, 'max': 5, 'step': 0.1, 'default': 1.5, 'help': 'Beyond the safety distance, obstacles are felt up to this far.'},
]


def plan(space, start, goal, p):
    return space.find('fast_marching', start, goal, p)
