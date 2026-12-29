"""CHOMP smoothing. The search itself is written in Rust: see core/src."""
NAME = 'CHOMP smoothing'
ORDER = 4
ABOUT = 'Takes the A* route and pulls it straight like a rubber band while obstacles push it away.'
PARAMS = [
    {'key': 'open', 'label': 'Keep away from walls (m)', 'min': 0.2, 'max': 5, 'step': 0.1, 'default': 1.0, 'help': 'Beyond the safety distance, obstacles are felt up to this far.'},
    {'key': 'rounds', 'label': 'Rounds', 'min': 10, 'max': 600, 'step': 10, 'default': 150, 'help': 'More rounds give a smoother route.'},
]


def plan(space, start, goal, p):
    return space.find('chomp', start, goal, p)
