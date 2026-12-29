"""Potential field. The search itself is written in Rust: see core/src."""
NAME = 'Potential field'
ORDER = 11
ABOUT = 'The goal pulls, obstacles push. Simple and quick in the open, gets lost in caves and mazes.'
PARAMS = [
    {'key': 'push', 'label': 'Push of obstacles', 'min': 0.2, 'max': 4, 'step': 0.1, 'default': 1, 'help': 'Higher values keep further away and close narrow gaps.'},
    {'key': 'escapes', 'label': 'Escapes', 'min': 0, 'max': 200, 'step': 5, 'default': 40, 'help': 'How often it may wander off when it is stuck.'},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('potential_field', start, goal, p)
