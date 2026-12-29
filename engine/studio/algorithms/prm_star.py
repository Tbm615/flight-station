"""PRM*. The search itself is written in Rust: see core/src."""
NAME = 'PRM*'
ORDER = 7
ABOUT = 'Spreads random places over the free space, links neighbours into a network and searches that.'
PARAMS = [
    {'key': 'samples', 'label': 'Samples', 'min': 1000, 'max': 30000, 'step': 1000, 'default': 8000, 'help': 'More samples give a shorter route and take longer.'},
    {'key': 'seed', 'label': 'Seed', 'min': 0, 'max': 99, 'step': 1, 'default': 1, 'help': 'Another number gives another route.'},
]


def plan(space, start, goal, p):
    return space.find('prm_star', start, goal, p)
