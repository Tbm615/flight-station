"""Theta*. The search itself is written in Rust: see core/src."""
NAME = 'Theta*'
ORDER = 2
ABOUT = 'A* that may cut across cells at any angle. Fewer turns, so the drone flies faster.'
PARAMS = []


def plan(space, start, goal, p):
    return space.find('theta_star', start, goal, p)
