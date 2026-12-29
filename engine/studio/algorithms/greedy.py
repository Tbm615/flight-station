"""Greedy best-first. The search itself is written in Rust: see core/src."""
NAME = 'Greedy best-first'
ORDER = 10
ABOUT = 'Always runs towards the goal and never looks back. Finds a way quickly, but not a short one.'
PARAMS = []


def plan(space, start, goal, p):
    return space.find('greedy', start, goal, p)
