"""Straight lines between the points, avoiding nothing."""
NAME = 'Straight line'
ORDER = 20
ABOUT = 'Joins your points with straight lines and avoids nothing. Use it to draw every leg yourself.'
AVOIDS = False
PARAMS = []


def plan(space, start, goal, p):
    return [start, goal]
