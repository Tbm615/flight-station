"""A planner of your own. Edit plan() and save: the app loads it again the next time it plans a route."""
import numpy as np

NAME = 'My planner'
ABOUT = 'One sentence that the app shows.'
PARAMS = [  # every line becomes a slider in the app; its value arrives as p['key']
    {'key': 'height', 'label': 'Fly over by (m)', 'min': 0, 'max': 10, 'step': 0.5, 'default': 3, 'help': ''},
]


def plan(space, start, goal, p):
    """Returns a list of points [x, y, z] (metres, Gazebo coordinates) from start to goal, or None when there is no way.

    space.distance(points)         distance to the nearest obstacle, for one point or an n x 3 array
    space.line_free(a, b, room)    does the straight line a-b stay at least `room` metres away from everything?
    space.shorten(route, room)     removes corners that are not needed
    space.find('a_star', a, b, p)  a route from one of the built-in planners
    space.d, space.lo, space.res   the distance grid: d[i, j, k] is at lo + res * (i, j, k)
    p['margin']                    the safety distance chosen in the app
    """
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    top = max(start[2], goal[2]) + p['height']
    return [start, np.array([start[0], start[1], top]), np.array([goal[0], goal[1], top]), goal]
