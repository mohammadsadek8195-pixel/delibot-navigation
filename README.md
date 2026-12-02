# Delibot: A* Navigation

A waypoint navigation prototype from my autonomous waiter robot project. The Tkinter interface lets you place obstacles, save destinations and animate a route across a grid.

The planner uses four-neighbour A* with a Manhattan-distance heuristic. Orientation changes and movement instructions are printed during the animation.

## Run

Use Python 3 with Tkinter installed:

```bash
python navigation.py
```

Create waypoints on the grid, switch to obstacle mode to block cells, then choose a destination. Saved waypoints are stored in `waypoints.json` in the working directory.

## Scope

This is the grid-planning GUI. It does not drive motors or perform live mapping. Restaurant ordering and kitchen communication were separate prototypes and are outside this selected demo.
