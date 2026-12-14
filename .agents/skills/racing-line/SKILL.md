---
name: racing-line
description: Compute and draw the fastest racing line on a Folkrace track world (bridge, underpass, pillars) with tools/make_track_map.py, and check in Webots that the robot can drive it.
---

# Racing line

For a newly drawn track the Track Studio (`1_launchers/10_track_studio.py`) does all of this with one button.

## Draw it

Run from the repo root, with any Track Studio world (`5_webots/simulation/my_project/worlds/<name>.wbt`):

```
python tools/make_track_map.py 5_webots/simulation/my_project/worlds/track_main.wbt --picture scratch/line_main.png
```

The lap goes the way our robot faces in the world file. A box counts as a row of circles. It writes the map `5_webots/optimization/ga_planner_optimizer/data/<name>_map.json` and the picture: walls (bridge walls dashed), pillars (circled), the line coloured by planned speed, and the start. Look at the picture before reporting.

The output gives the expected lap time against the middle of the track, and how far the middle of the car stays from walls and pillars. `BAD LINE` (exit 1, no map written) means the search failed: the line left the track, ran into a wall or turns tighter than the car can.

The expected lap time is a model, not a measured one.

## Settings

Options of the tool (`--help`): the gap to walls and to pillars, grip, motor and brake limits, top speed, tightest turn, and the size of the search. Pillars get more room than walls because the robot strays from the line and a pillar is easy to clip. A side of a pillar without that room is not tried.

## Drive it

A picture does not show that the line can be driven. This runs the robot without a map, with the line and the true position, and with the line and its own position, in background Webots:

```
python tools/run_webots_known_track_tests.py --world track_main --solo --runs 4 --duration 30
```

Compare lap times and the wall and pillar columns with the `today` case, and look at how much of the time the robot was on the line.

## How the robot uses the map

On the Pi the planner loads `track_map.json`, sent with `python tools/pi_connect.py --map <file>`. It searches its start place only while parked (`wait_at_start` in `brain/known_track.py`) and does not search again while driving.

The champion launchers (`1_launchers/1_champion_preview.py`, `2_fast_champion_drive.py`) load the map of the world they open, if there is one; `--no-map` drives without.

The line guides the normal planner: it is the reference the optimiser keeps to, inside the free corridor it sees live, so rivals and moved pillars are driven round and the shield still decides. `LINE_GUIDE` in `brain/planner_config.py` switches back to the separate follower, which takes over on a free line and hands back when blocked (`--set line_guide=0` in the runner).
