# Errands and maps: plan

The robot runs errands to named places ("go to the kitchen", "get the pills") with Nav2,
and comes back to the person by UWB and follows them again. This file is the plan for
what is left. Branch: `feature/go-to-place`.

## How to resume

1. Read this file: **Status**, then the first phase that isn't done, then **Decisions**.
2. Build and test:
   `./scripts/build.sh && source install/setup.bash && colcon test --packages-select people_follower && colcon test-result`
3. Try it: `./scripts/demo_errand.sh` (the whole scenario), or `./scripts/launch_errands.sh`
   then `./scripts/go_to.sh --list` / `./scripts/go_to.sh --return kitchen`.
4. Code map:
   - `people_follower/places.py`: places file, rooms, routes through doorways.
   - `people_follower/errand_runner.py`: the errand node (GoToPlace action, /errand/request).
   - `people_follower/human_waypoints.py`: the simulated person (waypoint mode and places mode).
   - `config/places_<world>.yaml`, `config/routines_<world>.yaml`, `maps/<world>.yaml`.
   - `scripts/world_to_map.py`: maps drawn from the world file.
5. Gotchas:
   - `scripts/kill_sim.sh` kills every process whose command line contains "ros2 launch",
     "gz sim", "/opt/ros/jazzy/lib/" or this checkout's `install/`. Don't run it from a
     shell command that contains those strings: it kills that shell too.
   - A script started with `&` from a non-interactive shell ignores SIGINT. Stop it with
     SIGTERM to its process group.
   - Gazebo's GPU lidar sees the drawn shapes, not the collision boxes. The sofa is drawn
     about 0.16 m bigger than its box.

## Status

| Phase | What | State |
|---|---|---|
| 0 | Places, errands, return to the person, person routines, demo | Done (pushed, 2 commits) |
| 1 | SLAM map as the house map, with a keepout mask for what the lidar can't see | Done 2026-12-05: 30 tests pass; table top lethal in Nav2's costmap, doors open; errands to all 8 places arrive (0.06-0.17 m off); errand scenario passes |
| 2 | `scripts/map_house.sh`: the scripted SLAM drive as a repo tool | Done 2026-12-05: 100% map (2689 wall cells) in 750 s, all 8 places, none skipped |
| 3 | Nav2 tuning for TIAGo in the house | Done 2026-12-05: kitchen errand 44.8 / 47.6 / 43.9 s in the scenario; all 8 places arrive; remote -> dining room 30 s (was ~100 s) |
| 4 | Live-test the `tour`, `morning`, `day` routines and `person_go_to.sh` | Done 2026-12-05: all run to the end (`day`: a full lap); aliases work; closest to any wall or furniture 0.41 m. Fixed: `launch_person.sh` with no routine never started the person |
| 5 | Docs (guide section) and a PR to `main` | Guide section done (checked in Firefox); commit and PR still to do |
| 6 | YOLO object memory: the robot learns where objects are | Later |
| 7 | UWB through walls: the localizer under-reports its error (Julian's code) | Raise with Julian |

## Phase 1: SLAM map plus keepout mask

Why: the map Nav2 uses today is drawn from the world file. A real robot can't do that, and
the lidar sees drawn shapes that are bigger than the boxes. The clean SLAM run (2026-12-04)
gave a good map: 97% of its wall cells lie on the world's walls, against 37% from
`auto_map.sh` (`docs/slam_before_after.png`). But a floor-level lidar sees only table
legs, so Nav2 would plan under the dining table.

Steps:
1. Put the SLAM map in the repo as `maps/turtlebot4_house.{pgm,yaml}`. It replaces the
   world-file map. Its frame is the world frame (the robot started at the origin facing +x).
2. `scripts/world_to_map.py --keepout`: write `maps/<world>_keepout.{pgm,yaml}`, a Nav2
   keepout mask. Static boxes that the robot could hit (0.05 to 1.5 m up) are occupied;
   everything else is free (not unknown).
3. `tiago.launch.py`: when Nav2 runs and the world has a keepout mask, start a mask map
   server, `costmap_filter_info_server` and their lifecycle manager, and add Nav2's
   KeepoutFilter to both costmaps. Worlds without a mask are unchanged.
4. `errand_runner`: read the mask too. A spot to stop at must be free on the map and on
   the mask. Line of sight to the person uses the map only, since a table top doesn't
   block the view.
5. Tests:
   - The committed map lines up with the world (at least 90% of wall cells within 0.1 m).
   - The mask covers the dining table top.
   - Return-to-person spots are free on both.

Done when:
- The tests pass.
- Errands to all 8 places arrive.
- The errand scenario passes.
- The global costmap is lethal under the dining table top.

## Phase 2: `scripts/map_house.sh`

The scripted drive that made the good map, as a repo tool:
- SLAM only, no Nav2.
- Robot spawned at the origin facing +x, so the map frame is the world frame.
- Gazebo window closed after start-up; the person moved out of the house.
- Slow legs along the places roadmap, a slow full turn in each room, ending back at the start.
- Fix found in the first run: skip a waypoint it can't reach (it stopped 0.11 m short of
  (1.05, 1.47) by the sofa) instead of waiting forever.

Done when it rebuilds a map that scores at least 90%, with no help.

## Phase 3: Nav2 tuning

- Errands stalled 25 to 45 s leaving the living room. On the SLAM map the kitchen trip no
  longer stalls (45-48 s), but trips from the remote's spot (by the couch's south arm) did:
  remote -> dining room took 70-100 s, or Nav2 gave up.
- Tools (git-ignored, this machine): `log/nav_tuning/tools/nav_trip.sh <place> <run>` bags
  one errand with the sim up; `trip_report.py` lists the plan, the stalls, and what each
  stage of the velocity chain sent.
- Found and fixed (2026-12-05):
  1. The keepout mask held the couch's arms and back (and the TV, the headboard): boxes
     that don't reach the lidar's height but sit on ones that do. Grown by 0.35 m with no
     cost slope round them, they walled the robot in at the remote's spot.
     `world_to_map.py --keepout` now leaves out parts over a seen box.
  2. MPPI stood still for 40-50 s while running at its full 20 Hz: its best trajectory
     moved along the path but started late, every cycle. PathAlignCritic (weight 14)
     scored standing on the path's start best where the path turns sharply ahead. Weight
     5 in `config/tiago/nav2_overrides.yaml`: 32-34 s.
  - Ruled out by measurement: the local inflation slope (cost_scaling_factor 10) and the
    cost critic's weight (1.0) changed nothing.
- Done when the kitchen errand from the living room takes under 60 s in `demo_errand.sh`
  over 3 runs, and errands to all 8 places still arrive.
- Left over (see Open questions): bedroom -> remote takes 31-65 s when the person stands
  at their start spot (0, 1.0), 19-20 s when they're out of the way. Nav2 squeezes between
  them and the couch (a 0.74 m gap) with about 2 cm to spare, then pushes against them.

## Phase 4: live tests of the person

- Run the `tour`, `morning` and `day` routines and `person_go_to.sh` in the sim.
- Done when each runs to the end and the person never walks through furniture.
- Result (2026-12-05, `log/person_tests/tools/phase4_run.sh` + `person_check.py`, which
  streams the person's true pose from Gazebo): tour 173 s and 5/5 stops, morning 331 s and
  6/6, day a full lap in 302 s; `pills` and `sofa` arrive. The person's centre came no
  closer than 0.41 m to any wall or furniture (routes keep 0.45 m; their box is at most
  0.26 m from its centre to its edge).
- The person walks the places roadmap (straight legs through the doorways, from the world
  file), steered on their true Gazebo pose. No Nav2, map or lidar, and they don't know
  where the robot is: park the robot off their routes when testing.

## Phase 5: docs and PR

- Add an "Errands" section to `docs/guide.html`: the commands, the places file, how to add
  a place, how to make a map.
- Open a PR from `feature/go-to-place` to `main`.

## Phase 6: YOLO object memory (later)

- When the camera's detector sees an object from the places file (pill bottle, glass,
  remote), move that place with `Places.set_place`. Errands then go to where it was last
  seen.
- Needs: detections in the map frame (camera depth or the lidar), a spot to stand at
  facing the object, and a test.

## Phase 7: UWB through walls (with Julian)

- From the kitchen, the person's estimate was up to 3.3 m off while
  `/uwb/person_uncertainty` said 0.8 m.
- `errand_runner` copes: it moves estimates that land off the floor onto the nearest
  floor, re-aims only for shifts larger than twice the uncertainty, and hands over only
  on a reliable estimate. The localizer would be better fixed at the source.

## Decisions

- 2026-12-05: a no-go circle round the person in Nav2's
  costmaps. `person_keepout` replaces the mask's map server: it publishes the map's keepout
  mask plus, where UWB puts the person, a lethal core (no part of the robot within 0.5 m
  of their centre, so the centre stays 0.8 m away) and a fading cost ring 0.5 m wide.
  Nav2's KeepoutFilter takes graded values (tested: mask 50 gave a passable cost), so the
  ring gives MPPI a slope. The circle is off while UWB's uncertainty is over 0.4 m (a
  wrong circle could close a doorway), and the core shrinks so it never covers the robot.
  Bedroom -> remote with the person at (0, 1): Nav2 goes round the couch the other way,
  34.6 / 35.8 s, never closer than 1.41 m (it had pushed against them, 31-65 s). The
  keepout filter now runs with Nav2 on any map, with or without a static mask.

- 2026-12-05: MPPI's PathAlignCritic weight 14 -> 5 for TIAGo (see Phase 3), rather than
  switching it off (26 s, but it would lose the pull to stay on the planner's path) or
  changing the spot the robot stops at for the remote (the same pocket can come up
  anywhere).
- 2026-12-05: the keepout mask leaves out any part of a box over something the lidar
  sees, within a cell. The costmap inflates the seen box already, with a cost slope; the
  mask's cells are lethal with no slope, which MPPI can't work its way round.

- 2026-12-05: Phase 2 before Phase 1's final map. The first clean SLAM map never saw the
  pill bottle's spot (behind the bed from the bedroom spot), and it kept a one-cell ghost
  of the person where they stood at start-up. So `map_tour` visits every place, objects
  included, and `map_house.sh` moves the person out and then resets SLAM
  (`/slam_toolbox/reset`) before driving.
- 2026-12-05: the keepout mask holds only what the lidar can't see (boxes not reaching
  0.05-0.15 m up), grown by 0.35 m. Nav2 applies filters after inflation, so the mask
  must already allow for the robot's size. Walls stay out of it: they're on the SLAM map,
  inflated normally, and growing them would narrow the 0.9 m doorways.

- 2026-12-04: one places file per world: rooms, objects, aliases. YOLO can move places
  later.
- 2026-12-04: errands are separate from following. They pause the follower
  (`/uwb_follower/enable`), Nav2 drives, then the follower takes over again
  (`/uwb_follower/clear_trail` first).
- 2026-12-04: Nav2's map was drawn from the world file while SLAM with TIAGo failed.
  `auto_map.sh` maps with Nav2 exploring; its fast recovery spins are the likely cause
  (unverified).
- 2026-12-05: the house map becomes the SLAM map, and what the lidar can't see goes in a
  keepout mask. That's how a real install works: the robot maps the house, and someone
  marks the no-go areas. The world file stands in for that person in the sim.
- 2026-12-05: the keepout mask is TIAGo-only for now. TurtleBot 4 uses its own Nav2
  launch; add the mask there if the team still uses it.

## Open questions


- Add `ros-jazzy-ros2controlcli` to `package.xml`? `check_sim.sh` needs it. (Ask before
  adding a dependency.)
- Should `auto_map.sh` be replaced by `map_house.sh` for the houses, or kept for other
  worlds?
