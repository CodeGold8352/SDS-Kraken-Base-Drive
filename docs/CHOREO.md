# Choreo + PathPlanner: how CODE Gold uses both

**PathPlanner is still our main auto tool.** Autos, named commands, event markers, and
on-the-fly pathfinding (hold right bumper) all stay in PathPlanner.

**Choreo is for the few paths where speed matters most.** Choreo solves for the fastest
path the robot can physically drive. PathPlanner can load those Choreo paths and run them
inside a normal PathPlanner auto, so there is only one path follower, one set of PID gains,
and one red-side flip to tune.

We don't need the ChoreoLib vendor library for this. PathPlannerLib reads Choreo's `.traj`
files directly from `src/main/deploy/choreo`.

## What's in the repo

| File | What it is |
|---|---|
| `src/main/deploy/choreo/CODE Gold.chor` | Choreo project: our robot's numbers (see "Measure these" below) |
| `src/main/deploy/choreo/CG Sample S-Curve.traj` | Sample path: S-curve from (2, 3) to (5, 5) on the blue side, heading held at 0°, capped at 2 m/s and 2.5 m/s² for first tests |
| `src/main/deploy/pathplanner/autos/Choreo S-Curve.auto` | PathPlanner auto (folder "Choreo") that turns vision on, then drives the sample |

The sample starts at the same spot as the Square Test, so holding right bumper
(drive-to-spot) lines the robot up for it too.

> **Press Generate once.** The sample's motion was made by a script (a smooth curve with
> speed and acceleration limits), not by Choreo's solver, because Choreo wasn't run when
> this was set up. Open the project in Choreo, select the sample, and press **Generate**.
> Choreo replaces it with a time-optimal version that obeys the same 2 m/s and 2.5 m/s²
> limits. Save, then commit the new `.traj`.

## Make a new Choreo path

1. Install Choreo **2026** from <https://choreo.autos/installation/>. It has to match our
   PathPlannerLib (2026.1.2). Newer Choreo versions may save files PathPlannerLib can't read.
2. In Choreo, **Open Project** and pick `src/main/deploy/choreo/CODE Gold.chor`.
   Don't make a new project: the robot numbers live in this one.
3. Add a path, place waypoints, and add constraints. Keep a **Max Velocity** limit on
   new paths until the robot is tuned.
4. Press **Generate**, then **Save**. Choreo writes `<path name>.traj` next to the `.chor`.
   That folder is already the deploy folder, so nothing needs to be copied.
5. Open PathPlanner. Choreo paths show up in the auto editor. Make a new auto, turn on
   its Choreo paths option, put it in the "Choreo" folder, and add the Choreo path plus any
   named commands. (One auto can use Choreo paths or PathPlanner paths, not both.)
6. Build and run **Simulate Robot Code**. Pick the auto from **Auto Mode** on the dashboard
   and watch it in AdvantageScope or the Field2d before touching the real robot.
7. Deploy. Choreo autos are in the same **Auto Mode** chooser as every other auto.

### Things that behave differently from PathPlanner paths
- **The robot must start where the path starts.** A Choreo path is pre-solved and can't
  re-plan from where the robot actually is. Our autos reset odometry to the path's start
  ("resetOdom": true), so place the robot carefully.
- **Changing robot numbers means re-generating.** If you edit the robot config in Choreo,
  re-generate every path so each `.traj` matches.
- **Event markers:** you can add markers in Choreo and give them a PathPlanner named command
  (like `Vision On`). Named commands still have to be registered in `RobotContainer` before
  the auto chooser is built.

## Measure these (Choreo is only as good as these numbers)

Choreo plans right up to the robot's limits, so wrong numbers make paths the robot can't
follow. Today's values came from our code; the ones marked ⚠ are estimates or old.

| Number | Now | Where it came from | How to get the real value |
|---|---|---|---|
| Mass ⚠ | 13.6 kg (30 lb) | `pathplanner/settings.json` | Weigh the robot **with battery and bumpers** |
| Moment of inertia ⚠ | 0.95 kg·m² | `settings.json` (an estimate) | See <https://choreo.autos/usage/estimating-moi/>, or SysId rotation test |
| Bumper size | 26 in long, 25 in wide | `settings.json` | Tape measure, outside of bumpers |
| Module positions | ±10.375 in, ±9.875 in | `TunerConstants.java` | Measure wheel centers from robot center |
| Wheel radius ⚠ | 2 in | `TunerConstants.java` | Worn treads shrink; drive a known distance and compare |
| Drive gearing | 6.027 : 1 | `TunerConstants.java` | Check the SDS module ratio |
| Motor max speed | 4640 RPM | 80% of the ~5800 RPM implied by `kSpeedAt12Volts` (5.12 m/s) | Choreo recommends ~80% of real top motor speed, leaving room to correct |
| Motor max torque ⚠ | 1.2 N·m | Not in our code: Kraken X60 at ~60 A (Choreo's "1.5 × 40 A breaker" rule) | Use the Kraken X60 torque curve at your current limit |
| Wheel friction (COF) ⚠ | 1.2 | `settings.json` | Lower it if wheels slip in auto |

When you change a number, change it in **both** Choreo and PathPlanner's settings so the two
tools agree, then re-generate every Choreo path.
