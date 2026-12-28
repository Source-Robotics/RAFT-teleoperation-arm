# The joints' mechanical stops

Each joint is zeroed by holding it against its mechanical stop (Calibrate page, step 1; [calibration.md](../calibration.md)).
The firmware knows how far each stop is from the standby pose: `kStopDeg` in
[`src/main/arm_design.h`](../../src/main/arm_design.h), in the CAD convention (0 in the standby pose, + as in the model).
These angles are the same on every RAFT. When a printed part changes a stop, measure the angle in the CAD, put the
picture here and change `kStopDeg`.

| Joint | At its stop (deg) | What stops it | Where the angle comes from |
|---|---:|---|---|
| J1 base | -97.49 | the Shoulder against the head of the M3 stop screw in the Electronics case, reached turning clockwise seen from above (+J1 turns counterclockwise) | CAD, 2026-12-01: [J1_stop.png](J1_stop.png) |
| J2 shoulder | -83.96 | the upper arm lying back | measured on the first arm, 2026-11-02 |
| J3 elbow | 92.81 | | measured on the first arm, 2026-11-02 |
| J4 | -158.56 | | measured on the first arm, 2026-11-02 |
| J5 | 119.72 | | measured on the first arm, 2026-11-02 |
| J6 | 149.37 | the handle's tab against the Wrist's M3 stop screw | measured on the first arm, 2026-11-02 |
| J7 trigger | 0.4 | the trigger's loop flush against the handle's face; it opens toward negative angles | CAD mesh sweep, 2026-12-01 |

## J1

![J1 stop in the CAD: 97.49 deg from the stop to the standby pose](J1_stop.png)

97.49 deg from the stop to the standby pose (the dash-dot line). The screw with the hexagon socket, bottom left, is the
stop screw. The Shoulder runs into the other side of its head too, at about +136.5 deg in the CAD. Zero J1 only at
-97.49 deg: the firmware knows that side.
