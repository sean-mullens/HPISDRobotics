# Competition day: DEXI Phase 1 autonomous route

The route (Game Manual, Phase 1): take off from the Tower Helipad (1.45 m tall, no tag under it), fly over
tags ID 0 -> ID 6 in a straight line 59" (1.50 m) apart, show each tag's LED colour before reaching the next,
land on the bullseye at ID 6 with magenta already lit. Hands-off from ID 0 to the landing = full-route bonus.

The debug page **route** box says where it starts: `tower,0,1,2,3,4,5,6` (the default) takes off from the
tower. Without `tower` (e.g. `0,1`) it takes off from the floor for practice.

What the drone does on "Run route" with `tower` in the route:

0. **timing the arm** - props OFF for 4-10 s after Run route: it waits for PX4's 5 s height reset, then arms on cue so the
   liftoff misses the next one (Nov 9: a reset during liftoff = `fake_hgt` = safety kill). Log: `arming 4.2 s after PX4's height reset`.
1. **climb** - to 1.0 m above the helipad top (`TOWER_CLEAR_M`), steering on the rangefinder. It starts creeping forward at 0.7 m up.
   Crossing the edge costs 0.4-0.8 m of height PX4 doesn't notice (Nov 9 16:21 and 16:40), so it has to cross high.
2. **leave tower** - creeps forward at 0.2 m/s until the rangefinder reading jumps by about the tower height. Log: `off the tower: floor 1.xx m under`.
3. **leave tower: clearing the edge** - keeps going 0.5 m past the last helipad/frame reading, never descending. Peak is ~2.6 m over the floor.
4. **leave tower: PX4 settling** - drops to 1.5 m above the floor, then hovers still while PX4 adjusts its height to the floor, which reads 1.45 m further down (up to 10 s). Log: `tower left: ... PX4 settled - starting the route`.
5. **pass 0..5** - flies the tag line without stopping, 2.0 m above the floor (debug **height** slider). Each tag it sees
   re-aims the line; its colour lights as the drone passes over it. A tag passed 0.4 m with no fix: `passed tag N without a fix`,
   it goes back and centres on it the old way.
6. **seek / center 6** - stops and centres on the last tag only.
7. **descend** - flies down slowly at about 0.25 m/s, steering onto the last tag all the way. It pauses if the tag drifts more
   than 15 cm off centre, then hands over to PX4 Land at 0.15 m.

It lands by itself if it creeps 1.0 m without seeing the floor (`no floor under the rangefinder` - not on a tower, or the tower slider
wrong?), or if PX4 never settles (`PX4 height never settled`).

## Tonight: stand-in tower test (before the event)

1. The stand-in's top must be wider than the drone with room to spare, and the drone goes in the middle. The nearest edge
   must be the FRONT one (down the route): side edges at least 0.4 m away. Nov 9 16:40 sat 0.15 m from a side edge, went
   off the side, flew alongside the board and clipped it. If the rangefinder sees past the edge during the climb, PX4
   re-zeroes its height on the floor (19:14 flipped on a narrow box).
   Measure the stand-in's height and set the debug page **tower** slider to it. The slider resets to 1.20 (the stand-in) on every dashboard restart.
2. Drone on the stand-in, nose pointing down the route. Tag 0 on the floor ~1.5 m ahead (debug **tag 0** slider = the real distance).
3. Route box = `tower,0` (Enter): off the tower, over tag 0, land. Once that's clean, try `tower,0,1`. Run route.
4. Afterwards check `events.txt`. You want:
   - the `off the tower` line;
   - the `tower left` line, and how long the settling took;
   - no SAFETY lines.
5. In `ticks.csv`, `tower` goes 1 -> 0 at the edge, and `px4_agl` should match `agl_meas` within ~0.1 m after `tower left`.
6. Send Claude the flight folder if anything looks off - PX4's reaction to the 1.45 m step is the one thing
   the simulator can't prove.

## At the event, before the first match

- [ ] Measure on the real field and set on the debug page:
  - **tower** (helipad top above the floor);
  - **tag 0** (straight-line distance from the drone's spot on the helipad to the ID 0 tag);
  - sideways offset, if ID 0 isn't straight ahead of the helipad: there's no slider for this, so set `TAG0_SIDE_M` (+ = drone's right) at the top of `backend/flows/px4_raw_offboard.py` and restart.
- [ ] Measure the black square of a field tag. If it isn't 5" (0.127 m), tell Claude - `TAG_SIZE_M` scales every distance.
- [ ] Ask the head referee: if autonomy fails on the tower, may the pilot fly manually to ID 0 and start autonomy from there? Takeoff isn't scored, but confirm it keeps the full-route bonus.
- [ ] `EKF2_BARO_CTRL` = 0 (baro off). `events.txt` "estimator aiding" lines must NOT contain `baro_hgt`.
- [ ] RC kill switch OFF (channel 7), pilot holding the RC, kill procedure agreed.
- [ ] Dashboard restarted with the latest code: the debug page shows the **tower** slider.

## Every match

1. Power the drone, wait for the Pi, laptop on DEXI Wi-Fi, open the dashboard.
2. Check the debug page: route `tower,0,1,2,3,4,5,6`, **tower 1.45 - the slider starts at 1.20 (stand-in), set it every restart** (or your measured value), and tag 0 as measured. These reset on every restart.
3. Place the drone on the helipad, square to the tag line (within ~3 degrees - the side limit grows only 10 cm per metre).
4. Tower starts no longer need a power-cycle for PX4's ground height: they climb on the rangefinder. Wait for "PX4 pre-arm checks: pass", then press Run route at the match start (autonomous starts after 30 s need a referee told first).
5. Hands off. Kill only for a real safety problem - any touch costs the full-route bonus.

## If it refuses to take off

| Dashboard says | Do |
|---|---|
| `PX4's height is +X m sitting on the ground (should be ~0)` | floor takeoffs / hover test only (tower starts ignore it): power-cycle the drone (or QGC: reboot vehicle), wait for the dashboard to reconnect, retry. PX4's height drifts after landings; a fresh boot is ~0. Taking off anyway would make PX4 jump X m right after liftoff |

## If it lands early

| events.txt says | Means | Do |
|---|---|---|
| `no floor under the rangefinder after 1.0 m` | never saw the tower edge | `tower` in the route but no tower, tower slider wrong, or the helipad is wider than 1 m - raise `TOWER_EXIT_M` |
| `PX4 height never settled after the tower edge` | PX4 didn't adjust to the floor within 10 s | send the log; manual takeoff to ID 0 as plan B |
| `PX4 height ... off the rangefinder` | PX4's height estimate drifting | check `baro_hgt` isn't in aiding |
| `lost at tag N` / `lost sight of tag N` | tag left the camera | check placement and lighting; see the video |
| `Kill switch engaged` (PX4 says) | RC switch 7 on | flip it off |
