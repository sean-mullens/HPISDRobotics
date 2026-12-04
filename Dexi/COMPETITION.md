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
5. **pass 0..5** - flies the tag line without stopping, 1.5 m above the floor (debug **height** slider). Each tag it sees
   re-aims the line; its colour lights as the drone passes over it. A tag passed 0.4 m with no fix: `passed tag N without a fix`,
   it goes back and centres on it the old way.
6. **seek / center 6** - stops and centres on the last tag only.
7. **descend** - flies down slowly at about 0.25 m/s, steering onto the last tag all the way. It pauses if the tag drifts more
   than 15 cm off centre, then hands over to PX4 Land at 0.15 m.

It lands by itself if it creeps 1.0 m without seeing the floor (`no floor under the rangefinder` - not on a tower, or the tower slider
wrong?), or if PX4 never settles (`PX4 height never settled`).

## Mid-air start (pilot flies the takeoff)

Takeoff is the flaky part, so the pilot can fly it and hand over in the air:

1. Pilot takes off on RC in **Position or Altitude** mode (Nov 7 was flown in Altitude), flies off the tower and stops **past the helipad edge, over the floor**,
   between the tower and tag 0 or over tag 0. Any height from 0.5 to 2.6 m works. Nose pointing down the tag line, within ~15 deg (sim: 15 flies, 20 lands) - once it has fixed
   tags 0 and 1 it re-aims its safety envelope on the real line (log: `envelope re-aimed on the tag line: nose was X deg off it`).
   Hold the height steady for a second before pressing (Nov 7 replay: PX4's height only agrees with the rangefinder when
   it isn't climbing or descending).
2. The dashboard line under Fly route must say **mid-air start READY** (green; the button reads **Take over + fly**). Red
   `NOT ready: ...` says what's in the way (no rangefinder, outside 0.4-2.8 m, camera stalled) - Fly route then refuses without
   touching the mode, the pilot keeps it.
   Press **Take over + fly** (dashboard) or **Fly** (debug page). It never arms (already armed), switches to offboard, and holds still
   while it finds the floor on the rangefinder and climbs/descends to the route height (1.5 m). Log: `handover: ... PX4 settled after X s - route takes over`.
   Then it flies 0..6 and lands on 6 like a normal run.
3. Pilot hands off the sticks. **To take it back, move the flight-mode switch to a DIFFERENT position** (Altitude -> Position):
   PX4 only acts on a switch change, and sticks alone don't override offboard (`COM_RC_OVERRIDE` = 1, no `MAN_OVERRIDE_SPD` in
   this firmware). Switch (ch 6) = Stabilized / Altitude / Position - no offboard slot, only Fly route engages it.
   Autonomy stops with `pilot/PX4 left offboard - autonomy stopped` and sends nothing else. If the Pi's stream dies,
   PX4 drops to Position mode after 1 s (`COM_OF_LOSS_T` 1.0, `COM_OBL_RC_ACT` 0) - the pilot has it.
   events.txt shows the handover as `flight mode: altitude` -> `flight mode: offboard`.

Don't hand over while still above the helipad: the rangefinder reads its top as the floor, and at the edge PX4's height
goes 1.45 m off, so it safety-lands (sim). If PX4's height never settles in 10 s: `handover: PX4 height never settled` -> it lands.

## Tonight: stand-in tower test (before the event)

1. The stand-in's top must be wider than the drone with room to spare, and the drone goes in the middle. The nearest edge
   must be the FRONT one (down the route): side edges at least 0.4 m away. Nov 9 16:40 sat 0.15 m from a side edge, went
   off the side, flew alongside the board and clipped it. If the rangefinder sees past the edge during the climb, PX4
   re-zeroes its height on the floor (19:14 flipped on a narrow box).
   Measure the stand-in's height and set the debug page **tower** slider to it. The drone remembers it (`~/dexi_tuning.json` on the Pi) until you change it.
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
- [ ] Latest code on the drone: `./update.sh` on DEXI Wi-Fi (restarts the onboard brain), then `./watch.sh`: the debug page shows the **tower** slider. The brain flies on the Pi now - no laptop `python3 main.py` (a second one blocks flight).

## Every match

1. Power the drone, wait for the Pi, laptop on DEXI Wi-Fi, run `./watch.sh` (opens the dashboard; the brain already runs on the drone).
2. Check the debug page: route `tower,0,1,2,3,4,5,6`, **tower 1.45** (or your measured value), and tag 0 as measured. The drone remembers these across restarts (`~/dexi_tuning.json` on the Pi) - still glance at them, a practice value sticks too.
3. Place the drone on the helipad, square to the tag line (within ~3 degrees - the side limit grows only 10 cm per metre).
4. Tower starts no longer need a power-cycle for PX4's ground height: they climb on the rangefinder. Wait for "PX4 pre-arm checks: pass", then press Run route at the match start (autonomous starts after 30 s need a referee told first).
5. Hands off. Kill only for a real safety problem - any touch costs the full-route bonus.
   Wi-Fi dropping after Run route doesn't matter: the route runs on the drone, `watch.sh` reconnects by itself. Dashboard buttons (Land, KILL ALL) need the link - **the RC kill switch is the kill**.
6. After the match: Ctrl-C `watch.sh` - it pulls the flight folder off the drone into `backend/flight_logs`.

## If it refuses to take off

| Dashboard says | Do |
|---|---|
| *(no longer a refusal, Dec 4)* `PX4's height is +X m sitting on the ground - expect a ~X m PX4 height reset` | just a note: it takes off anyway, wherever it was powered on. PX4 snaps its height onto the rangefinder just after liftoff and the code follows it - look for `re-anchored` right after liftoff |

## If it lands early

| events.txt says | Means | Do |
|---|---|---|
| `no floor under the rangefinder after 1.0 m` | never saw the tower edge | `tower` in the route but no tower, tower slider wrong, or the helipad is wider than 1 m - raise `TOWER_EXIT_M` |
| `PX4 height never settled after the tower edge` | PX4 didn't adjust to the floor within 10 s | send the log; manual takeoff to ID 0 as plan B |
| `PX4 height ... off the rangefinder` | PX4's height estimate drifting | check `baro_hgt` isn't in aiding |
| `lost at tag N` / `lost sight of tag N` | tag left the camera | check placement and lighting; see the video |
| `Kill switch engaged` (PX4 says) | RC switch 7 on | flip it off |
| `PX4 can't see the drone move: tag N slid X m` | the drone slid sideways and PX4's flow sensor missed it | fly over the game mat or the tape-line floor, not plain cardboard or plain floor (see below) |
| `tag N not in view 0.8 m up` | the drone slid off the tag right after liftoff, or the tag isn't under it | same: textured floor. Put the tag under the camera, not under a leg |

## What worked, what didn't (every flight log, Nov 24)

Flew well:
- **Nov 14 16:28**: full tower route, 0 -> 6, landed itself. Over the **printed game mat**.
- **Nov 11 (4 flights), Nov 12 16:44**: tower start, passed tag 1, normal landings. **Dark floor with white tape lines.**
- **Hovers Nov 2 17:29, 17:30, 18:10, 18:15, 18:18 and Nov 3 16:05**: settled over tag 0. Cardboard on the **tape-line floor**, ~1.4 m up.

Failed the same way: **Nov 23 12:26 and 20:01, plain brown cardboard on the plain blue floor.** The flow sensor
(what tells PX4 it's moving sideways) needs texture under it. Over plain cardboard it read ~0 while the drone
slid 0.5 m (12:26) or slid clean off the tag in the first half metre (20:01, the video shows it). PX4 thought it
was still, so nothing steered it back. Earlier failures (Nov 12: the drone's own shadow on the mat; Nov 13: grey foam mats) were the same thing.

Not the cause: PX4 params (the same since Nov 13), the slow climb (normal: PX4 slows down as it nears the target height), the code's hover logic.

Rule: **only fly over the game mat or the tape-line floor, and light it well.** Practise the real thing (`tower,0,...,6` over the game mat), like Nov 14 16:28.
