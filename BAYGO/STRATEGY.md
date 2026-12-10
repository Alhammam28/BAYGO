# BIOBUZZ strategy with BAYGO

Every number here comes from the Competition Manual (version TU12). Anything marked **(measure it)** can only be found on a real field.

![The field map and the two halves](docs/biobuzz_field_map.png)

## 1. The problem and the fix: two targets, so the field is split in two halves

- Each alliance has a HIVE with two CELLs:
  - **NEAR**: on the audience side, with its opening facing the audience. This is the **lower half** (y below 72).
  - **FAR**: on the far wall side, with its opening facing the far wall. This is the **upper half** (y above 72).
- From the lower half you can only score in NEAR, and from the upper half only in FAR.
- At any moment only one of the two is raised, and every TIP swaps them.
- So BAYGO picks the target from where the robot is:
  - Below the line: it aims at NEAR.
  - Above the line: it aims at FAR.
  - Around the line there is a band 4 in wide on each side (68 to 76). Inside it the target does not switch, so the turret does not jitter while you drive along the line.
- The screen tells you:
  - `READY`: the CELL of your half is raised, you are in front of it, and the distance is between 20 and 80 in.
  - `this CELL is DOWN - collect here, or go to the top half`: the CELL of your half is lowered. Collect balls, or go to the other half.
- The same in the auto and in TeleOp.

The settings are in `BaygoConfig.CONTROLS`:

| Setting | Default | What it does |
|---|---|---|
| `targetMode` | `FIELD_HALF` | `FIELD_HALF` by half, `UP_CELL` always the raised one, `NEAR_ONLY`, `FAR_ONLY` |
| `halfHysteresis` | 4 in | The width of the band around the line |
| `trackHiveState` | `true` | Keeps track of which CELL is raised (press X after every TIP). With `false` it aims at your half only |
| `shotDistance` and `shotSideways` | 36 and 9 in | The shooting spot in front of the CELL |

## 2. Points

| What | AUTO | TELEOP |
|---|---|---|
| LEAVE | 3 | - |
| PARK (part of the robot inside the LOADING ZONE) | 5 | 5 |
| HIVE TIP | 20 | 20 |
| Each ball left in a raised CELL at the end of the match | - | 2 |
| Bottom NECTAR Bonus: the lowest NECTAR of your color in a FLOWER | - | 5 |
| Each ball in a FLOWER you own (the highest NECTAR in it is your color) | - | 2 |
| Each ball in your GARDEN | - | 1 |

Ranking Points at regular events:

- **SWARM**: the alliance's LEAVE and PARK points add up to 16 or more.
  - If both robots LEAVE and PARK in the auto: $2 \times 3 + 2 \times 5 = 16$. So you can earn it in the auto.
  - If you miss it, PARK in TeleOp makes up for it.
- **POLLINATOR 1**: 4 TIPs. **POLLINATOR 2**: 7 TIPs.
- The TIP is the biggest score in the game and it brings the RPs, so the whole plan is built around it.

## 3. Facts from the manual that change the game

1. **3 NECTAR of your color start inside the raised CELL** (NEAR for red, FAR for blue). So the first TIP dumps 3 NECTAR along with the balls you shot.
2. **When the HIVE tips, the CELL empties.** Do not catch the balls while they fall, and do not wait under the HIVE for them (G409). Let them reach the floor, then collect them.
3. **After every TIP** the human player may bring in one NECTAR through the LOADING ZONE (G426 and G427). You have 5, and with 60 s left they bring in all the rest.
4. **At most 4 balls in the robot** (G407). The intake must stop at 4.
5. **NECTAR in a FLOWER only in the last 60 s** (G410). Before that, a MAJOR FOUL for each one.
6. **The FLOWER:** balls go in only from the top, and you may pull only POLLEN (not NECTAR) from the opening at the bottom (G418).
7. **Shoot only at the raised CELL** (G417), and do not hit the HIVE. If the HIVE is tipping, stop shooting until it settles, because shooting while it tips can spoil the TIP.
8. Do not control the other alliance's NECTAR (G408), do not keep more than 8 balls from the other alliance (G411), and do not PIN for more than 3 s (G421).
9. **In the auto, do not cross to the other alliance's side** (G402). Every BAYGO path is tested not to cross.
10. **The LOADING ZONE** is where the human player brings NECTAR in. Do not stop there in TeleOp except to PARK, because you block them.

## 4. The alliance plan: one robot in each half

One robot in the lower half plays NEAR, one robot in the upper half plays FAR, and neither crosses the line.

Since only one of the two CELLs is raised, there is always one robot shooting and one robot collecting:

1. Your CELL is raised: shoot until it tips.
2. The TIP lowers your CELL and dumps what was in it into your half **(expected, check it)**, and it raises your partner's CELL.
3. You collect (what was dumped, the FLOWER and the GARDEN) while your partner shoots.
4. Your partner's TIP raises your CELL again, and you shoot again.

Why this beats both robots chasing the raised CELL:

- No driving around the frame every time (3 to 4 s), and no traffic between the two robots.
- The turret always aims at the same CELL, so the shots are steadier.
- The waiting time is the collecting time, so no time is lost.

Where to collect (red; blue is the same turned 180 degrees):

| Half | CELL | Collect from |
|---|---|---|
| Lower | NEAR | The FLOWER on the alliance wall (0, 48), the GARDEN on the audience wall, and what NEAR dumps |
| Upper | FAR | The FLOWER on the far wall (48, 144), the NECTAR that comes into the LOADING ZONE after every TIP, and what FAR dumps |

![The alliance plan in the auto](docs/biobuzz_alliance_plan.png)

## 5. The auto (BIOBUZZ Auto)

| Routine | Start | What it does | When to use it |
|---|---|---|---|
| **CYCLE** | CELL_SIDE | Shoots the 4, pulls from the wall FLOWER, comes back to the same spot, waits for the partner's TIP, shoots again, then PARK in P1 | With a partner on SUPPORT |
| **SUPPORT** | OTHER_SIDE | Pulls from the far wall FLOWER, waits for the first TIP, shoots at FAR from there, then PARK in P2 | With a partner on CYCLE |
| **FULL** | Anywhere | Shoots, pulls, goes around to the other half and shoots, then PARK | Alone, or when the partner does not shoot |
| SHOOT_AND_PARK | Anywhere | Shoots, then PARK | |
| PARK_ONLY | Anywhere | LEAVE and PARK | |

- In the simulation, CYCLE with SUPPORT (with the worst case of 3.1 s per volley):
  - The TIPs come at about 4.9, 11.1 and 15.1 s.
  - CYCLE reaches the PARK at 19 s, and SUPPORT at 13.1 s.
- If every volley tips the HIVE: $3 \times 20 + 6 + 10 = 76$ points in the auto, SWARM is sure, and you have 3 of the 4 TIPs you need for POLLINATOR 1.
- P1 and P2 are the two halves of the LOADING ZONE, 4 in apart, so both robots park together.
- If your partner does not use BAYGO, give them these times:
  - Our first TIP comes at about 5 s.
  - They shoot at FAR after 8 s.
  - We shoot the second volley at 12 s, so they must be done before that.
- The times are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/biobuzz/BioBuzzAuto.java`:
  - `PARTNER_TIP_TIME` = 8 s.
  - `PARTNER_RAISES_CELL_TIME` = 12 s.
  - Tighten them once you measure the real times.

**(Measure it)** Are 4 balls (with the 3 NECTAR already inside the CELL) enough to tip it? If not, the plan changes: both robots shoot at the same CELL first.

## 6. TeleOp

- Each robot stays in its half, and the aim switches by itself with the half.
- The driver's cycle:
  1. Collect until you have 4 balls.
  2. Does the screen say `READY`? Shoot (RT on gamepad2).
  3. Does it say `CELL is DOWN`? Do not shoot. Keep collecting and wait for your partner's TIP.
  4. After every TIP (yours or your partner's) press **X**, so the library knows which CELL is raised.
- Button A takes you to the shooting spot in front of the raised CELL, and button B to the PARK.
- The human player brings NECTAR into the LOADING ZONE after every TIP, and the upper-half robot picks it up.
- If you do not want to press X: set `trackHiveState = false`. The aim still follows the half, but `READY` cannot know when the CELL is lowered.

**When your robot plays alone** (the partner does not shoot) it has to chase the raised CELL:

1. Shoot.
2. Press X.
3. Press A. The robot drives around the frame on your wall's side (3 to 4 s); keep the intake running on the way.

## 7. The last 60 seconds

- The human player brings in all the remaining NECTAR (G426), and you may put NECTAR in the FLOWERs (G410).
- The FLOWER:
  - The lowest NECTAR of your color in it: 5 points.
  - The highest NECTAR of your color: you own the FLOWER, and every ball in it is worth 2 points to you, even the ones the other alliance put there.
  - So put a late NECTAR on top of a FLOWER the other alliance filled, and take it from them.
- Balls left in a raised CELL: 2 points each. So the last volley is not wasted even if it does not tip.
- The GARDEN: 1 point per ball. Put the extra balls there at the end.
- PARK both robots in about the last 5 s (5 points each). The gamepads rumble with 30 s and 10 s left.
- **(Measure it)** How long does a full TIP cycle take? If it is under about 20 s, keep going for TIPs and leave the FLOWERs for the last 20 to 25 s.

## 8. Things to measure on the field

1. How many balls tip the raised CELL: the first time it holds 3 NECTAR, after that it is empty.
2. Where the balls fall after a TIP, and how far they roll.
3. The shot table from the Shot Tuner, at 4 to 6 distances.
4. The time to pull from under a FLOWER (`PICKUP_SECONDS`) and the feeding time (`FEED_SECONDS`).
5. Can the robot drive under the HIVE?
   - The frame is two triangles with a beam on top, and the lowered CELL hangs underneath.
   - If the robot fits, switching halves becomes much shorter.
   - For now BAYGO treats the whole frame area as closed, to be safe.
6. There are 4 AprilTags under each CELL. A camera can see a TIP by itself (without X) and correct the robot's position; `RobotVision` does this once the camera is calibrated (BAYGO 11 - Tag Calibration).
