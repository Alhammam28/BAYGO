![BAYGO by BAYMAX Robotics Team](docs/baygo_banner.png)

# BAYGO 2.6 (alpha)

The FTC library of **BAYMAX Robotics Team** (FTC #38501, Misrata, Libya · [baymaxftc.com](https://baymaxftc.com)). Call the function you need, give it only what it needs to know, and it does the rest. The idea is the same as Pedro Pathing, but BAYGO is written from scratch and comes with everything for the **BIOBUZZ 2026-2027** season.

[Home](../README.md) · [BIOBUZZ strategy](STRATEGY.md) · [Download the dashboard app](../../../releases/latest) · [Robot settings: BaygoConfig.java](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/BaygoConfig.java)

## Contents

1. [Quick start](#1-quick-start)
2. [Robot configuration (BAYMAX R2)](#2-robot-configuration-baymax-r2)
3. [Motors, gearboxes and servos](#3-motors-gearboxes-and-servos)
4. [Zero and travel limits (BAYGO 14)](#4-zero-and-travel-limits-baygo-14)
5. [Mechanisms and PIDF](#5-mechanisms-and-pidf)
6. [Paths and autonomous](#6-paths-and-autonomous)
7. [TeleOp](#7-teleop)
8. [Spot Lock: go there and hold](#8-spot-lock-go-there-and-hold)
9. [BAYMAX mode](#9-baymax-mode)
10. [BAYGO Dashboard](#10-baygo-dashboard)
11. [Windows app](#11-windows-app)
12. [Tuning OpModes, in order](#12-tuning-opmodes-in-order)
13. [Safety and reliability](#13-safety-and-reliability)
14. [The BIOBUZZ season model](#14-the-biobuzz-season-model)
15. [Team identity](#15-team-identity)
16. [Tests](#16-tests)
17. [Status and known limits](#17-status-and-known-limits)
18. [Changelog](#18-changelog)

## 1. Quick start

```java
BaygoRobot robot = BaygoConfig.createRobot(hardwareMap, Alliance.RED);

// every loop:
robot.update();
Pose pose = robot.getPose();                 // x, y in inches and the heading
double distance = robot.distanceToHive();    // shooter to the opening of the raised CELL
double turret = robot.turretAngleToHive();   // how far to turn the turret (radians)
double rpm = robot.flywheelSpeedForShot();   // flywheel speed for this distance (from the shot table)
robot.drive(gamepad1, gamepad2);             // every driving feature in one line (with the Spot Lock buttons)
robot.addTelemetry(telemetry);               // everything on the Driver Station
```

**Use BAYGO in another FTC project:**

1. Copy the `BAYGO` folder to the root of your project.
2. In `settings.gradle`: `include ':BAYGO'`
3. In `TeamCode/build.gradle`, inside `dependencies`: `implementation project(':BAYGO')`
4. Copy `BaygoConfig.java` from this repository as a start, then change the names and values to your robot.

## 2. Robot configuration (BAYMAX R2)

Made from R2's CAD (the motors, the servo and the Pinpoint that are really on the robot):

![Hub wiring](docs/baymax_r2_wiring.png)

- The file is `TeamCode/src/main/res/xml/baymax_r2.xml`. It is built into the app, so it shows up in the Driver Station by itself.
  - Configure Robot → choose **BAYMAX R2** → Activate.
  - Or copy it to the robot: `adb push baymax_r2.xml /sdcard/FIRST/`
- Every hardware name is in one place: `BaygoConfig.Names`.
- Run **BAYGO 0 - Hardware Check** first. It lists any missing part, runs each motor on its own, moves the gate and shows the Pinpoint.
- If your Expansion Hub address is not 2, change it in the file or from the Driver Station.
- Every setting lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/BaygoConfig.java`; a missing part is skipped, so the app never crashes for it.

## 3. Motors, gearboxes and servos

Pick the motor, gearbox or servo in a config (in code or on the dashboard) and BAYGO works out the encoder ticks, the top speed, a starting kV, the torque at the output and, for servos, the whole travel and pulse range. `CUSTOM` keeps the numbers you typed.

```java
// Turret: a 1620 rpm motor with a 14T pinion on a 139T ring (turret turns per motor turn = 14 / 139)
.model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0)          // Turret.Config: 1030.6 ticks per turret turn

// Slide: a 312 rpm motor on a 1.5 in spool, positions in inches
.spool(MotorModel.GOBILDA_312_RPM, 1, 1.5)                  // PositionMechanism.Config

// Arm in degrees: a Core Hex straight on the arm
.degrees(MotorModel.REV_CORE_HEX, 1)                        // PositionMechanism.Config: 0.8 ticks per degree

// Intake or shooter: the ticks and a starting kV (1 / free speed)
.model(MotorModel.GOBILDA_1150_RPM, 1)                      // VelocityMechanism.Config

// Flywheel and drivetrain
.model(MotorModel.GOBILDA_6000_RPM)                         // Flywheel.Config
.motors(MotorModel.GOBILDA_435_RPM, 104 / 25.4, 1)          // MecanumConstants: 104 mm wheels, 93.3 in/s free speed

// Servo in degrees, using the model's whole travel
new ServoMechanism.Config().servo("wrist").model(ServoModel.AXON_MINI_PLUS).limits(-90, 120)
```

- The second number is always the gearing **after** the motor's own gearbox, as output turns per motor turn (14T driving 139T: `14.0 / 139.0`; direct drive: `1`).
- Change `motorModel` or `gearRatio` on the dashboard and the ticks follow on the next loop.
- The dashboard lists the models by short names ("goBILDA 435 rpm (13.7:1)", "REV HD Hex 20:1 (UltraPlanetary)", "Axon MINI+"); the code and the saved values use the enum names.

**Hardware tab:** every registered part with what its motor and gearing mean (ticks, top speed, torque at the output, limits), next to the whole catalog with a brand filter (All, goBILDA, REV, Axon). Register a part with `BaygoDashboard.part("Turret", BaygoConfig.TURRET)`; every BAYGO mechanism config can describe itself.

![Hardware tab](docs/baygo_hardware.png)

### goBILDA Yellow Jacket motors

The 5203 and 5204 series are the same motor with a 24 mm or an 80 mm shaft: 28 encoder ticks per motor turn times the gear ratio (12 V, makers' specs from gobilda.com).

| Ratio | Free speed | Ticks per output turn | Stall torque | Enum |
|---|---|---|---|---|
| 1:1 | 6000 rpm | 28 | 1.47 kg cm (0.144 N m) | `GOBILDA_6000_RPM` |
| 3.7:1 | 1620 rpm | 103.8 | 5.4 kg cm (0.530 N m) | `GOBILDA_1620_RPM` |
| 5.2:1 | 1150 rpm | 145.1 | 7.9 kg cm (0.775 N m) | `GOBILDA_1150_RPM` |
| 13.7:1 | 435 rpm | 384.5 | 18.7 kg cm (1.834 N m) | `GOBILDA_435_RPM` |
| 19.2:1 | 312 rpm | 537.7 | 24.3 kg cm (2.383 N m) | `GOBILDA_312_RPM` |
| 26.9:1 | 223 rpm | 751.8 | 38.0 kg cm (3.727 N m) | `GOBILDA_223_RPM` |
| 50.9:1 | 117 rpm | 1425.1 | 68.4 kg cm (6.708 N m) | `GOBILDA_117_RPM` |
| 71.2:1 | 84 rpm | 1993.6 | 93.6 kg cm (9.179 N m) | `GOBILDA_84_RPM` |
| 99.5:1 | 60 rpm | 2786.2 | 133.2 kg cm (13.062 N m) | `GOBILDA_60_RPM` |
| 139:1 | 43 rpm | 3895.9 | 185 kg cm (18.142 N m) | `GOBILDA_43_RPM` |
| 188:1 | 30 rpm | 5281.1 | 250 kg cm (24.517 N m) | `GOBILDA_30_RPM` |

### REV motors and gearboxes

- **HD Hex Motor** (REV-41-1291): 6000 rpm, 0.105 N m, 28 ticks per motor turn.
- **UltraPlanetary** cartridges are sold as 3:1, 4:1 and 5:1, but the real ratios are 84:29, 76:21 and 68:13. BAYGO uses the real ratios, for up to three stacked cartridges. Torques are the motor torque times the ratio, before gearbox losses.
- **HD Hex with the spur gearbox**: 20:1 is 300 rpm and 560 ticks per turn (`REV_HD_HEX_SPUR_20`), 40:1 is 150 rpm and 1120 ticks (`REV_HD_HEX_SPUR_40`).
- **Core Hex Motor** (REV-41-1300): 125 rpm, 288 ticks per output turn, 3.2 N m (`REV_CORE_HEX`).

| Sold as | Cartridges | Real ratio | Free speed | Ticks per output turn | Stall torque | Enum |
|---|---|---|---|---|---|---|
| bare | none | 1 : 1 | 6000 rpm | 28.0 | 0.105 N m | `REV_HD_HEX` |
| 3:1 | 3:1 | 2.90 : 1 | 2071 rpm | 81.1 | 0.30 N m | `REV_HD_HEX_3` |
| 4:1 | 4:1 | 3.62 : 1 | 1658 rpm | 101.3 | 0.38 N m | `REV_HD_HEX_4` |
| 5:1 | 5:1 | 5.23 : 1 | 1147 rpm | 146.5 | 0.55 N m | `REV_HD_HEX_5` |
| 9:1 | 3:1 + 3:1 | 8.39 : 1 | 715 rpm | 234.9 | 0.88 N m | `REV_HD_HEX_9` |
| 12:1 | 3:1 + 4:1 | 10.48 : 1 | 572 rpm | 293.5 | 1.10 N m | `REV_HD_HEX_12` |
| 15:1 | 3:1 + 5:1 | 15.15 : 1 | 396 rpm | 424.2 | 1.59 N m | `REV_HD_HEX_15` |
| 16:1 | 4:1 + 4:1 | 13.10 : 1 | 458 rpm | 366.7 | 1.38 N m | `REV_HD_HEX_16` |
| 20:1 | 4:1 + 5:1 | 18.93 : 1 | 317 rpm | 530.1 | 1.99 N m | `REV_HD_HEX_20` |
| 25:1 | 5:1 + 5:1 | 27.36 : 1 | 219 rpm | 766.1 | 2.87 N m | `REV_HD_HEX_25` |
| 27:1 | 3:1 + 3:1 + 3:1 | 24.30 : 1 | 247 rpm | 680.5 | 2.55 N m | `REV_HD_HEX_27` |
| 36:1 | 3:1 + 3:1 + 4:1 | 30.36 : 1 | 198 rpm | 850.2 | 3.19 N m | `REV_HD_HEX_36` |
| 45:1 | 3:1 + 3:1 + 5:1 | 43.89 : 1 | 137 rpm | 1228.8 | 4.61 N m | `REV_HD_HEX_45` |
| 48:1 | 3:1 + 4:1 + 4:1 | 37.94 : 1 | 158 rpm | 1062.3 | 3.98 N m | `REV_HD_HEX_48` |
| 60:1 | 3:1 + 4:1 + 5:1 | 54.83 : 1 | 109 rpm | 1535.3 | 5.76 N m | `REV_HD_HEX_60` |
| 64:1 | 4:1 + 4:1 + 4:1 | 47.40 : 1 | 127 rpm | 1327.2 | 4.98 N m | `REV_HD_HEX_64` |
| 75:1 | 3:1 + 5:1 + 5:1 | 79.25 : 1 | 76 rpm | 2219.1 | 8.32 N m | `REV_HD_HEX_75` |
| 80:1 | 4:1 + 4:1 + 5:1 | 68.51 : 1 | 88 rpm | 1918.3 | 7.19 N m | `REV_HD_HEX_80` |
| 100:1 | 4:1 + 5:1 + 5:1 | 99.02 : 1 | 61 rpm | 2772.6 | 10.40 N m | `REV_HD_HEX_100` |
| 125:1 | 5:1 + 5:1 + 5:1 | 143.12 : 1 | 42 rpm | 4007.3 | 15.03 N m | `REV_HD_HEX_125` |

### Servos

At 6 V, over a 500 to 2500 us pulse range. The hub's default range is 600 to 2400 us, which loses part of the travel, so `ServoMechanism` sets the model's range on the servo.

| Servo | Travel | Speed (no load) | Stall torque | Enum |
|---|---|---|---|---|
| goBILDA 2000 Series Dual Mode, Torque (25-2) | 300 deg | 0.20 s / 60 deg | 21.6 kg cm | `GOBILDA_TORQUE` |
| goBILDA 2000 Series Dual Mode, Speed (25-3) | 300 deg | 0.09 s / 60 deg | 9.3 kg cm | `GOBILDA_SPEED` |
| goBILDA 2000 Series Dual Mode, Super Speed (25-4) | 300 deg | 0.043 s / 60 deg | 4.7 kg cm | `GOBILDA_SUPER_SPEED` |
| REV Smart Robot Servo V2, Balanced | 270 deg | 0.14 s / 60 deg | 13.5 kg cm | `REV_SMART_SERVO` |
| REV Smart Robot Servo V2, UltraSpeed | 270 deg | 0.043 s / 60 deg | 5.6 kg cm | `REV_SMART_SERVO_ULTRASPEED` |
| Axon MICRO+ | 355 deg | 0.075 s / 60 deg | 7.8 kg cm | `AXON_MICRO_PLUS` |
| Axon MINI+ | 355 deg | 0.090 s / 60 deg | 25 kg cm | `AXON_MINI_PLUS` |
| Axon MAX+ | 355 deg | 0.115 s / 60 deg | 34 kg cm | `AXON_MAX_PLUS` |

- Axon servos come with up to 355 degrees; if you set a smaller range with the Axon programmer, set `rangeDegrees` to what you programmed (or use `CUSTOM`).
- `ServoMechanism` works in degrees: `setAngle(30)`, limits, an optional top speed for smooth moves (`maxSpeed`, degrees per second) and two servos on one joint (`servo1`, `servo2`, each can be reversed).

## 4. Zero and travel limits (BAYGO 14)

Set the zero and the ends of travel on the robot itself and save them there. For the turret: free it, turn it by hand all the way right and press save, then all the way left and press save, then point it forward and set the zero.

1. Run **BAYGO 14 - Zero & Limits** (group BAYGO Tuning). The D-pad picks what to calibrate: Turret, Slide (when its motors are in the configuration) or the shooter's Gate servo.
2. **X** frees it: the motors coast, so you can move it by hand.
3. Turn it all the way right and press **RB**, then all the way left and press **LB**.
4. Point it forward and press **A** (zero here).
5. Press **Y** to check: it moves to each end and back (**B** stops it).

![Zero & Limits](docs/baygo_zero_limits.png)

| gamepad1 | What it does |
|---|---|
| D-pad left / right | The next thing to calibrate (Turret, Slide, Gate) |
| X | Free (motors coast, move it by hand) / hold |
| Left stick | Move it with the motor or the servo (inside the limits; the gate anywhere) |
| RB | This end is the RIGHT end (turret, clockwise), the TOP (slide) or OPEN (gate) |
| LB | This end is the LEFT end (turret), the BOTTOM (slide) or CLOSED (gate) |
| A | Zero here: the turret points forward, the slide is all the way down |
| Y | Check the travel: each end and back. B stops it |
| BACK | Back to the values in the code (start over) |

- Each mark is saved on the robot at once (`/sdcard/FIRST/baygo/tuning.properties`), so it is still there after a restart. The marks are the config values themselves (Turret `minAngle` and `maxAngle`, Slide `min` and `max`, Shooter `gateOpen` and `gateClosed`), so they also show on the Tuning tab.
- The ends are kept in order whichever you mark first, and the order of zero and ends does not matter: ends you marked stay at the same places on the robot when you set the zero afterwards. Limits that come from the code are counted from the zero, so a new zero does not change their numbers.
- The same buttons are on the dashboard's Live tab while the OpMode runs ("BAYGO 14 - Zero & Limits buttons"), so a team mate can press them while you hold the mechanism.
- The slide: X, push it all the way down and press A (zero), pull it to the top and press RB.
- The gate servo: move it with the left stick, RB marks open and LB marks closed.

In code, every `Calibratable` mechanism (`Turret`, `PositionMechanism`, `ServoMechanism`) does the same:

```java
turret.setFree(true);          // coasts: turn it by hand
turret.setLimitHere(false);    // far right: the lower limit (clockwise is negative)
turret.setLimitHere(true);     // far left: the upper limit
turret.zeroHere();             // pointing forward: this is 0
BaygoDashboard.tuning().saveIds("Turret/minAngle", "Turret/maxAngle");   // saved on the robot (throws IOException)
```

**Keep in mind:** the zero of a motor encoder lives in the hub. It survives between OpModes, but not a hub power cycle. BIOBUZZ Auto, the drawn autos and the Shot Tuner reset the turret encoder at INIT, so the turret must point forward when you press INIT (or run BAYGO 14 again after a power cycle and before TeleOp).

## 5. Mechanisms and PIDF

Every mechanism takes up to 4 motors, each with its own direction. Flip a direction on the dashboard while the robot runs (`<group>/motors/motorN/reversed`), or type a new motor name there (`motors/motorN/name`) and it is used from the next INIT.

| Kind | For | Class | What it has |
|---|---|---|---|
| Position | slide, lift, arm, climber | `PositionMechanism` | PIDF + kG for gravity (slide, or arm with the cosine) + kV, kA and kS + motion profile + limits + homing + stall protection |
| Velocity | shooter, intake, kicker | `VelocityMechanism` | POWER or VELOCITY: kS + kV + kA + PID on the RPM, battery compensation, unjamming |
| Flywheel and turret | R2 | `Flywheel` and `Turret` | Velocity control for the flywheel, angle control with limits for the turret, more than one motor each |
| Servo | wrist, gate, claw | `ServoMechanism` | Degrees, the model's whole travel, limits, smooth moves, two servos on one joint |
| Drivetrain | the Follower | `FollowerConstants` | translational, heading, drive and lock PIDF, plus a **fine PIDF** (two stages, like Pedro's secondary PIDF) |

```java
public static final PositionMechanism.Config LIFT = new PositionMechanism.Config()
        .motor("liftLeft", DcMotorSimple.Direction.FORWARD)
        .motor("liftRight", DcMotorSimple.Direction.REVERSE)   // mounted mirrored
        .spool(MotorModel.GOBILDA_312_RPM, 1, 1.5)             // 312 rpm motor, 1.5 in spool: units are inches
        .limits(0, 30)
        .pidf(0.15, 0, 0.008, 0.03)
        .elevator(0.1)                                         // kG: the power that holds it up
        .profile(30, 120);                                     // in/s and in/s^2

PositionMechanism lift = new PositionMechanism(hardwareMap, LIFT);   // in the auto: (hardwareMap, LIFT, true) with the slide down
lift.hold();                                                         // in start(): hold where it is (the count goes on from the auto)
lift.setTarget(20);                                                  // and every loop: lift.update();
```

- On R2: `BaygoConfig.INTAKE` and `BaygoConfig.KICKER` (POWER as before; switch them to VELOCITY on the dashboard), and `BaygoConfig.SLIDE` ready in case you add a slide.
- **BAYGO 13 - Mechanism Tuner:** pick the mechanism with the D-pad; A moves it between two targets while you watch the graph on the dashboard (`tune/...`).
  - X checks the direction of each motor on its own, and Y flips the reversed one and saves it.
  - RB auto-tunes: kG and kS and then P and D (relay) for a slide, kV and kS for the intake and the kicker. The values show up as suggestions on the dashboard.
- **BAYGO 1 - Motor Directions:** RB checks each drive wheel on its own with the Pinpoint, and LB flips the wrong ones and saves them. The wheel directions (`Drive/...Direction`) change while the robot runs.
- **Protection:** when the motors push hard for a whole second without getting closer to the target (stuck, or two motors fighting each other), they switch off instead of burning, and a message says why.
- A full example: **BAYGO Example Mechanisms** (a lift with two motors, an intake with two motors, a shooter with two motors and an Axon MINI+ wrist in degrees).
- In the simulation:
  - The slide reaches 20 in in 1.2 s with a 0.2 in overshoot, and holds.
  - The shooter is back to speed 0.06 s after a ball, at the same speed on 11 V and 13.5 V.
  - Auto-tuning finds kG and kV within 1%, and the direction check finds the reversed motor.
  - Fine PIDF for the drivetrain: the end of a path stops within 0.14 in instead of 0.55 in.

## 6. Paths and autonomous

### Following paths

| Pedro Pathing | BAYGO |
|---|---|
| Bezier paths and PathChain | Yes, with `PathBuilder` continuing from the last point by itself |
| Heading: constant, linear, tangent | Yes, plus `facingPoint` (faces a point while driving) and `piecewise` |
| Callbacks | `atT`, `afterSeconds`, `whenNear` |
| holdPoint, turnTo, turn | Yes |
| Path constraints | tolerance, timeout and braking for each path |
| Predictive braking / Foresight | Braking from the measured speed, and slowing down before sharp corners by itself |
| Localizers | Pinpoint, three dead wheels, two dead wheels with the IMU, OTOS |
| Mirroring | `mirrorX`, `mirrorY` and `rotate180`, with alliances handled for you |
| TeleOp drive | field-centric, heading hold, snap, aim and driving to a point by itself |
| Visualizer | Draw the path and drag the points; the real Follower drives it with your values, with field warnings and Java code |

Only in BAYGO:

- Spot Lock buttons in TeleOp, an acceleration limit, and every button can be changed from the dashboard.
- Stuck detection: when the robot hits something or gets pinned, the plan goes on instead of hanging.
- The BIOBUZZ field model, the shot math with motion compensation, a turret and a flywheel.
- Actions for the auto (`sequence`, `parallel`, `race`), a selection menu and a match timer.
- Aiming by field half at the CELL that faces you, with a band that stops the turret from jittering.
- Paths around the HIVE: `robot.goTo(...)` and the A and B buttons in TeleOp find a way around the HIVE frame; in the Visualizer, **Route around HIVE** replaces the selected segment with a safe route.

### BIOBUZZ Auto

At INIT, choose on gamepad1:

- X: the alliance.
- D-pad right and left: the start position.
- D-pad up and down: the routine.
- The bumpers: the delay.

| Routine | What it does |
|---|---|
| FULL | Alone: shoots the 4 pre-loads (TIP), pulls POLLEN from a FLOWER, shoots at the other CELL, then PARK |
| CYCLE | With a partner, from CELL_SIDE: shoots, pulls from the wall FLOWER, comes back and shoots again after the partner's TIP. Stays in its half |
| SUPPORT | With a partner, from OTHER_SIDE: pulls from the far wall FLOWER, waits for the first TIP and shoots at the other CELL from there |
| SHOOT_AND_PARK | Shoots, then PARK |
| PARK_ONLY | LEAVE and PARK |

- The best alliance plan is CYCLE from CELL_SIDE with the partner on SUPPORT from OTHER_SIDE. In the simulation that is 3 TIPs before 16 s, and both robots PARK together in the two halves of the LOADING ZONE.
- With less than 4 s left, the robot drops what it is doing and goes to PARK.
- The steps of every routine are in `BioBuzzAutoPlan` (in the library); the auto and the Auto Planner read the same steps.
- The pickup and PARK spots are in `BioBuzz.SPOTS` (group **Spots** on the dashboard).
- In the simulation, the driving in FULL takes 11.8 to 15.6 s, which leaves 14 to 18 s for shooting and pickups.
- Ready-made paths (`BioBuzzPaths`): start → shoot → pull POLLEN from a FLOWER or the GARDEN → shoot at the other CELL → PARK. They all go around the HIVE base and stay in your half, so there is no contact with the other alliance in the auto.

### Drawn autos, markers and actions

- In the Visualizer, each segment can have:
  - **+ marker:** something that happens while driving, at a point t of the segment (spin up, intake on or off, HIVE tipped).
  - **+ action:** something that happens after the segment (SHOOT, PICKUP, WAIT, WAIT UNTIL, ...).
- Everything is simulated in real time and shows on the timeline.
- **Copy auto OpMode** gives a complete class for `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/drawn/`. It runs with the same steps as BIOBUZZ Auto, X at INIT switches the alliance, and it has the park safety. Example: `drawn/ExampleDrawnAuto.java`.

![A drawn auto with markers and actions](docs/baygo_visualizer_auto.png)

## 7. TeleOp

**BIOBUZZ TeleOp RED / BLUE** goes on from the position and the HIVE state the auto left.

| gamepad1 | What it does |
|---|---|
| Sticks | Field-centric driving. "Forward" is away from you, for either alliance |
| RB (hold) | Slow mode |
| A | Drives itself to the best shooting spot in front of the raised CELL and holds there |
| B | Drives itself to the LOADING ZONE (PARK) and holds there |
| R3 | Holds right here |
| The same spot button again | Gives the control back (while holding, the sticks do not move the base) |
| X | The HIVE tipped: aim at the other CELL |
| Y | Points the front of the robot at the HIVE (if you do not use the turret) |
| D-pad | Holds the heading at 0, 90, 180 or 270 degrees |
| START / OPTIONS | "Forward" becomes the way the robot faces now |
| BACK | Switches between field-centric and robot-centric |
| L3 | BAYMAX chip: HEALTHCARE or KARATE (see [BAYMAX mode](#9-baymax-mode)) |

| gamepad2 (`BaygoConfig.OPERATOR`) | What it does |
|---|---|
| A | Flywheel on or off (the speed follows the distance by itself) |
| RT | Shoot: starts when everything is ready and goes on with the volley while you hold it |
| Y | Auto-fire: shoots by itself as soon as it is ready |
| LT / LB | Intake / intake in reverse |
| X | The HIVE tipped |

Every button can be changed in `BaygoConfig.CONTROLS` or on the dashboard.

- The turret follows the HIVE all the time and makes up for the robot's motion, so you can shoot while driving.
- `ShotReadiness` says ready only when the flywheel is at speed, the turret is on target, the robot is slow, the distance is in range and the CELL is raised. When it is not ready, it says why.
- Both gamepads rumble when the shot is ready. The light of a PS4 or PS5 gamepad: green ready, yellow getting ready, red you cannot score from here.
- The gamepads rumble with 30 s and 10 s left.
- The heading hold fights shoves.
- The screen says "READY", or where to go to be able to shoot.

### AprilTags

- A camera named **Webcam 1** (optional). `RobotVision`:
  - corrects the odometry from the CELL tags (30 to 45);
  - finds which CELL is raised from the height of the tags, so it sees a TIP even when nobody pressed X.
- It does not correct while the robot is fast (above 30 in/s), and it ignores far, weak and strange tags.
- Measure where the camera is (group **Camera**) and run **BAYGO 11 - Tag Calibration** once.

## 8. Spot Lock: go there and hold

Press a button: the robot drives itself to the spot with the right heading, and when it gets there it **holds like a rock**. If another robot pushes it, it comes back to the same point. Press the same button again and you have the control back.

- While it drives there or holds, the sticks do not move the base. Every other button still works: shooting, the intake, the flywheel, auto-fire and HIVE tipped.
- Another spot button goes straight to its spot.
- If the way is blocked (a robot in front), it holds where it is and tries again after a second.
- The gamepad rumbles when it locks, the Driver Station shows the state, and the dashboard draws the spot: yellow driving there, green holding, red blocked.

![Spot Lock](docs/baygo_spot_lock.png)

| Button (default) | Spot |
|---|---|
| gamepad1 A | The shooting spot in front of the CELL that counts |
| gamepad1 B | PARK in the LOADING ZONE |
| gamepad1 R3 (press the right stick) | Hold right here, for example against defense while you shoot |
| gamepad1 L3 | The wall FLOWER (off by default: turn it on if you want it, and move the BAYMAX chip to another button with `Controls/chipButton`) |

Everything can be changed in `BaygoConfig.CONTROLS`, or on the dashboard (Tuning → `Controls/lock`) while the robot runs:

| Setting | What it does | Default |
|---|---|---|
| `slot1` to `slot4` | `enabled`, `gamepad` (1 or 2), `button` and `spot`: SHOOTING, PARK, WALL_FLOWER, FAR_FLOWER, HERE or FIXED (with `x`, `y` and `heading` written for red) | The table above |
| `maxSpeed` | Top speed on the way (in/s). 0 = full | 60 |
| `acceleration` | Acceleration limit (in/s^2). 0 = none | 150 |
| `deceleration` | How hard it brakes onto the spot (in/s^2). 0 = the Follower's settings | 0 |
| `lockWithin` | From how far the lock takes over for the rest (in) | 3 |
| `avoidHive` | Goes around the HIVE base | true |
| `sticksCancel` | The sticks cancel too (if you want that) | false |
| `retryAfter` | When blocked, try again after this many seconds (0 = hold where it is) | 1 |
| `lockOnArrival` | Holds when it gets there (false = gives you the sticks back) | true |
| `rumble` | Rumble when it locks | true |
| `newAngle` | When a robot blocks the way, the next try goes around it (see BAYMAX mode) | true |
| `teachButton` | Hold it and press a spot button: that spot becomes here (see below) | LB |

- A button for a fixed spot: `.fixedSpotButton(4, 2, GamepadButton.DPAD_UP, 30, 100, 90)` makes gamepad2 D-pad up go to (30, 100) facing 90 degrees.
- The holding strength is in the **Follower** group: `lockTranslational` and `lockHeading` (PIDF with an I term, so it comes back to the point under a steady push) and `lockMaxPower`.
- The other driver buttons (X, Y, RB, BACK, START and the D-pad) can be changed in `Controls`, and the gamepad2 buttons in the **Operator** group (`BaygoConfig.OPERATOR`).
- When two buttons have the same job, the Driver Station warns **Button clash**, and the spot button wins.
- In code: `robot.lockHere()`, `robot.goToAndLock(pose)` and `robot.releaseSpot()`. In the auto: `follower.lock(pose)`, and `PathBuilder.maxAcceleration(...)` for any path.
- In the simulation it drives to a spot 28 in away, turns 90 degrees and holds in under 2 s, about 0.2 in off. A robot pushing with 30% of its power for 3 s moves it only 0.6 in (the plain hold: 1.7 in).
- In the **Practice** tab of the Windows app the buttons are the same: 1 = A, 2 = B, 6 = R3, and 5 (or K) = L3.

### Teach a spot on the field

- Stop the robot where you want it, with the heading you want, then **hold LB and press the spot button** (A, B, R3 or L3). That button now goes to this place (FIXED), and the gamepad rumbles to confirm.
- It is saved on the robot by itself (`tuning.properties`), without saving any other change you did not save.
- It is written for red, so a spot taught on blue works for both alliances.
- In Practice: hold LB (or **T** on the keyboard) and press the spot button. There it is not saved by itself: press Save on the Tuning tab.

### BAYGO 12 - Auto-Tune Lock

- Rocks the robot forward and back a little, then turns it right and left a little (under 2 in and a few degrees), and works out the holding values for your robot.
- **A** starts it (5 to 15 s), **B** stops it. The values show up on the dashboard (Suggestions): Apply, then Save on robot.
- **X** holds the robot with the current values: push it by hand and feel the difference; the Driver Station shows how far it moved.
- The method: a relay test, then `kP = 0.5 Ku`, `kI = kP / (3 Tu)` and `kD = kP Tu / 4` (with an upper bound in case the measurement looks wrong).
- In the simulation, on 5 different robot models, it finished in 4 to 7 s, and a 30% push moved the robot 0.15 to 0.35 in instead of 0.5 to 1.1 in with the default values.

### A defense robot in Practice

- Tick **Defense robot**: a robot from the other alliance comes at you, pushes for 3 s, backs off for 1.5 s and comes back. It goes around the HIVE and stays on the field.
- Practice holding the shooting spot (A) while it pushes. The HUD shows the farthest you were moved while holding (under 1 in with the default values).

## 9. BAYMAX mode

Our team is named after **Baymax** from Big Hero 6, so BAYGO has a Baymax inside: he watches over the robot and takes care of it the way he takes care of Hiro.

| From the film | In BAYGO |
|---|---|
| "Hello. I am Baymax, your personal healthcare companion." | `robot.baymax()` watches the battery, the odometry, the loop, the buttons and the Spot Lock, and you add your mechanisms in one line |
| "Ow!" | As soon as something jams or stalls (a jam, a stall, an odometry jump, a robot blocking the way, someone shoving you off your spot), he logs an **Ow!** with the time, on the dashboard and the Driver Station |
| "On a scale of 1 to 10, how would you rate your pain?" | A pain scale for the robot from 0 to 10, and every problem comes with a **diagnosis and a treatment** |
| "Low battery." | When the battery drops under 9 V while the robot drives, TeleOp power is eased a little so the hubs do not brown out (they need 8 V or more), and it comes back slowly when the battery recovers |
| Tadashi's green chip and Hiro's red chip | **L3** switches the chip: **HEALTHCARE** (normal driving) or **KARATE** for defense: a stronger direct stick, turning at full speed, and the **karate stance**: let go of the sticks and the robot plants itself and pushes back when shoved; move a stick and it drives again |
| "Look for a new angle." (Tadashi) | When a robot blocks the way to a Spot Lock, the next try steps to the side and goes around it: on the wider side, away from the wall and the HIVE |
| Fist bump: "Ba-la-la-la-la" | The gamepad does a fist bump (a bump, then 5 shakes) when the auto finishes early, when it locks in the PARK, and in the Self Test when you press A |
| "I am satisfied with my care." | A dashboard button: the past Ows no longer count, and if the robot is healthy he answers with a fist bump |

```java
robot.baymax().watch("Intake", shooter.getIntake());           // an Ow with every jam
robot.baymax().watch("Slide", slide);                          // an Ow with every stall
robot.baymax().watchMotors("Flywheel", flywheel.getMotors());  // a motor missing from the configuration
robot.baymax().addCheckup(telemetry);                          // init_loop: Hello..., the pain scale and every problem
robot.addTelemetry(telemetry);                                 // has a BAYMAX line
FistBump.play(gamepad1, gamepad2);                             // Ba-la-la-la-la
```

**On the dashboard:**

- Baymax's face in the top bar: asleep when the connection is lost, blinking when connected, in pain with every Ow, sleepy eyes when the battery is low, and the red armor with KARATE. Next to it: the pain number and the chip color.
- Click it to open the BAYMAX panel: the pain scale, the diagnosis and treatment, the Ows, and the **Scan** and **I am satisfied with my care** buttons.
- The robot on the field has Baymax's face (looking where it goes), with a red armor ring in KARATE.
- Practice: **L3** or **K** switches the chip, with a chip tile and a pain tile, and the laptop gamepad rumbles like the robot's (when the browser supports it).
- Secrets: type **ow**, **mochi** or **tadashi** anywhere on the dashboard, or click Baymax's face 5 times in a row.

![BAYMAX](docs/baygo_baymax.png)

![The karate stance](docs/baygo_karate.png)

**Settings** are all on the dashboard: `Controls/baymax` (personality, Ow rumble, low battery care: `tiredVolts` and `tiredPower`), `Controls/karate` (stick, turning, stance), `Controls/chipButton` and `Controls/lock/newAngle`.

**In the simulation:**

- A robot shoving for 1.5 s: with HEALTHCARE ours slides 18 in; in the karate stance it comes back to its place (0.5 in).
- If it was still sliding when you let go of the stick, it settles after 0.9 s and stays within an inch.
- Half stick: KARATE drives 22 in/s instead of 8.
- A robot standing in the way: with new angle it reached the spot and locked after 5.8 s; without it, it stayed blocked.

## 10. BAYGO Dashboard

![BAYGO Dashboard](docs/baygo_dashboard.png)

1. Connect the laptop or the phone to the robot's Wi-Fi.
2. Open **http://192.168.43.1:8099**. It starts with the robot app, even without an OpMode.

The whole interface is in English. The tabs:

### Live

- **Tuning:** every PID and setting, in sections: Drive and localization, Driver controls, Mechanisms, Shooting, Autonomous, Vision and Simulation. In each group the group's own values come first (motor model, gearing, limits), then each part under its title (`motors / motor1`, `pidf`).
  - A change applies to the robot **at once**, while it runs.
  - Values marked **INIT** are read when the OpMode starts.
  - **Save on robot** keeps the values on the robot (`/sdcard/FIRST/baygo/tuning.properties`), so they come back after a restart.
  - **Copy Java** gives lines to paste into `BaygoConfig`.
  - **↺** puts a value back to the code's value, and **Forget saved** deletes what was saved.
  - **Profiles** keep every value under a name (competition, practice, ...) and bring them back with one click.
- **OpMode buttons:** an OpMode can put buttons on the page (BAYGO 14 does: "right end here", "zero here", ...). A press reaches the OpMode on its next loop. The buttons go away when the next OpMode starts.
- **Field:** the official BIOBUZZ map from above (Competition Manual, figure 9-17), with the robot, the path, the raised CELL and the aim line (green = ready).
  - The map matches BAYGO's coordinates: the inside of the walls is 0 to 144 in, and the FLOWERs, the LOADING ZONEs and the HIVE sit where the code has them.
  - The file is `BAYGO/src/main/resources/com/baymax/baygo/dashboard/web/fields/biobuzz.webp`. For another season, put its map there and use `FieldShape.image(...)`.
  - Click anywhere on the field to copy `Pose.degrees(x, y, 0)`.
- **Graph:** click any number in Telemetry to graph it, or use the ready buttons (Follower, Speed, Flywheel, Turret and Loop). The robot keeps the last 30 s, so the graph is complete even if you open the page late.
- **Telemetry and Log:** every value, the OpMode name and state, and the loop speed in Hz.
- **Suggestions and checklists:** auto-tune results come as **Suggested values** cards (current value, new value and why, with **Apply** or Apply all, then **Save on robot**), and the Self Test shows its PASS / WARN / FAIL list.

![Suggested values and the Self Test](docs/baygo_live_autotune.png)

### Auto Planner

![Auto Planner](docs/baygo_auto_planner.png)

- Runs **the same steps** as BIOBUZZ Auto (`BioBuzzAutoPlan`) on the real Follower with a simulated robot, so the path drawn is the path the robot drives.
- It opens empty, with no path. Choose a BAYMAX routine (with the partner's plan and the start position) and the path appears; press **Play** and both robots move in time, with the raised CELL switching after each TIP.
- **Timeline:** every step (drive, shoot, pickup, wait, park) with its time, the TIPs and the park safety line. Drag on it to go to any moment.
- **Points and warnings:** it counts TIP, LEAVE and PARK points and warns when:
  - the two robots collide (with the real 18 in square and heading): a red circle on the field and a red band on the timeline;
  - a shot goes at a lowered CELL, a robot crosses into the other half (G402), or a robot will not make the PARK.
- **Drag the white circles** to move the pickup, PARK and shooting spots. The **Spots** and **Controls** values change on the Tuning tab, and the real auto uses them.
- On the robot, the planner waits until the OpMode stops, so it never slows the loop.
- `?t=12` in the address opens it at second 12.

### Visualizer

![Visualizer](docs/baygo_visualizer.png)

- Draw your path on the season map:
  - **Double-click** on the field adds a line to that point.
  - **Drag** any point: the start, the ends and the control points (Bezier with up to 8).
  - **Scroll** over an end point to turn the robot's heading there by 5 degrees.
  - **Delete** removes the selected segment.
- Each segment has a heading rule: Linear (turns to an angle), Tangent, Reverse, Constant, Face a point.
- **Better than Pedro:** the real Follower drives the path with your `BaygoConfig` values, so you see the real time (each segment with its own time), the largest error and exactly where it stops, with the robot's outline every half second.
- **Field warnings:** hitting the HIVE frame, leaving the field, or crossing into the other half (G402), with a red circle where it happens.
- Ready places: the start positions, Shot 1 and 2, the pickup spots and the PARK slots.
- **Copy Java** gives `PathBuilder` code to paste. The tests compile this code and check that it builds exactly the same path.
- **Copy auto OpMode**, markers and actions: see [Drawn autos](#drawn-autos-markers-and-actions). **Route around HIVE** replaces the selected segment with a safe route. **Match log** draws where the robot really drove in a recorded match on top of your drawing.
- **Save file / Open file** keep the path in a `.baygo.json` file, and the page remembers the last path.

![Route around the HIVE](docs/baygo_visualizer_route.png)

### Logs (the black box)

- Every OpMode run is recorded by itself, 25 times a second: every value, the path and the log lines. The files are in `/sdcard/FIRST/baygo/logs` (`.baygolog`), and the last 40 are kept.
- Choose a match and the robot drives on the field exactly as it did, with the values graphed on the timeline and every value at any moment.
- Play and speed, **Download**, and **Open file** for a log from another device.

![Logs](docs/baygo_logs.png)

### Practice (Windows app)

- A gamepad on the laptop (or the keyboard) drives a simulated R2 with the same code as the real `BaygoRobot.drive`.
- The field looks like the other tabs, and the stick follows the screen: W or the stick up moves the robot up the screen, A left and D right, for red and blue.
- **Driver's view** (optional, off): turns the field so your alliance wall is at the bottom, and the stick drives as it does at the Driver Station.
- The walls and the HIVE base stop the robot, so it cannot leave the field or drive through the HIVE.
- When you let go of the turning stick, the robot brakes the turn and holds the heading (`turnBrake` in the Follower group; it works on the real robot too).
- Shooting, pulling from the FLOWER, TIPs and a two-minute match, and every round is recorded in Logs.
- **Defense robot** (optional): a defense robot that comes to push you, to practice holding.
- **Challenges** with a leaderboard: choose one, type the driver's name and press Start. Each challenge has fixed conditions, so results from different drivers and days compare:

| Challenge | Goal | Time | Winner |
|---|---|---|---|
| Score 3 | Score the 3 balls you start with | 60 s | fastest |
| Load and score 3 | Start empty, load 3 at a FLOWER or your LOADING ZONE, score them | 90 s | fastest |
| Park | Stop within 2 in of your PARK spot (where B goes) | 30 s | fastest |
| Most in 60 s | Score as many balls as you can | 60 s | most balls |
| Hold the spot | A defense robot pushes: stay within 3 in of the shooting spot | 30 s | most seconds |

  Every board keeps its top 10 on the laptop (`%APPDATA%\BAYGO\challenges.json`); **Clear** empties one board.

![Practice](docs/baygo_practice.png)

### Hardware

The robot's parts and the motor, gearbox and servo catalog: see [Motors, gearboxes and servos](#3-motors-gearboxes-and-servos).

**Battery book:** number your batteries (a label on each) and choose the one in the robot on the Hardware tab or with **gamepad1 Y during INIT** (BIOBUZZ Auto and TeleOp). For every run it keeps the voltage at the start, the lowest under load and the voltage at the end, and says for each battery:

- **OK** (ready), **CHARGE** (its last run ended under 12.6 V) or **WEAK** (it fell under 9 V, or it drops 0.7 V more than it used to or than your best battery: old cells or a loose connector);
- the numbers are in the **Batteries** group and the runs in `batteries.json` next to the saved values.

### Tests

- **Test log:** every run that follows paths becomes a numbered test (test 1, 2, 3...) with the Tuning values changed since the test before, and how every path ended: the end error, the heading error, the time, and whether it settled, gave up or got stuck. The best test of each OpMode gets a star; **Restore** puts its values back (then Save on robot). Kept in `tests.json`.
- **Precision:** after every autonomous run, how far from each point the robot stopped, green inside the tolerance and red outside it, and every point's history run after run. Name your chains to keep each point's history: `follower.pathBuilder()...name("first shot").build()`. The tolerance is in the **Precision** group. The tuning OpModes (`BAYGO n - ...`) are not counted.
- **Summary for judges:** one printable page (`/summary`) with what the software does, its safety features, the robot's parts, the best tests, the precision, the batteries and the practice bests. Print it or save it as PDF for the engineering portfolio.

![Tests tab: three simulated autos with the gains changed between them](docs/baygo_tests.png)

### In your code

```java
BaygoDashboard.put("intake/balls", count);                                   // any value
BaygoDashboard.draw("target", FieldShape.circle(x, y, 2).fill("#22c55e"));   // draw on the field
BaygoDashboard.tune("Arm", "BaygoConfig.ARM", BaygoConfig.ARM);             // any settings class becomes tunable
BaygoDashboard.section("Mechanisms", "Arm", "Wrist");                         // a heading over these groups
BaygoDashboard.part("Arm", BaygoConfig.ARM);                                  // a card on the Hardware tab
BaygoDashboard.action("Arm", "Arm: zero here", "It is all the way down now"); // a button on the page

String pressed = BaygoDashboard.takeAction();                                  // in the loop: the button pressed, or null
```

- `@Tune(min, max, step, help, degrees, live)` on any field gives it limits or help, or shows it in degrees.
- `BaygoRobot.update()` and the `Shooter` publish their values by themselves.
- To switch the dashboard off: `BaygoDashboardSetup.ENABLED = false`.

## 11. Windows app

- Download `BAYGO_Dashboard_App.zip` from [Releases](../../../releases/latest), unzip it anywhere and run `BAYGO Dashboard.exe`. If you built it yourself: `DashboardApp\build\BAYGO Dashboard\BAYGO Dashboard.exe`.
  - It opens its own window with the Auto Planner and your `BaygoConfig` values. No robot and no internet needed.
  - Java is inside, so there is nothing to install.
- On the robot's Wi-Fi the **Open robot dashboard** button turns yellow and opens the robot's dashboard in the same window.
- Only the app has the **Practice** tab (driver training) and **Compare with robot** (compare values and send them to the robot: **Send checked to robot** sends them and saves them there, **Copy checked here** brings them to the laptop).
- Values you change in the app are kept on the laptop (`%APPDATA%\BAYGO\laptop-tuning.properties`). To get them to the robot: **Copy Java**, Compare with robot, or change them on the robot's dashboard.
- After changing `BaygoConfig` or the library, build the app again:

```
powershell -ExecutionPolicy Bypass -File DashboardApp\build-app.ps1
```

## 12. Tuning OpModes, in order

All in the **BAYGO Tuning** group on the Driver Station:

| OpMode | What it does |
|---|---|
| **BAYGO 0 - Hardware Check** | Every part is there, and each motor turns the right way |
| **BAYGO 1 - Motor Directions** | Checks each drive wheel with the Pinpoint, flips the wrong ones and saves them |
| **BAYGO 2 - Localization Test** | Drive around and watch the position |
| **BAYGO 3 - Velocity Tuner** | Top speeds forward and sideways |
| **BAYGO 4 - Braking Tuner** | How fast the robot stops |
| **BAYGO 5 - PID Tuner** | The Follower's PIDF |
| **BAYGO 6 - Shot Tuner** | Stand at 4 to 6 distances, change the speed until the balls go in and press Y; it prints a line to paste into `BaygoConfig.SHOT` |
| **BAYGO 8 - Auto-Tune Drive** | Drives forward (A) and sideways (B) at full power and stops: top speed, how fast it gets there, braking |
| **BAYGO 9 - Auto-Tune Flywheel** | Runs the flywheel at 8 powers and fits kV and kS on a straight line |
| **BAYGO 10 - Auto-Tune Turret** | Rocks the turret right and left (relay) and works out kP and kD |
| **BAYGO 11 - Tag Calibration** | After you measure where the camera is |
| **BAYGO 12 - Auto-Tune Lock** | The holding values for Spot Lock on your robot |
| **BAYGO 13 - Mechanism Tuner** | Directions and PIDF for every mechanism (slide, turret, flywheel, intake, kicker) |
| **BAYGO 14 - Zero & Limits** | Zero and travel limits set by hand and saved on the robot |
| **BAYGO 15 - Auto-Tune Follower** | Tunes the whole follower by itself: F, then heading, sideways and drive PIDF, then the lock |
| **BAYGO Self Test** (group BAYGO) | Before every match |

- The auto-tuners (8, 9, 10, 12, 13) put their results on the dashboard as suggestions: Apply, then Save on robot.

### BAYGO 15 - Auto-Tune Follower

Hands off, one controller after the other:

1. **F (friction):** pushes harder and harder until the robot just starts to move, and sets the feedforward of every controller from it.
2. **Heading, translational (sideways), drive:** short test moves with a set of gains, then a little higher and a little lower P and D. It keeps a change only when the moves get clearly better (less error over time, less overshoot, less shaking, a faster finish for drive), and goes on until nothing helps any more; then the next controller starts with the best gains in place. A runaway move is stopped at once.
3. **Lock:** the Spot Lock holding values (like BAYGO 12).

How to run it: run **BAYGO 8** first, leave about 4 ft of clear floor in front of the robot and 1 ft on each side and behind (it always comes back), press START, then **A**. **B** stops at any time and keeps the best values so far; **Y** saves them on the robot. Every stage shows on the dashboard as a checklist card, and the stages and the size of the moves are in the **Auto-Tune** group. In simulation it took gains that were far off and made the moves 69 to 82 % better (less error over time), and it measured F within 10 % of the true friction.
- The easiest way is to tune everything from the dashboard while you watch the graph, then **Copy Java**.
- The flywheel has BAYGO control: feedforward (kV and kS) + PID, with battery voltage compensation. Tune kV first with kP = 0 until the two lines of the Flywheel graph come together, then raise kP.

## 13. Safety and reliability

- **Pre-match checks** at INIT of BIOBUZZ Auto and the drawn autos: the battery (a warning under 12.5 V, `Controls/lowBattery`), Pinpoint faults, the start position, a slow loop and button clashes. When everything is fine it shows `Pre-match checks: OK`. TeleOp shows the battery at INIT. In code: `robot.addPreMatchChecks(telemetry)` or `robot.preMatchProblems()`.
- **BAYGO Self Test:** the battery, every part, the Pinpoint and how still it reads, the flywheel, the turret, the intake and kicker current, the camera and the dashboard. PASS / WARN / FAIL on the Driver Station and in a dashboard card. The wheels only turn if you press A at INIT (put the robot on a stand).
- **Odometry jump filter:** a Pinpoint reading that jumps an impossible distance in one loop (static or I2C noise) is ignored and the robot goes on from the last good reading. If the jump repeats for 3 loops in a row (the position really changed, like a reset), it is accepted. The count shows on the Driver Station and the dashboard (`problem/odometryJumpsIgnored`).
- **StallGuard:** when the intake or the kicker jams (high current for a while), it backs up for a moment and goes on. The values are in **IntakeGuard** and **KickerGuard**.
- **ShotCounter:** counts the balls from the flywheel's speed dips, without a sensor. The auto stops feeding as soon as every ball is out.
- **Wheel slip and traction control:** the drive encoders say how fast the wheels turn, the odometry how fast the robot moves. When the wheels turn much faster than the robot moves (pushing a robot or a wall, a hard start), BAYMAX says Ow ("Wheels") and the drive power eases to 70 % until they grip again, then comes back. It learns how your wheels compare with the odometry while you drive freely (about half a second of straight driving), so a slightly wrong wheel size is not taken for slip. While the robot holds a spot (Spot Lock or the KARATE stance) it is not counted: pushing back is the lock's job, at full power. It needs the drive encoders plugged in and `Drive/motorModel` and `Drive/wheelDiameter` set. Settings: **Controls/slip**; values on the dashboard: `drive/grip`, `drive/slip`, `drive/powerScale`.

### Problems teams have with other libraries

Collected from teams' problems with Pedro Pathing, Road Runner and FTC Dashboard (GitHub, Reddit and the docs):

| The problem | BAYGO |
|---|---|
| `follower.update()` is called twice in a loop and the robot shakes (Pedro) | The second call is ignored, with a warning on the Driver Station and the dashboard |
| `isBusy()` stays true and the auto hangs (older Pedro) | A path ends on its tolerance, its timeout, or when the robot is pinned, and the auto goes on |
| The start pose is forgotten and the robot thinks it is at (0, 0) | A warning: "setStartingPose was never called" |
| The Pinpoint gives NaN or wild numbers after static (ESD) | Bad readings are ignored, and if they last 10 loops the motors stop instead of driving at random |
| Pinpoint faults (a pod unplugged, the IMU) only show in the match | A `FAULT_...` warning at INIT |
| The position does not carry from the auto to TeleOp | `saveForTeleOp()` and `continueFromAuto()`, with an alliance check |
| A slow loop from too many reads | Bulk reads, cached motor powers, the battery read twice a second, and the Hz on the dashboard |
| The battery changes how the auto drives | Voltage compensation for the drivetrain and the flywheel |
| Tuning takes hours (Road Runner feedforward, Pedro's steps) | Auto-tuners with Apply suggestions on the dashboard |
| `PathContinuityViolation` (Road Runner) | `PathBuilder` continues from the last point by itself |
| The dashboard edits static fields only, and values get lost | Any public field, saving on the robot, Profiles and Copy Java |
| `aWasPressed()` is read once, so another part of the code misses it | Buttons are read with `ButtonEdges` without using up the SDK's state |
| The heading turns 340 degrees instead of 20 around ±180 | Always the shortest way (tested) |
| An odometry reading jumps in one loop and the robot rushes off | The impossible jump is ignored, and accepted only if it repeats for 3 loops (a real reset) |
| A low battery and button clashes are only noticed in the match | Pre-match checks at INIT |
| Hold values are tuned by hand, and the robot slides when pushed | The Spot Lock button with **Auto-Tune Lock** and a defense robot to practice against |
| Two motors on one mechanism, one turning the wrong way, fight and burn | An automatic direction check for each motor, and the motors switch off when they push without moving |
| Every team writes slide and shooter PIDF from scratch | Ready `PositionMechanism` and `VelocityMechanism`, with auto-tuning |
| Ticks per turn and servo ranges copied by hand from spec sheets | The motor, gearbox and servo catalog, and the Hardware tab |
| Turret and slide limits measured with a ruler and typed in | BAYGO 14: move it to each end by hand and press a button |

All of this has simulation tests (`RobustnessTest`, `DrivingFeelTest`, `SpotLockTest`, `TeachAndTuneTest`, `PracticeTest`, `MechanismTest` and `CalibrationTest`).

## 14. The BIOBUZZ season model

From the Competition Manual; the full plan with maps is in [`STRATEGY.md`](STRATEGY.md).

- **Coordinates:** the origin is the field corner on the audience side next to the red area (tile A1). X points toward blue and Y away from the audience. Every place is written for red; blue is the same turned 180 degrees.
- **The HIVE:** red at x = 59.25 and blue at x = 84.75. Each HIVE has a CELL near the audience and a far CELL. The raised CELL's opening faces outward, tilted 30 degrees. The aim point is the middle of the opening: 58.3 in high, 16.5 in from the axis.
- **Match start:** for red the near CELL is raised, for blue the far one. Each TIP switches them (20 points).
- **Aiming by field half:** in the lower half (audience side) the robot aims at NEAR, in the upper half at FAR. Around the middle line there is a 4 in band where the target does not switch, so the turret does not jitter. The screen says `READY` only when the CELL of your half is raised; otherwise it tells you to collect or go to the other half.
- **Start positions (G304):** 3 legal positions for each alliance, all on your side and touching the wall.

## 15. Team identity

Everything carries BAYMAX's identity from the brand kit of the team's website:

- **Logo:** the red BX monogram in the dashboard's header, with "BAYMAX Robotics Team · FTC #38501". It is also the page icon (favicon) and the Windows app icon.
- **Colors:** charcoal background `#18181A`, red `#D1242A` for the identity, the main buttons and the selected tab, and yellow `#F2C230` for our robot and its paths on the field (so it does not mix with the red alliance).
- **Font:** Alexandria (SIL Open Font License, the file `brand/OFL.txt` is next to it).
- **Driver Station:** the first INIT line of BIOBUZZ Auto, TeleOp, the drawn autos and the Self Test is `Baygo.banner()`.
- The files are in `BAYGO/src/main/resources/com/baymax/baygo/dashboard/web/brand/`, and all the colors are at the top of `style.css` (`:root`). The name and number are `Baygo.TEAM_NAME` and `Baygo.TEAM_NUMBER`.

## 16. Tests

```
gradlew :BAYGO:testDebugUnitTest
```

172 simulation tests: paths, the autos, Spot Lock, the mechanisms, the motor and servo catalog, zero and limits, the dashboard and its web server, BAYMAX mode, the follower auto-tune, wheel slip, the test log and the battery book, practice challenges and failure cases. `EnglishOnlyTest` checks that the library, the dashboard, TeamCode and the docs are written in English.

## 17. Status and known limits

Alpha:

- Tested in simulation (172 tests), and it builds on FTC SDK 12.0 (`TeamCode-debug.apk`).
- BAYGO 15 and the wheel slip detection are tested in simulation only: watch the first runs on the robot (B stops the auto-tune at any time, and `Controls/slip/enabled` switches the slip detection off).
- On a stand, with the wheels in the air, the wheels turn while the odometry stands still, which reads as slip: switch `Controls/slip/enabled` off when you test the drive that way.
- Spot Lock from a place pressed against the HIVE base: in the simulation it can take a few tries, sliding along the base, before it gets free and drives to the spot.
- Not yet run on a real robot. Start with **BAYGO Self Test** and **Hardware Check**.
- The FLOWER and GARDEN pickup spots are estimates: adjust them to your intake.
- The auto assumes every volley tips the HIVE.
- In the Auto Planner the partner is simulated with our robot's settings and places, so its real speed can differ.
- AprilTags: the tag positions under the CELLs are worked out from the manual's drawings, and they need a camera, its measured position and **Tag Calibration**.
- The auto-fire limits, the ball counting and the intake jam current are starting values: tune them on the robot from the dashboard.
- Practice scoring is simplified (every 3 balls = a TIP): it is for driving practice, not official scoring.
- The holding values (`lockTranslational` and `lockHeading`) and the acceleration are starting values from the simulation: run **BAYGO 12 - Auto-Tune Lock** on the robot, then test with X and a push by hand.
- The Practice defense robot is simple: it pushes with a fixed strength (35% of our robot's) and behaves the same way every time.
- R2's intake motor is not named in the CAD: BaygoConfig assumes a goBILDA 1150 rpm; check it before using VELOCITY. kS from auto-tuning is approximate (a little higher than the real value).
- The gate servo is assumed to be a goBILDA 2000 Series Torque: check which one R2 has.
- Motor and servo numbers are the makers' nominal specs; real motors vary a little, which is what the auto-tuners are for.
- The encoder zero lives in the hub: after a hub power cycle, point the turret forward at INIT or run BAYGO 14 again.

## 18. Changelog

### 2.6
**2.6.0-alpha2**
- **BAYGO 15 - Auto-Tune Follower:** F, heading, translational and drive PIDF and the lock, tuned one after the other until each stops improving.
- **Tests tab:** the test log (numbered tests, the values changed, restore the best) and the precision report (end error at every named point, run after run); `PathBuilder.name(...)`.
- **Battery book** on the Hardware tab (gamepad1 Y in INIT picks the battery), **wheel slip detection with traction control**, **practice challenges with leaderboards**, and a printable **summary for judges** (`/summary`).
- Spot Lock paths are named after their spot (PARK, SHOOTING, spot 3), so the test log keeps them apart.

**2.6.0-alpha1**
- **BAYMAX mode:** the Ow log, the 0-10 pain scale with diagnosis and treatment, low battery care, the HEALTHCARE / KARATE chip with the karate stance, "look for a new angle" for Spot Lock, the fist bump, and Baymax on the dashboard.
- **Motors, gearboxes and servos:** a catalog of goBILDA Yellow Jacket motors, REV HD Hex (UltraPlanetary and spur) and Core Hex motors, and goBILDA, REV and Axon servos (`MotorModel`, `ServoModel`); configs work out their ticks from the model; the **Hardware** tab.
- **Zero and limits:** `Calibratable` mechanisms and **BAYGO 14 - Zero & Limits**: set the zero and the ends by hand and save them on the robot.
- **ServoMechanism:** servos in degrees with the model's whole travel, limits, smooth moves and two servos per joint.
- **Dashboard:** Tuning sections, each group's own values first, readable model names, OpMode buttons on the page.
- **English only:** the library, the dashboard, TeamCode and the docs are in English, checked by a test.

### 2.5
- PIDF for everything: `PositionMechanism` and `VelocityMechanism` with up to 4 motors each and live direction flips; fine (two-stage) PIDF for the drivetrain; **BAYGO 13 - Mechanism Tuner** with direction checks and auto-tuning; motors switch off when they fight or stall.
- Fix: opening match logs from the robot crashed on the Control Hub (Android 7).

### 2.4
- **Spot Lock** buttons (go there and hold), teaching spots on the field, **BAYGO 12 - Auto-Tune Lock**, a defense robot in Practice, pre-match checks and the odometry jump filter.

### 2.3
- Auto-tuners (drive, flywheel, turret), the black box (match logs and replay), a simulator that matches the real robot, AprilTags, markers and actions with complete drawn autos, paths around the HIVE, auto-fire and driver alerts, mechanism protection and ball counting, profiles and robot sync, driver practice on the laptop, and the Self Test.
