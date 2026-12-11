<p align="center">
  <img src="BAYGO/docs/baygo_banner.png" alt="BAYGO by BAYMAX Robotics Team" width="760">
</p>

<h1 align="center">BAYGO</h1>

<p align="center">
  <b>An FTC library by BAYMAX Robotics Team · FTC #38501 · Misrata, Libya</b><br>
  Paths, autonomous, TeleOp, a live dashboard and a laptop app, ready for <b>BIOBUZZ 2026-2027</b>
</p>

<p align="center">
  <a href="../../releases/latest"><b>Download the dashboard app (Windows)</b></a> ·
  <a href="BAYGO/README.md">Full documentation</a> ·
  <a href="BAYGO/STRATEGY.md">BIOBUZZ strategy</a>
</p>

---

Call the function you need, give it only what it needs to know, and it does the rest. The idea is the same as **Pedro Pathing**, but BAYGO is written from scratch and comes with everything a team needs for the season.

```java
BaygoRobot robot = BaygoConfig.createRobot(hardwareMap, Alliance.RED);

// every loop:
robot.update();
double distance = robot.distanceToHive();    // distance to the opening of the raised CELL
double turret = robot.turretAngleToHive();   // how far to turn the turret
double rpm = robot.flywheelSpeedForShot();   // flywheel speed for this distance
robot.drive(gamepad1, gamepad2);             // every driving feature in one line
robot.addTelemetry(telemetry);
```

## What is inside

| | |
|---|---|
| **Paths and autonomous** | A PIDF Follower (with a fine second stage like Pedro's secondary PIDF), braking from the measured speed, paths that go around the HIVE by themselves, a complete BIOBUZZ auto, and autos drawn with the mouse |
| **TeleOp** | Aiming at the raised CELL, field-centric driving, and **Spot Lock**: a button that drives the robot to a spot and holds it like a rock, with spots you can teach on the field |
| **PIDF for every mechanism** | Slides, arms, shooters, intakes, kickers and servos, up to 4 motors each, every motor's direction flippable from the dashboard |
| **Motors, gearboxes and servos** | A catalog of goBILDA Yellow Jacket motors, REV HD Hex (UltraPlanetary and spur) and Core Hex motors, and goBILDA, REV and Axon servos: pick a model and BAYGO works out the ticks, top speed, starting kV and torque |
| **Zero and travel limits** | **BAYGO 14**: turn the turret by hand to the far right and press a button, then to the far left and press again; the zero and the ends are saved on the robot |
| **Auto-tuning** | **BAYGO 15** tunes the whole follower by itself (F, then heading, sideways and drive PIDF, then the lock, each until it stops improving), plus drivetrain, flywheel, turret, Spot Lock, mechanism kG / kV / PID, and motor direction checks |
| **BAYGO Dashboard** | Every value tunable while the robot runs, in neat sections, graphs, the season map, Auto Planner, Visualizer, match recording and replay, a Hardware tab with the battery book, a Tests tab (numbered tests, restore the best values, precision at every point) and a printable summary for judges |
| **Laptop app** | The same dashboard without a robot, plus driver practice with a gamepad (and a defense robot that pushes you), with timed challenges and leaderboards |
| **Wheel slip** | Drive encoders against odometry: spinning wheels are reported and the power eased until they grip (traction control) |
| **Safety** | An odometry glitch filter, motor protection when something jams, and pre-match checks (battery and faults) |
| **BAYMAX mode** | Baymax watches over the robot: an **Ow!** for every jam or shove, a 0-10 pain scale with diagnosis and treatment, low battery care, a **KARATE** chip for defense (let go of the sticks and it plants itself), "look for a new angle" when a spot is blocked, and a fist bump when the auto finishes or it parks |

<table>
  <tr>
    <td><img src="BAYGO/docs/baygo_dashboard.png" alt="BAYGO Dashboard"></td>
    <td><img src="BAYGO/docs/baygo_auto_planner.png" alt="Auto Planner"></td>
  </tr>
  <tr>
    <td align="center">The dashboard</td>
    <td align="center">Auto Planner</td>
  </tr>
  <tr>
    <td><img src="BAYGO/docs/baygo_visualizer.png" alt="Visualizer"></td>
    <td><img src="BAYGO/docs/baygo_practice.png" alt="Driver practice"></td>
  </tr>
  <tr>
    <td align="center">Visualizer</td>
    <td align="center">Driver practice: timed challenges and leaderboards</td>
  </tr>
  <tr>
    <td><img src="BAYGO/docs/baygo_hardware.png" alt="Hardware tab"></td>
    <td><img src="BAYGO/docs/baygo_zero_limits.png" alt="Zero and limits"></td>
  </tr>
  <tr>
    <td align="center">Hardware tab: the robot's motors and the catalog</td>
    <td align="center">BAYGO 14: zero and travel limits set by hand</td>
  </tr>
  <tr>
    <td><img src="BAYGO/docs/baygo_baymax.png" alt="BAYMAX"></td>
    <td><img src="BAYGO/docs/baygo_karate.png" alt="Karate stance"></td>
  </tr>
  <tr>
    <td align="center">The BAYMAX panel: pain scale and diagnosis</td>
    <td align="center">The KARATE chip: the robot holds while the defense pushes</td>
  </tr>
  <tr>
    <td colspan="2"><img src="BAYGO/docs/baygo_tests.png" alt="Tests tab"></td>
  </tr>
  <tr>
    <td colspan="2" align="center">Tests tab: every run numbered with the values changed since the one before, and how close the robot stopped at every point</td>
  </tr>
</table>

## Getting started

1. Get the project: **Code → Download ZIP**, or:
   ```
   git clone https://github.com/Alhammam28/BAYGO.git
   ```
2. Open the folder in **Android Studio** (Narwhal 3 Feature Drop or newer) and wait for the Gradle sync.
3. The robot's settings are all in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/BaygoConfig.java`: motor names and directions, motor and servo models, and the PIDF.
4. Connect the Control Hub, choose **TeamCode** and press **Run**.
5. On the Driver Station, run the tuning OpModes in order, from **BAYGO 0 - Hardware Check** to **BAYGO 15 - Auto-Tune Follower**.
6. The dashboard: join the robot's Wi-Fi and open **http://192.168.43.1:8099**.

The full documentation is in [`BAYGO/README.md`](BAYGO/README.md).

## Use it in another FTC project

1. Copy the `BAYGO` folder to the root of your project.
2. In `settings.gradle`: `include ':BAYGO'`
3. In `TeamCode/build.gradle`, inside `dependencies`: `implementation project(':BAYGO')`
4. Copy `BaygoConfig.java` from here as a start, and change the names and values to your robot.

## The dashboard app for the laptop (Windows)

- Download `BAYGO_Dashboard_App.zip` from [Releases](../../releases/latest), unzip it anywhere and run `BAYGO Dashboard.exe`. Java is inside, so there is nothing to install.
- Or build it yourself after changing the code:
  ```
  powershell -ExecutionPolicy Bypass -File DashboardApp\build-app.ps1
  ```

## Folders

| Folder | What is in it |
|---|---|
| [`BAYGO/`](BAYGO) | The library: Follower, paths, mechanisms, the hardware catalog, the dashboard, the simulation and the tests |
| [`TeamCode/.../baygo/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo) | Our robot BAYMAX R2: settings, autos, TeleOp and the tuning OpModes |
| [`DashboardApp/`](DashboardApp) | Builds the Windows app |
| `FtcRobotController/` | The FTC SDK 12.0 from FIRST (see [`doc/FTC_SDK_README.md`](doc/FTC_SDK_README.md)) |

## Tests

```
gradlew :BAYGO:testDebugUnitTest
```

172 simulation tests: paths, the autos, Spot Lock, the mechanisms, the motor and servo catalog, zero and limits, the dashboard, BAYMAX mode, the follower auto-tune, wheel slip, practice challenges and failure cases. Status: alpha, tested in simulation, not yet run on a real robot.

## Credits

- [*FIRST* Tech Challenge SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) (`FtcRobotController/`, under FIRST's license in [`LICENSE`](LICENSE)).
- Ideas from [Pedro Pathing](https://pedropathing.com) and FTC Dashboard; BAYGO's code is our own.
- Motor, gearbox and servo numbers from the makers' published specs (goBILDA, REV Robotics, Axon Robotics).
- Font: Alexandria (SIL Open Font License, `BAYGO/src/main/resources/com/baymax/baygo/dashboard/web/brand/OFL.txt`).
- Big Hero 6 and Baymax belong to Disney. BAYGO quotes a few of Baymax's lines as a fan tribute from a team named after him; the faces and sounds are simple shapes and tones made for BAYGO, with no film images or audio.
- BAYGO (`BAYGO/`, `TeamCode/.../baygo/`, `DashboardApp/`) © 2026 BAYMAX Robotics Team · [baymaxftc.com](https://baymaxftc.com)
