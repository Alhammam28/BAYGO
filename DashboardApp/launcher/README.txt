BAYGO Dashboard for Windows (BAYGO 2.5)
=======================================
BAYMAX Robotics Team - FTC #38501 - baymaxftc.com

Double-click "BAYGO Dashboard.exe".

* Auto Planner opens first, empty: pick a routine for BAYMAX (and the partner) to see the paths,
  press Play, drag the round handles.
  It runs the real BIOBUZZ Auto steps on the real BAYGO follower with your BaygoConfig values.
* Visualizer: draw your own path (double-click to add, drag points, scroll to turn),
  see it driven by the real BAYGO follower, get HIVE/wall/G402 warnings, Copy Java.
  - "+ marker" runs something while driving (spin up, intake on/off, HIVE tipped),
    "+ action" runs something after a segment (shoot, pickup, wait).
  - "Copy auto OpMode" gives a complete autonomous class for TeamCode/.../baygo/drawn/.
  - "Route around HIVE" replaces the selected segment by a path clear of the HIVE frame.
  - "match log" draws where the robot really drove in the log open in the Logs tab.
* Logs: every OpMode run is recorded (the black box). Pick one to replay it on the field
  with its graphs and values. "Open file" opens a .baygolog copied from the robot.
* Practice (app only): drive a simulated R2 with a gamepad plugged into this laptop,
  or the keyboard (W A S D drive, Q E turn, R flywheel, Space shoot, F intake,
  1 shooting spot + lock, 2 PARK + lock, 6 lock right here, 3 HIVE tipped).
  The same key again releases a locked robot. It runs the real BaygoRobot.drive code
  with the spot buttons set in Tuning > Controls/lock.
  The sticks follow the screen (W / stick up = up the screen). "Driver's view" (optional) turns
  the field so your alliance wall is at the bottom, like standing at the driver station.
  The walls and the HIVE frame stop the robot.
  - Hold LB (keyboard: T) and press a spot button: that spot becomes right where the robot is
    (Save in Tuning keeps it). Tap LB (keyboard: R) for the flywheel.
  - "Defense robot" (optional): a robot of the other alliance comes, pushes you for 3 s,
    backs off and comes again. Practice holding your shooting spot with the spot lock;
    the "Pushed off a lock" tile shows how far it moved you while locked.
* Tuning panel:
  - Every mechanism (Flywheel, Turret, Intake, Kicker, Slide) has up to 4 motors under
    "motors": type a motor's name, and flip "reversed" when it turns the wrong way.
  - "Suggested values" from the Auto-Tune OpModes: Apply, then Save.
  - "Profiles": keep every value under a name (competition, practice...) and load it back.
  - "Compare with robot" (robot Wi-Fi): see what differs, then "Send checked to robot"
    (and save there) or "Copy checked here".
* Live and Tuning show the robot: join the robot Wi-Fi, then press "Open robot dashboard"
  (the badge turns green when the robot is found at 192.168.43.1:8099).
* Values you change in the app are kept on this laptop (Save on laptop):
  %APPDATA%\BAYGO\laptop-tuning.properties. Copy Java puts them into BaygoConfig.
  Laptop logs (practice runs): %APPDATA%\BAYGO\logs
* Everything runs on this computer at http://127.0.0.1:8099 - nothing is sent anywhere
  except to the robot when you press "Send checked to robot".
* "Add to Start menu.cmd" adds a Start menu entry (optional).
* Log file: %APPDATA%\BAYGO\app.log

Rebuild after changing BaygoConfig or the BAYGO library:
  powershell -ExecutionPolicy Bypass -File DashboardApp\build-app.ps1
