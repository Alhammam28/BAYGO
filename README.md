<p align="center">
  <img src="BAYGO/docs/baygo_banner.png" alt="BAYGO by BAYMAX Robotics Team" width="760">
</p>

<h1 align="center">BAYGO</h1>

<p align="center">
  <b>مكتبة FTC من فريق BAYMAX Robotics Team · FTC #38501 · مصراتة، ليبيا</b><br>
  مسارات وأوتو وتيلي أوب وداشبورد وتطبيق للابتوب، جاهزة لموسم <b>BIOBUZZ 2026-2027</b>
</p>

<p align="center">
  <a href="../../releases/latest"><b>تحميل تطبيق الداشبورد (Windows)</b></a> ·
  <a href="BAYGO/README.md">الشرح الكامل</a> ·
  <a href="BAYGO/STRATEGY.md">استراتيجية BIOBUZZ</a> ·
  <a href="#english">English</a>
</p>

---

تستدعي الدالة اللي تبيها، وتعطيها المعلومة اللي تحتاجها بس، وهي تسوي الباقي. فكرتها مثل **Pedro Pathing**، بس مكتوبة من الصفر ومعها كل اللي يحتاجه الفريق في الموسم.

```java
BaygoRobot robot = BaygoConfig.createRobot(hardwareMap, Alliance.RED);

// كل لوب:
robot.update();
double distance = robot.distanceToHive();    // المسافة لفتحة الـ CELL المرفوعة
double turret = robot.turretAngleToHive();   // كم تلف التوريت
double rpm = robot.flywheelSpeedForShot();   // سرعة الفلاي ويل لهالمسافة
robot.drive(gamepad1, gamepad2);             // كل مزايا القيادة بسطر
robot.addTelemetry(telemetry);
```

## وش فيها

| | |
|---|---|
| **مسارات وأوتو** | Follower بـ PIDF (ومرحلة ثانية دقيقة مثل الـ secondary حق Pedro)، فرملة محسوبة، يلف حول الـ HIVE لحاله، أوتو كامل لـ BIOBUZZ، وأوتو ترسمه بالماوس |
| **التيلي أوب** | تصويب على الـ CELL المرفوعة، field-centric، و**"روح وثبّت"**: زر يودي الروبوت لمكان ويثبته مثل الصخر، وتعلّمه أماكن جديدة من الملعب |
| **PIDF لكل ميكانزم** | سلايد وذراع وشوتر وإنتيك وكيكر، لين 4 موتورات لكل واحد، وكل موتور اتجاهه ينقلب من الداشبورد |
| **ضبط تلقائي** | القاعدة، الفلاي ويل، التوريت، التثبيت، kG وkV والـ PID للميكانزمات، وفحص اتجاه الموتورات |
| **BAYGO Dashboard** | تعديل كل القيم والروبوت شغال، رسومات، خريطة الموسم، Auto Planner، Visualizer، وتسجيل كل مباراة وإعادتها |
| **تطبيق للابتوب** | نفس الداشبورد بدون روبوت، وتدريب السائقين بدراعة (مع روبوت دفاع يدفك) |
| **أمان** | فلتر لقراءات الـ odometry الغلط، حماية الموتورات لو علقت، وفحص قبل المباراة (البطارية والأعطال) |
| **وضع BAYMAX** | بايماكس يراقب الروبوت: **Ow!** مع كل تعليق أو صدمة، مقياس ألم 0-10 مع التشخيص والعلاج، حماية البطارية الضعيفة، شريحة **KARATE** للدفاع (تترك العصي ويثبت مكانه)، "Look for a new angle" لما ينسد الطريق، وfist bump لما يخلص الأوتو أو يركن |

<table>
  <tr>
    <td><img src="BAYGO/docs/baygo_dashboard.png" alt="BAYGO Dashboard"></td>
    <td><img src="BAYGO/docs/baygo_auto_planner.png" alt="Auto Planner"></td>
  </tr>
  <tr>
    <td align="center">الداشبورد</td>
    <td align="center">Auto Planner</td>
  </tr>
  <tr>
    <td><img src="BAYGO/docs/baygo_visualizer.png" alt="Visualizer"></td>
    <td><img src="BAYGO/docs/baygo_practice.png" alt="Driver practice"></td>
  </tr>
  <tr>
    <td align="center">Visualizer</td>
    <td align="center">تدريب السائقين</td>
  </tr>
  <tr>
    <td><img src="BAYGO/docs/baygo_baymax.png" alt="BAYMAX"></td>
    <td><img src="BAYGO/docs/baygo_karate.png" alt="Karate stance"></td>
  </tr>
  <tr>
    <td align="center">لوحة BAYMAX: مقياس الألم والتشخيص</td>
    <td align="center">شريحة KARATE: الروبوت ثابت والدفاع يدفه</td>
  </tr>
</table>

## ابدأ

1. نزّل المشروع: **Code ← Download ZIP**، أو:
   ```
   git clone https://github.com/Alhammam28/BAYGO.git
   ```
2. افتح المجلد في **Android Studio** (Narwhal 3 Feature Drop أو أحدث)، وانتظر الـ Gradle sync.
3. إعدادات الروبوت كلها في `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/BaygoConfig.java`: أسماء الموتورات واتجاهاتها والـ PIDF.
4. وصّل الـ Control Hub، اختار **TeamCode**، واضغط **Run**.
5. في الـ Driver Station شغّل أدوات الضبط بالترتيب، من **BAYGO 0 - Hardware Check** لين **BAYGO 13 - Mechanism Tuner**.
6. الداشبورد: وصّل على واي فاي الروبوت وافتح **http://192.168.43.1:8099**.

الشرح الكامل (بالعربي) في [`BAYGO/README.md`](BAYGO/README.md).

## تستخدمها في مشروع FTC ثاني

1. انسخ مجلد `BAYGO` لجذر مشروعك.
2. في `settings.gradle`: `include ':BAYGO'`
3. في `TeamCode/build.gradle`، داخل `dependencies`: `implementation project(':BAYGO')`
4. انسخ `BaygoConfig.java` من هنا كبداية، وغيّر الأسماء والقيم حسب روبوتكم.

## تطبيق الداشبورد للابتوب (Windows)

- حمّل `BAYGO_Dashboard_App.zip` من [Releases](../../releases/latest)، فكه في أي مكان، وشغّل `BAYGO Dashboard.exe`. فيه Java داخله، فما تحتاج تثبّت شي.
- أو ابنه بنفسك بعد ما تغيّر الكود:
  ```
  powershell -ExecutionPolicy Bypass -File DashboardApp\build-app.ps1
  ```

## المجلدات

| المجلد | وش فيه |
|---|---|
| [`BAYGO/`](BAYGO) | المكتبة: Follower، المسارات، الميكانزمات، الداشبورد، المحاكاة، والاختبارات |
| [`TeamCode/.../baygo/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo) | كود روبوتنا BAYMAX R2: الإعدادات، الأوتو، التيلي أوب، وأدوات الضبط |
| [`DashboardApp/`](DashboardApp) | بناء تطبيق الويندوز |
| `FtcRobotController/` | الـ FTC SDK 12.0 من FIRST (شرحه في [`doc/FTC_SDK_README.md`](doc/FTC_SDK_README.md)) |

## الاختبارات

```
gradlew :BAYGO:testDebugUnitTest
```

143 اختبار محاكاة: المسارات، الأوتو، التثبيت، الميكانزمات، الداشبورد، BAYMAX، وحالات الأعطال.

---

<a id="english"></a>

## English

**BAYGO** is an FTC library by **BAYMAX Robotics Team (FTC #38501, Misrata, Libya)**, written from scratch in the spirit of Pedro Pathing, with everything ready for the **BIOBUZZ 2026-2027** season:

- **Path following**: PIDF follower with an optional fine (two-stage) PIDF, braking-aware stops, HIVE avoidance, a full BIOBUZZ autonomous and autos drawn with the mouse.
- **TeleOp**: auto-aim at the raised CELL, field-centric drive, and **Spot Lock** buttons that drive to a spot and hold it against defense.
- **Mechanisms**: `PositionMechanism` (slides, arms) and `VelocityMechanism` (shooters, intakes) with up to 4 motors each, per-motor direction flippable live, gravity / velocity feedforward, motion profiles, jam and stall protection.
- **Auto-tuning**: drivetrain, flywheel, turret, spot lock, mechanism kG / kV / PID, and automatic motor direction checks.
- **BAYGO Dashboard**: live tuning of every value, graphs, the season field map, Auto Planner, path Visualizer, match logs with replay.
- **Windows app**: the dashboard offline plus a driver practice simulator (with a defense bot). Download it from [Releases](../../releases/latest).
- **BAYMAX mode** (our team is named after Big Hero 6's Baymax): an "Ow!" log for every jam, stall, block or shove, a 0-10 pain scale with diagnosis and treatment, low battery care against brown-outs, a HEALTHCARE / KARATE chip on L3 (KARATE: let go of the sticks and the robot plants itself), "look for a new angle" when a spot lock is blocked, and a gamepad fist bump.

Quick start: open this folder in Android Studio, set your hardware in `BaygoConfig.java`, deploy **TeamCode**, then run the `BAYGO 0` to `BAYGO 13` tuning OpModes in order. The full documentation is in Arabic: [`BAYGO/README.md`](BAYGO/README.md). Status: alpha, simulation-tested (143 tests), not yet run on a real robot.

## Credits

- [*FIRST* Tech Challenge SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController) (`FtcRobotController/`, under FIRST's license in [`LICENSE`](LICENSE)).
- Ideas from [Pedro Pathing](https://pedropathing.com) and FTC Dashboard; BAYGO's code is our own.
- Font: Alexandria (SIL Open Font License, `BAYGO/src/main/resources/com/baymax/baygo/dashboard/web/brand/OFL.txt`).
- Big Hero 6 and Baymax belong to Disney. BAYGO quotes a few of Baymax's lines as a fan tribute from a team named after him; the faces and sounds are simple shapes and tones made for BAYGO, no film images or audio.
- BAYGO (`BAYGO/`, `TeamCode/.../baygo/`, `DashboardApp/`) © 2026 BAYMAX Robotics Team · [baymaxftc.com](https://baymaxftc.com)
