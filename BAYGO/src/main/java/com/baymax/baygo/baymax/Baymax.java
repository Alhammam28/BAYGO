package com.baymax.baygo.baymax;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.util.Checklist;
import com.baymax.baygo.util.Clock;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * "Hello. I am BAYMAX, your personal robot healthcare companion." BAYMAX watches the robot while
 * it runs, the way the team's namesake watches Hiro:
 * <ul>
 *   <li><b>Ow!</b> - the moment something hurts (a roller jams, a slide stalls, odometry jumps, a
 *   defender blocks the way) it is noted with the time, on the Driver Station and the dashboard.</li>
 *   <li><b>The pain scale</b> - every scan rates the robot 0 to 10 and lists each finding with its
 *   diagnosis and treatment ({@link CareReport}).</li>
 *   <li><b>Low battery</b> - when the battery sags under {@link Settings#tiredVolts} while driving,
 *   BAYMAX gets tired: TeleOp top power drops a little so the hubs do not brown out, and comes back
 *   slowly once the battery recovers.</li>
 *   <li><b>"I am satisfied with my care"</b> - from the dashboard (or {@link #satisfied()}) the Ows so
 *   far stop counting; a healthy robot answers with a fist bump.</li>
 * </ul>
 * BaygoRobot has one built in ({@code robot.baymax()}) that watches the drive, odometry, battery,
 * buttons and spot lock; add your mechanisms:
 * <pre>
 * robot.baymax().watch("Intake", shooter.getIntake());
 * robot.baymax().watch("Slide", slide);
 * robot.baymax().addTelemetry(telemetry);
 * </pre>
 */
public class Baymax {
    public static final String HELLO = "Hello. I am BAYMAX, your personal robot healthcare companion.";
    public static final String OW = "I was alerted to the need for medical attention when you said \"Ow.\"";
    public static final String SCANNING = "I will scan you now.";
    public static final String SCAN_COMPLETE = "Scan complete.";
    public static final String PAIN_QUESTION = "On a scale of 1 to 10, how would you rate your pain?";
    public static final String SATISFIED_QUESTION = "Are you satisfied with your care?";
    public static final String CANNOT_DEACTIVATE = "I cannot deactivate until you say you are satisfied with your care.";
    public static final String SATISFIED = "I am satisfied with my care.";
    public static final String LOW_BATTERY = "Low battery.";
    public static final String NOT_FAST = "I am not fast.";
    public static final String NEW_ANGLE = "Look for a new angle.";
    public static final String FIST_BUMP = "Fist bump. " + FistBump.SOUND + ".";

    /** Something BAYMAX examines: add a finding to the report for each thing that is wrong. */
    public interface Patient {
        void examine(CareReport report);
    }

    /** A number that goes up each time something hurts (jams, odometry jumps). */
    public interface Counter {
        int count();
    }

    /** True while something hurts (stalled, blocked): an Ow each time it starts. */
    public interface Condition {
        boolean active();
    }

    /** Battery voltage now, NaN when unknown. */
    public interface Battery {
        double volts();
    }

    /** BAYMAX settings (DriverControls.baymax for BaygoRobot: "Controls/baymax" on the dashboard). */
    public static class Settings {
        @Tune(help = "BAYMAX watches the robot: Ows, the pain scale and low battery care")
        public boolean enabled = true;
        @Tune(help = "BAYMAX talks like BAYMAX on the Driver Station (false: plain words)")
        public boolean personality = true;
        @Tune(min = 0, max = 120, step = 5, help = "An Ow counts on the pain scale for this long (s)")
        public double owMemory = 20;
        @Tune(help = "Rumble the driver's gamepad on an Ow")
        public boolean owRumble = false;
        @Tune(help = "Low battery care: a little less TeleOp top power while the battery sags, so the hubs do not brown out")
        public boolean lowBatteryCare = true;
        @Tune(min = 7, max = 12, step = 0.1, help = "Battery under this while driving starts the low battery care (V). REV hubs need 8 V or more")
        public double tiredVolts = 9.0;
        @Tune(min = 0.2, max = 1, step = 0.05, help = "TeleOp top power when the battery is 1 V under tiredVolts")
        public double tiredPower = 0.6;
        @Tune(min = 0.05, max = 2, step = 0.05, help = "How fast full power comes back once the battery recovers (per second)")
        public double recoverRate = 0.25;
    }

    /** Something that hurt: when, which part, what happened. */
    public static final class Ow {
        public final int id;
        public final double time;
        public final String part;
        public final String what;
        public final String treatment;

        Ow(int id, double time, String part, String what, String treatment) {
            this.id = id;
            this.time = time;
            this.part = part;
            this.what = what;
            this.treatment = treatment == null ? "" : treatment;
        }
    }

    private static final double LIGHT_SCAN_PERIOD = 0.5;
    private static final int MAX_OWS = 16;
    private static final int OWS_SHOWN = 6;
    private static final int FINDINGS_SHOWN = 8;
    private static final int OW_PAIN = 3;

    private final Clock clock;
    private final Settings settings;
    private final List<Patient> patients = new ArrayList<>();
    private final List<CounterWatch> counters = new ArrayList<>();
    private final List<ConditionWatch> conditions = new ArrayList<>();
    private final ArrayDeque<Ow> ows = new ArrayDeque<>();
    private Battery battery;
    private CareReport report;
    private int owCount;
    private double acknowledgedAt = Double.NEGATIVE_INFINITY;
    private double lastLightScan = Double.NEGATIVE_INFINITY;
    private double lastUpdate = Double.NaN;
    private boolean justOw;
    private boolean publishNow = true;
    /** An Ow came in: examine again on the next update so the pain shows it at once. */
    private boolean examineNow;
    private int scans;
    private int satisfiedCount;
    private int fistBumps;
    private double volts = Double.NaN;
    private double powerScale = 1;
    private String chip = CareChip.HEALTHCARE.name();
    private boolean stance;

    public Baymax(Clock clock) {
        this(clock, new Settings());
    }

    public Baymax(Clock clock, Settings settings) {
        this.clock = clock == null ? Clock.SYSTEM : clock;
        this.settings = settings == null ? new Settings() : settings;
        report = new CareReport(this.clock.seconds());
    }

    // ---------------------------------------------------------------- patients

    /** Something to examine on every scan. */
    public Baymax addPatient(Patient patient) {
        patients.add(patient);
        return this;
    }

    /** An Ow each time {@code counter} goes up, for example a jam count. */
    public Baymax watchCount(String part, Counter counter, String what, String treatment) {
        counters.add(new CounterWatch(part, counter, what, treatment));
        return this;
    }

    /** An Ow each time {@code condition} becomes true, for example "stalled". */
    public Baymax watchCondition(String part, Condition condition, String what, String treatment) {
        conditions.add(new ConditionWatch(part, condition, what, treatment));
        return this;
    }

    /** Where the battery voltage comes from (BaygoRobot: the drivetrain's voltage sensor). */
    public Baymax setBattery(Battery source) {
        battery = source;
        return this;
    }

    /** An intake, kicker or flywheel: missing motors, its warnings, and an Ow on every jam. */
    public Baymax watch(final String part, final VelocityMechanism mechanism) {
        addPatient(new Patient() {
            @Override
            public void examine(CareReport report) {
                if (!mechanism.isAvailable()) {
                    report.add(part, 8, "motor missing: " + mechanism.getMotors().getMissing(),
                            "Check the configuration names on the Driver Station and the motor cables");
                } else if (mechanism.isUnjamming()) {
                    report.add(part, 4, "stuck, running backwards to clear it",
                            "Look for a ball or a game piece caught sideways");
                } else if (!mechanism.getWarning().isEmpty()) {
                    report.add(part, 3, mechanism.getWarning(), "Run \"BAYGO 13 - Mechanism Tuner\" on it");
                }
            }
        });
        return watchCount(part, new Counter() {
            @Override
            public int count() {
                return mechanism.getJams();
            }
        }, "stuck (jam), unjamming", "Look for a game piece caught sideways; check for rubbing");
    }

    /** Any motors (a flywheel, a turret): a finding when one is missing from the configuration. */
    public Baymax watchMotors(final String part, final MotorGroup motors) {
        return addPatient(new Patient() {
            @Override
            public void examine(CareReport report) {
                if (!motors.isAvailable()) {
                    report.add(part, 8, "motor missing: " + motors.getMissing(),
                            "Check the configuration names on the Driver Station and the motor cables");
                }
            }
        });
    }

    /**
     * A self test's checklist as a pain scale: FAIL hurts a whole lot (8), WARN hurts (4), PASS and
     * SKIP do not hurt.
     */
    public static CareReport fromChecklist(Checklist checklist, double time) {
        CareReport report = new CareReport(time);
        for (String name : checklist.names()) {
            Checklist.Status status = checklist.status(name);
            if (status == Checklist.Status.FAIL) {
                report.add(name, 8, checklist.detail(name), "");
            } else if (status == Checklist.Status.WARN) {
                report.add(name, 4, checklist.detail(name), "");
            }
        }
        return report;
    }

    /** A slide, lift or arm: missing motors, stalls (an Ow each) and failed homing. */
    public Baymax watch(final String part, final PositionMechanism mechanism) {
        addPatient(new Patient() {
            @Override
            public void examine(CareReport report) {
                if (!mechanism.isAvailable()) {
                    report.add(part, 8, "motor missing: " + mechanism.getMotors().getMissing(),
                            "Check the configuration names on the Driver Station and the motor cables");
                } else if (mechanism.isStalled()) {
                    report.add(part, 6, "stalled: motors switched off to protect them",
                            "Clear what blocks it, then give it a new target");
                } else if (!mechanism.isHoming() && mechanism.getMessage() != null
                        && mechanism.getMessage().toLowerCase(Locale.US).contains("gave up")) {
                    report.add(part, 4, mechanism.getMessage(), "Check the bottom stop and the homing power");
                }
            }
        });
        return watchCondition(part, new Condition() {
            @Override
            public boolean active() {
                return mechanism.isStalled();
            }
        }, "stalled: motors switched off", "Clear what blocks it, then give it a new target");
    }

    // ---------------------------------------------------------------- every loop

    /**
     * Call once per loop (BaygoRobot.update() does it): checks for Ows, looks after the battery,
     * answers the dashboard (Scan, "I am satisfied with my care") and refreshes the report twice a second.
     */
    public void update() {
        double now = clock.seconds();
        double dt = Double.isNaN(lastUpdate) ? 0 : Math.max(0, Math.min(0.5, now - lastUpdate));
        lastUpdate = now;
        justOw = false;
        if (!settings.enabled) {
            powerScale = 1;
            return;
        }
        for (CounterWatch watch : counters) {
            watch.check();
        }
        for (ConditionWatch watch : conditions) {
            watch.check();
        }
        careForBattery(dt);
        if (BaygoDashboard.takeSatisfied()) {
            satisfied();
        }
        if (BaygoDashboard.takeScanRequest()) {
            scan();
        } else if (examineNow || now - lastLightScan >= LIGHT_SCAN_PERIOD) {
            report = examine(now);
            lastLightScan = now;
            publishNow = true;
        }
        examineNow = false;
        if (publishNow) {
            publish();
        }
    }

    /** "I will scan you now. Scan complete.": a full examination right now. */
    public CareReport scan() {
        double now = clock.seconds();
        report = examine(now);
        lastLightScan = now;
        scans++;
        BaygoDashboard.log((settings.personality ? SCAN_COMPLETE + " " : "Scan: ") + report.summary());
        publish();
        return report;
    }

    /** Something hurt: noted with the time, logged, shown on the dashboard. */
    public void ow(String part, String what, String treatment) {
        Ow ow = new Ow(++owCount, clock.seconds(), part, what, treatment);
        ows.addLast(ow);
        while (ows.size() > MAX_OWS) {
            ows.removeFirst();
        }
        justOw = true;
        publishNow = true;
        examineNow = true;
        BaygoDashboard.log((settings.personality ? "Ow! " : "") + part + ": " + what);
    }

    /**
     * "I am satisfied with my care": the Ows so far stop counting on the pain scale. A healthy
     * robot answers with a fist bump. Returns what BAYMAX says.
     */
    public String satisfied() {
        acknowledgedAt = clock.seconds();
        satisfiedCount++;
        report = examine(acknowledgedAt);
        lastLightScan = acknowledgedAt;
        BaygoDashboard.log(SATISFIED);
        if (report.isHealthy()) {
            fistBump();
        }
        publish();
        return report.isHealthy() ? FIST_BUMP : CANNOT_DEACTIVATE;
    }

    /** Fist bump on the dashboard ("Ba-la-la-la-la"); FistBump.play(gamepads) rumbles the drivers. */
    public void fistBump() {
        fistBumps++;
        BaygoDashboard.fistBump();
        BaygoDashboard.log(FIST_BUMP);
    }

    /** BaygoRobot tells BAYMAX which chip is in and whether the karate stance holds (for the dashboard). */
    public void setChip(String chipName, boolean inStance) {
        if (!chipName.equals(chip) || inStance != stance) {
            chip = chipName;
            stance = inStance;
            publishNow = true;
        }
    }

    // ---------------------------------------------------------------- battery

    private void careForBattery(double dt) {
        double reading = battery == null ? Double.NaN : battery.volts();
        if (Double.isNaN(reading) || reading < 1) {
            volts = Double.NaN;
            powerScale = 1;
            return;
        }
        volts = reading;
        if (!settings.lowBatteryCare) {
            powerScale = 1;
            return;
        }
        double target = volts >= settings.tiredVolts ? 1
                : Math.max(settings.tiredPower, 1 - (settings.tiredVolts - volts) * (1 - settings.tiredPower));
        boolean wasTired = isLowBattery();
        if (target < powerScale) {
            powerScale = target;
        } else {
            powerScale = Math.min(target, powerScale + settings.recoverRate * dt);
        }
        if (!wasTired && isLowBattery()) {
            ow("Battery", String.format(Locale.US, "%s %.1f V while driving: top power %d%% for now",
                    settings.personality ? LOW_BATTERY : "low battery,", volts, Math.round(powerScale * 100)),
                    "Put in a fresh battery; check the battery cable and switch");
        }
    }

    /** TeleOp top power factor from the low battery care: 1 normally, less while the battery sags. */
    public double getPowerScale() {
        return settings.enabled ? powerScale : 1;
    }

    /** True while the low battery care holds power back. */
    public boolean isLowBattery() {
        return powerScale < 0.999;
    }

    /** Last battery reading (NaN when unknown, for example in a simulation). */
    public double getVolts() {
        return volts;
    }

    // ---------------------------------------------------------------- examining

    private CareReport examine(double now) {
        CareReport fresh = new CareReport(now);
        for (Patient patient : patients) {
            try {
                patient.examine(fresh);
            } catch (RuntimeException e) {
                fresh.add("BAYMAX", 1, "could not examine something: " + e.getClass().getSimpleName(),
                        "Look at the robot log");
            }
        }
        if (isLowBattery()) {
            fresh.add("Battery", 5, String.format(Locale.US, "sagging to %.1f V while driving: top power %d%%",
                    volts, Math.round(powerScale * 100)), "Put in a fresh battery; check the battery cable and switch");
        }
        // Recent Ows, one finding per part and kind (with a count).
        Map<String, int[]> counts = new LinkedHashMap<>();
        Map<String, Ow> latest = new LinkedHashMap<>();
        for (Ow ow : ows) {
            if (ow.time > acknowledgedAt && now - ow.time <= settings.owMemory) {
                String key = ow.part + "|" + kind(ow.what);
                int[] count = counts.get(key);
                if (count == null) {
                    counts.put(key, new int[] {1});
                } else {
                    count[0]++;
                }
                latest.put(key, ow);
            }
        }
        for (Map.Entry<String, Ow> entry : latest.entrySet()) {
            Ow ow = entry.getValue();
            if (fresh.find(ow.part) != null) {
                continue;   // what hurts there right now already says it (the Ow list keeps the history)
            }
            int count = counts.get(entry.getKey())[0];
            fresh.add(ow.part, Math.min(6, OW_PAIN + count - 1), String.format(Locale.US, "Ow%s %s (%.0f s ago)",
                    count > 1 ? " x" + count + ":" : "!", ow.what, now - ow.time), ow.treatment);
        }
        return fresh;
    }

    /** Ows of the same kind group together: the words before the first number or colon. */
    private static String kind(String what) {
        int end = what.length();
        for (int i = 0; i < what.length(); i++) {
            char c = what.charAt(i);
            if (Character.isDigit(c) || c == ':' || c == '(') {
                end = i;
                break;
            }
        }
        return what.substring(0, end).trim();
    }

    // ---------------------------------------------------------------- reading

    /** The latest report (refreshed twice a second while update() runs). */
    public CareReport getReport() {
        return report;
    }

    /** 0 to 10: the robot's pain now. */
    public int getPain() {
        return report.getPain();
    }

    /** True on the loop something hurt. */
    public boolean justSaidOw() {
        return justOw;
    }

    /** Every Ow since the OpMode started. */
    public int getOwCount() {
        return owCount;
    }

    /** The latest Ow, or null. */
    public Ow getLastOw() {
        return ows.peekLast();
    }

    public int getScans() {
        return scans;
    }

    public int getFistBumps() {
        return fistBumps;
    }

    public Settings getSettings() {
        return settings;
    }

    // ---------------------------------------------------------------- showing

    /**
     * Driver Station: "BAYMAX  pain 3/10 [###-------] it hurts" and the worst finding with its
     * treatment (nothing more while healthy).
     */
    public void addTelemetry(Telemetry telemetry) {
        int pain = report.getPain();
        telemetry.addData(settings.personality ? "BAYMAX" : "Health", "pain %d/10 %s %s%s", pain, PainScale.bar(pain),
                PainScale.describe(pain), isLowBattery() ? (settings.personality ? " | " + LOW_BATTERY : " | low battery") : "");
        CareReport.Finding worst = report.worst();
        if (worst != null) {
            telemetry.addData("  " + worst.part, "%s%s", worst.diagnosis,
                    worst.treatment.isEmpty() ? "" : " -> " + worst.treatment);
        }
    }

    /**
     * INIT: the greeting, a fresh scan and every finding, then the question. Call it in init_loop
     * (it scans each time, which costs nothing while the robot waits).
     */
    public void addCheckup(Telemetry telemetry) {
        CareReport fresh = examine(clock.seconds());
        report = fresh;
        if (settings.personality) {
            telemetry.addLine(HELLO);
            telemetry.addLine(PAIN_QUESTION);
        }
        int pain = fresh.getPain();
        telemetry.addData(settings.personality ? "BAYMAX" : "Health", "%d/10 %s %s", pain, PainScale.bar(pain),
                PainScale.describe(pain));
        for (CareReport.Finding finding : fresh.getFindings()) {
            telemetry.addData("  " + finding.part, "%s%s", finding.diagnosis,
                    finding.treatment.isEmpty() ? "" : " -> " + finding.treatment);
        }
    }

    private void publish() {
        publishNow = false;
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        double now = clock.seconds();
        int pain = report.getPain();
        Map<String, Object> care = new LinkedHashMap<>();
        care.put("pain", pain);
        care.put("label", PainScale.describe(pain));
        care.put("findings", report.toMaps(FINDINGS_SHOWN));
        List<Map<String, Object>> recent = new ArrayList<>();
        List<Ow> all = new ArrayList<>(ows);
        for (int i = Math.max(0, all.size() - OWS_SHOWN); i < all.size(); i++) {
            Ow ow = all.get(i);
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("id", ow.id);
            item.put("ago", Math.round((now - ow.time) * 10) / 10.0);
            item.put("part", ow.part);
            item.put("what", ow.what);
            item.put("cared", ow.time <= acknowledgedAt);
            recent.add(item);
        }
        care.put("ows", recent);
        care.put("owCount", owCount);
        care.put("volts", Double.isNaN(volts) ? null : Math.round(volts * 100) / 100.0);
        care.put("lowBattery", isLowBattery());
        care.put("powerScale", Math.round(powerScale * 100) / 100.0);
        care.put("chip", chip);
        care.put("stance", stance);
        care.put("scans", scans);
        care.put("satisfied", satisfiedCount);
        care.put("fistBumps", fistBumps);
        care.put("personality", settings.personality);
        BaygoDashboard.care(care);
    }

    // ---------------------------------------------------------------- watches

    private final class CounterWatch {
        final String part;
        final Counter counter;
        final String what;
        final String treatment;
        int last;

        CounterWatch(String part, Counter counter, String what, String treatment) {
            this.part = part;
            this.counter = counter;
            this.what = what;
            this.treatment = treatment;
            last = counter.count();
        }

        void check() {
            int now = counter.count();
            if (now > last) {
                ow(part, what, treatment);
            }
            last = now;
        }
    }

    private final class ConditionWatch {
        final String part;
        final Condition condition;
        final String what;
        final String treatment;
        boolean was;

        ConditionWatch(String part, Condition condition, String what, String treatment) {
            this.part = part;
            this.condition = condition;
            this.what = what;
            this.treatment = treatment;
            was = condition.active();
        }

        void check() {
            boolean now = condition.active();
            if (now && !was) {
                ow(part, what, treatment);
            }
            was = now;
        }
    }
}
