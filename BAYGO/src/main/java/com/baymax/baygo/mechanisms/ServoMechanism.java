package com.baymax.baygo.mechanisms;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcServos;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.hardware.ServoIO;
import com.baymax.baygo.hardware.ServoModel;
import com.baymax.baygo.util.Clock;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * A servo (or a mirrored pair) in degrees: pick the model (goBILDA, REV, Axon) and BAYGO sets the
 * pulse range so the whole travel is used, turns degrees into positions, keeps the angle inside
 * the limits and, with maxSpeed, moves smoothly. Zero and limits are set on the robot with
 * "BAYGO 14 - Zero &amp; Limits" (jog with the stick, mark the ends).
 * <pre>
 * public static final ServoMechanism.Config WRIST = new ServoMechanism.Config()
 *         .servo("wrist").model(ServoModel.AXON_MINI_PLUS).limits(-90, 120);
 * ServoMechanism wrist = new ServoMechanism(hardwareMap, WRIST);
 * wrist.setAngle(45);      // degrees from its zero
 * wrist.update();          // every loop
 * </pre>
 */
public class ServoMechanism implements Calibratable {
    /** One servo port. */
    public static class Slot {
        @Tune(live = false, help = "Name in the robot configuration (empty = not used). Applies at the next INIT")
        public String name = "";
        @Tune(help = "Turn this servo the other way (the mirrored servo of a pair)")
        public boolean reversed;

        public boolean isUsed() {
            return name != null && !name.trim().isEmpty();
        }
    }

    public static class Config implements PartInfo {
        public final Slot servo1 = new Slot();
        public final Slot servo2 = new Slot();
        @Tune(help = "The servo: sets the travel and the pulse range (CUSTOM: rangeDegrees and the pulses below)")
        public ServoModel model = ServoModel.CUSTOM;
        @Tune(min = 10, max = 360, step = 5, help = "CUSTOM: degrees between position 0 and position 1")
        public double rangeDegrees = 180;
        @Tune(min = 400, max = 1500, step = 10, help = "CUSTOM: pulse at position 0, microseconds")
        public double pulseMinUs = 600;
        @Tune(min = 1500, max = 2600, step = 10, help = "CUSTOM: pulse at position 1, microseconds")
        public double pulseMaxUs = 2400;
        @Tune(min = 0, max = 1, step = 0.005, help = "Servo position that is 0 degrees (BAYGO 14: zero here)")
        public double zeroPosition = 0.5;
        @Tune(min = -360, max = 360, step = 1, help = "Lowest angle allowed, degrees (BAYGO 14: mark the end)")
        public double minAngle = -90;
        @Tune(min = -360, max = 360, step = 1, help = "Highest angle allowed, degrees (BAYGO 14: mark the end)")
        public double maxAngle = 90;
        @Tune(min = 0, max = 2000, step = 10, help = "Top speed for smooth moves, degrees/s. 0 = as fast as the servo goes")
        public double maxSpeed = 0;
        @Tune(min = 5, max = 500, step = 5, help = "Calibration: degrees/s at full stick")
        public double jogSpeed = 90;

        /** Adds a servo (up to 2). */
        public Config servo(String name) {
            return servo(name, false);
        }

        /** Adds a servo; reversed for the mirrored one of a pair. */
        public Config servo(String name, boolean reversed) {
            Slot slot = !servo1.isUsed() ? servo1 : servo2;
            slot.name = name;
            slot.reversed = reversed;
            return this;
        }

        public Config model(ServoModel servoModel) {
            model = servoModel;
            return this;
        }

        /** A servo not in the list: its travel and pulse range. */
        public Config range(double degrees, double minPulseUs, double maxPulseUs) {
            model = ServoModel.CUSTOM;
            rangeDegrees = degrees;
            pulseMinUs = minPulseUs;
            pulseMaxUs = maxPulseUs;
            return this;
        }

        public Config limits(double lowestDegrees, double highestDegrees) {
            minAngle = lowestDegrees;
            maxAngle = highestDegrees;
            return this;
        }

        /** Which servo position (0 to 1) is 0 degrees. */
        public Config zeroAt(double position) {
            zeroPosition = position;
            return this;
        }

        public Config maxSpeed(double degreesPerSecond) {
            maxSpeed = degreesPerSecond;
            return this;
        }

        /** Degrees between position 0 and 1 (the model's, or rangeDegrees for CUSTOM). */
        public double travel() {
            return model == null || model.isCustom() ? rangeDegrees : model.rangeDegrees;
        }

        public double pulseMin() {
            return model == null || model.isCustom() ? pulseMinUs : model.pulseMinUs;
        }

        public double pulseMax() {
            return model == null || model.isCustom() ? pulseMaxUs : model.pulseMaxUs;
        }

        /** The servo position (0 to 1) for an angle in degrees. */
        public double positionFor(double degrees) {
            return zeroPosition + degrees / travel();
        }

        /** The angle (degrees) of a servo position. */
        public double angleFor(double position) {
            return (position - zeroPosition) * travel();
        }

        @Override
        public Map<String, Object> partInfo() {
            Map<String, Object> info = new LinkedHashMap<>();
            ServoModel servoModel = model == null ? ServoModel.CUSTOM : model;
            info.put("servo", servoModel.isCustom() ? "custom" : servoModel.label);
            info.put("brand", servoModel.brand.name());
            info.put("travel", String.format(Locale.US, "%.0f deg", travel()));
            info.put("pulses", String.format(Locale.US, "%.0f to %.0f us", pulseMin(), pulseMax()));
            if (!servoModel.isCustom()) {
                info.put("speed (6 V)", String.format(Locale.US, "%.3f s per 60 deg (%.0f deg/s)", servoModel.secondsPer60,
                        servoModel.degreesPerSecond()));
                info.put("torque (6 V)", String.format(Locale.US, "%.1f kg cm", servoModel.torqueKgCm));
            }
            info.put("limits", String.format(Locale.US, "%.1f to %.1f deg", Math.min(minAngle, maxAngle),
                    Math.max(minAngle, maxAngle)));
            info.put("zero at position", String.format(Locale.US, "%.3f", zeroPosition));
            List<String> names = new ArrayList<>();
            if (servo1.isUsed()) {
                names.add(servo1.name + (servo1.reversed ? " (reversed)" : ""));
            }
            if (servo2.isUsed()) {
                names.add(servo2.name + (servo2.reversed ? " (reversed)" : ""));
            }
            StringBuilder list = new StringBuilder();
            for (String name : names) {
                list.append(list.length() == 0 ? "" : ", ").append(name);
            }
            info.put("servos", names.isEmpty() ? "none set" : list.toString());
            return info;
        }
    }

    private final Config config;
    private final Clock clock;
    private final ServoIO[] servos;
    private final boolean[] appliedReversed = new boolean[2];
    private double appliedPulseMin = Double.NaN;
    private double appliedPulseMax = Double.NaN;
    private double target;
    private double commanded;
    private double lastWritten = Double.NaN;
    private double lastTime = Double.NaN;
    private boolean free;
    /** Ends marked in this run (they move with the servo when the zero is set). */
    private boolean lowerMarked;
    private boolean upperMarked;
    private boolean enabledSent = true;

    /** On the robot: the servos of {@code config} found in the robot configuration (missing ones are skipped). */
    public ServoMechanism(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, Config config) {
        this(config, Clock.SYSTEM,
                config.servo1.isUsed() ? FtcServos.servo(hardwareMap, config.servo1.name) : null,
                config.servo2.isUsed() ? FtcServos.servo(hardwareMap, config.servo2.name) : null);
    }

    /** With any servos (tests, simulations). Nulls are missing servos. */
    public ServoMechanism(Config config, Clock clock, ServoIO... servos) {
        this.config = config;
        this.clock = clock == null ? Clock.SYSTEM : clock;
        this.servos = new ServoIO[2];
        for (int i = 0; i < 2 && i < servos.length; i++) {
            this.servos[i] = servos[i];
        }
        appliedReversed[0] = !config.servo1.reversed;
        appliedReversed[1] = !config.servo2.reversed;
        target = MathUtil.clamp(0, low(), high());
        commanded = target;
    }

    /** True when at least one servo was found. */
    public boolean isAvailable() {
        return servos[0] != null || servos[1] != null;
    }

    /** Names that were configured but not found. */
    public List<String> getMissing() {
        List<String> missing = new ArrayList<>();
        if (config.servo1.isUsed() && servos[0] == null) {
            missing.add(config.servo1.name);
        }
        if (config.servo2.isUsed() && servos[1] == null) {
            missing.add(config.servo2.name);
        }
        return missing;
    }

    // ---------------------------------------------------------------- commands

    /** Go to {@code degrees} (from the zero), kept inside the limits. */
    public void setAngle(double degrees) {
        if (free) {
            setFree(false);
        }
        target = MathUtil.clamp(degrees, low(), high());
        if (!(config.maxSpeed > 0)) {
            commanded = target;
        }
    }

    /** Sends the target and follows maxSpeed. Call every loop. */
    public void update() {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0 : MathUtil.clamp(now - lastTime, 0, 0.1);
        lastTime = now;
        applyConfig();
        if (free) {
            return;
        }
        if (config.maxSpeed > 0) {
            double step = config.maxSpeed * dt;
            commanded += MathUtil.clamp(target - commanded, -step, step);
        } else {
            commanded = target;
        }
        write();
    }

    /** Where it was sent (degrees; with maxSpeed it moves toward the target). */
    public double getAngle() {
        return commanded;
    }

    public double getTargetAngle() {
        return target;
    }

    public boolean isAtTarget() {
        return Math.abs(target - commanded) < 0.01;
    }

    /** The position (0 to 1) being sent. */
    public double getServoPosition() {
        return MathUtil.clamp(config.positionFor(commanded), 0, 1);
    }

    public Config getConfig() {
        return config;
    }

    /** "45.0 deg (position 0.650)" for telemetry. */
    public String status() {
        if (!isAvailable()) {
            return "MISSING " + getMissing();
        }
        return String.format(Locale.US, "%.1f deg (position %.3f)%s", commanded, getServoPosition(), free ? " FREE" : "");
    }

    /** Angle and target on the dashboard graph, under {@code name}/... */
    public void show(String name) {
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        BaygoDashboard.put(name + "/angle", commanded);
        BaygoDashboard.put(name + "/target", target);
        BaygoDashboard.put(name + "/position", getServoPosition());
    }

    // ---------------------------------------------------------------- calibration

    @Override
    public String unit() {
        return "deg";
    }

    @Override
    public double position() {
        return commanded;
    }

    @Override
    public double lowerLimit() {
        return low();
    }

    @Override
    public double upperLimit() {
        return high();
    }

    /** true: no pulses, the servo goes limp. false: it holds the angle it was sent last. */
    @Override
    public void setFree(boolean makeFree) {
        free = makeFree;
        for (ServoIO servo : servos) {
            if (servo != null) {
                servo.setEnabled(!makeFree);
            }
        }
        enabledSent = !makeFree;
        if (!makeFree) {
            lastWritten = Double.NaN;
            write();
        }
    }

    @Override
    public boolean isFree() {
        return free;
    }

    /**
     * The servo points at its zero now: the position being sent becomes 0 degrees. Ends marked in
     * this run stay at the same places, so the order of zero and ends does not matter.
     */
    @Override
    public void zeroHere() {
        double shift = -commanded;
        double position = getServoPosition();
        config.zeroPosition = MathUtil.clamp(position, 0, 1);
        if (lowerMarked) {
            config.minAngle += shift;
        }
        if (upperMarked) {
            config.maxAngle += shift;
        }
        target = 0;
        commanded = 0;
    }

    @Override
    public void setLimitHere(boolean upper) {
        if (upper) {
            config.maxAngle = commanded;
            upperMarked = true;
        } else {
            config.minAngle = commanded;
            lowerMarked = true;
        }
        if (config.minAngle > config.maxAngle) {
            double swap = config.minAngle;
            config.minAngle = config.maxAngle;
            config.maxAngle = swap;
            boolean marked = lowerMarked;
            lowerMarked = upperMarked;
            upperMarked = marked;
        }
    }

    @Override
    public void forgetMarks() {
        lowerMarked = false;
        upperMarked = false;
    }

    /** Moves with the stick, past the current limits if needed (to find new ones), inside the servo's travel. */
    @Override
    public void jog(double stick, double dt) {
        if (Math.abs(stick) < 0.05) {
            return;
        }
        if (free) {
            setFree(false);
        }
        double lowest = config.angleFor(0);
        double highest = config.angleFor(1);
        target = MathUtil.clamp(target + stick * config.jogSpeed * dt, Math.min(lowest, highest), Math.max(lowest, highest));
        commanded = target;
        write();
    }

    @Override
    public String[] calibrationFields() {
        return new String[] {"minAngle", "maxAngle", "zeroPosition"};
    }

    // ---------------------------------------------------------------- inside

    private double low() {
        return Math.min(config.minAngle, config.maxAngle);
    }

    private double high() {
        return Math.max(config.minAngle, config.maxAngle);
    }

    private void applyConfig() {
        boolean[] wanted = {config.servo1.reversed, config.servo2.reversed};
        for (int i = 0; i < 2; i++) {
            if (servos[i] != null && wanted[i] != appliedReversed[i]) {
                servos[i].setReversed(wanted[i]);
                appliedReversed[i] = wanted[i];
                lastWritten = Double.NaN;
            }
        }
        double min = config.pulseMin();
        double max = config.pulseMax();
        if (min != appliedPulseMin || max != appliedPulseMax) {
            for (ServoIO servo : servos) {
                if (servo != null) {
                    servo.setPulseRange(min, max);
                }
            }
            appliedPulseMin = min;
            appliedPulseMax = max;
            lastWritten = Double.NaN;
        }
        if (!free && !enabledSent) {
            for (ServoIO servo : servos) {
                if (servo != null) {
                    servo.setEnabled(true);
                }
            }
            enabledSent = true;
        }
    }

    private void write() {
        double position = getServoPosition();
        if (position == lastWritten) {
            return;
        }
        for (ServoIO servo : servos) {
            if (servo != null) {
                servo.setPosition(position);
            }
        }
        lastWritten = position;
    }
}
