package com.baymax.baygo.hardware;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * FTC servos from the makers' spec sheets: the full travel at the PWM pulse range (so BAYGO can
 * turn degrees into a servo position and use the whole range), and speed and torque at 6 V.
 * <ul>
 *   <li>goBILDA 2000 Series Dual Mode (25-2 Torque, 25-3 Speed, 25-4 Super Speed): 300 degrees over
 *   500 to 2500 us (gobilda.com).</li>
 *   <li>REV Smart Robot Servo V2 (REV-41-1097): 270 degrees over 500 to 2500 us
 *   (docs.revrobotics.com).</li>
 *   <li>Axon MICRO+, MINI+ and MAX+: 500 to 2500 us, up to 355 degrees as they come; the Axon
 *   programmer can set a smaller range (set rangeDegrees to what you programmed)
 *   (docs.axon-robotics.com).</li>
 * </ul>
 * The hub's default pulse range is 600 to 2400 us, which loses part of the travel: ServoMechanism
 * sets the model's range on the servo.
 */
public enum ServoModel {
    /** Not from the list: the range and pulses typed in the config are used. */
    CUSTOM("Custom", Brand.OTHER, 180, 600, 2400, 0, 0),

    GOBILDA_TORQUE("goBILDA 2000 Dual Mode, Torque (25-2)", Brand.GOBILDA, 300, 500, 2500, 0.20, 21.6),
    GOBILDA_SPEED("goBILDA 2000 Dual Mode, Speed (25-3)", Brand.GOBILDA, 300, 500, 2500, 0.09, 9.3),
    GOBILDA_SUPER_SPEED("goBILDA 2000 Dual Mode, Super Speed (25-4)", Brand.GOBILDA, 300, 500, 2500, 0.043, 4.7),
    REV_SMART_SERVO("REV Smart Robot Servo V2, Balanced", Brand.REV, 270, 500, 2500, 0.14, 13.5),
    REV_SMART_SERVO_ULTRASPEED("REV Smart Robot Servo V2, UltraSpeed", Brand.REV, 270, 500, 2500, 0.043, 5.6),
    AXON_MICRO_PLUS("Axon MICRO+", Brand.AXON, 355, 500, 2500, 0.075, 7.8),
    AXON_MINI_PLUS("Axon MINI+", Brand.AXON, 355, 500, 2500, 0.090, 25),
    AXON_MAX_PLUS("Axon MAX+", Brand.AXON, 355, 500, 2500, 0.115, 34);

    /** Who makes it. */
    public enum Brand {
        GOBILDA, REV, AXON, OTHER
    }

    public final String label;
    public final Brand brand;
    /** Degrees between the two pulse ends. */
    public final double rangeDegrees;
    /** Pulse at position 0 and at position 1, microseconds. */
    public final double pulseMinUs;
    public final double pulseMaxUs;
    /** Seconds for 60 degrees with no load at 6 V. */
    public final double secondsPer60;
    /** Stall torque at 6 V, kg cm. */
    public final double torqueKgCm;

    ServoModel(String label, Brand brand, double rangeDegrees, double pulseMinUs, double pulseMaxUs,
               double secondsPer60, double torqueKgCm) {
        this.label = label;
        this.brand = brand;
        this.rangeDegrees = rangeDegrees;
        this.pulseMinUs = pulseMinUs;
        this.pulseMaxUs = pulseMaxUs;
        this.secondsPer60 = secondsPer60;
        this.torqueKgCm = torqueKgCm;
    }

    public boolean isCustom() {
        return this == CUSTOM;
    }

    /** Top speed with no load at 6 V, degrees per second (0 when unknown). */
    public double degreesPerSecond() {
        return secondsPer60 <= 0 ? 0 : 60.0 / secondsPer60;
    }

    /** "goBILDA 2000 Dual Mode, Torque (25-2): 300 deg, 500-2500 us, 0.20 s/60 deg, 21.6 kg cm". */
    public String describe() {
        if (isCustom()) {
            return "custom servo";
        }
        return String.format(Locale.US, "%s: %.0f deg, %.0f-%.0f us, %.3f s/60 deg, %.1f kg cm", label, rangeDegrees,
                pulseMinUs, pulseMaxUs, secondsPer60, torqueKgCm);
    }

    /** The short name the dashboard shows in its servo lists, for example "Axon MINI+". */
    @Override
    public String toString() {
        switch (this) {
            case CUSTOM:
                return "Custom (type the range)";
            case GOBILDA_TORQUE:
                return "goBILDA Torque (25-2)";
            case GOBILDA_SPEED:
                return "goBILDA Speed (25-3)";
            case GOBILDA_SUPER_SPEED:
                return "goBILDA Super Speed (25-4)";
            case REV_SMART_SERVO:
                return "REV Smart Servo";
            case REV_SMART_SERVO_ULTRASPEED:
                return "REV Smart Servo UltraSpeed";
            case AXON_MICRO_PLUS:
                return "Axon MICRO+";
            case AXON_MINI_PLUS:
                return "Axon MINI+";
            case AXON_MAX_PLUS:
                return "Axon MAX+";
            default:
                return label;
        }
    }

    /** The model's numbers for the dashboard. */
    public Map<String, Object> toMap() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("id", name());
        map.put("label", label);
        map.put("short", toString());
        map.put("brand", brand.name());
        map.put("rangeDegrees", rangeDegrees);
        map.put("pulseMinUs", pulseMinUs);
        map.put("pulseMaxUs", pulseMaxUs);
        map.put("secondsPer60", secondsPer60);
        map.put("torqueKgCm", torqueKgCm);
        return map;
    }
}
