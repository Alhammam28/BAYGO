package com.baymax.baygo.hardware;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * FTC motors with their gearboxes, from the makers' spec sheets (nominal, 12 V): encoder ticks per
 * output turn, free speed and stall torque at the output. Pick one in a mechanism config (in code
 * or on the dashboard) and BAYGO works out the ticks; CUSTOM keeps the numbers you typed.
 *
 * <p>goBILDA Yellow Jacket 5203 and 5204 series are the same motor (24 mm or 80 mm shaft): 28 ticks
 * per motor turn times the gear ratio (gobilda.com). REV HD Hex Motor (REV-41-1291): 6000 rpm,
 * 0.105 N m, 28 ticks per motor turn; UltraPlanetary cartridges are really 3:1 = 84:29, 4:1 = 76:21
 * and 5:1 = 68:13, and stack up to three; Core Hex (REV-41-1300): 125 rpm, 288 ticks per output
 * turn, 3.2 N m (docs.revrobotics.com). REV torques through the UltraPlanetary are the motor torque
 * times the ratio, without gearbox losses.
 */
public enum MotorModel {
    /** Not from the list: the ticks typed in the config are used. */
    CUSTOM("Custom", Brand.OTHER, 1, 0, 0, 0),

    GOBILDA_6000_RPM("goBILDA Yellow Jacket 1:1 (6000 rpm)", Brand.GOBILDA, 1, 6000, 28, kgcm(1.47)),
    GOBILDA_1620_RPM("goBILDA Yellow Jacket 3.7:1 (1620 rpm)", Brand.GOBILDA, 3.7, 1620, 103.8, kgcm(5.4)),
    GOBILDA_1150_RPM("goBILDA Yellow Jacket 5.2:1 (1150 rpm)", Brand.GOBILDA, 5.2, 1150, 145.1, kgcm(7.9)),
    GOBILDA_435_RPM("goBILDA Yellow Jacket 13.7:1 (435 rpm)", Brand.GOBILDA, 13.7, 435, 384.5, kgcm(18.7)),
    GOBILDA_312_RPM("goBILDA Yellow Jacket 19.2:1 (312 rpm)", Brand.GOBILDA, 19.2, 312, 537.7, kgcm(24.3)),
    GOBILDA_223_RPM("goBILDA Yellow Jacket 26.9:1 (223 rpm)", Brand.GOBILDA, 26.9, 223, 751.8, kgcm(38.0)),
    GOBILDA_117_RPM("goBILDA Yellow Jacket 50.9:1 (117 rpm)", Brand.GOBILDA, 50.9, 117, 1425.1, kgcm(68.4)),
    GOBILDA_84_RPM("goBILDA Yellow Jacket 71.2:1 (84 rpm)", Brand.GOBILDA, 71.2, 84, 1993.6, kgcm(93.6)),
    GOBILDA_60_RPM("goBILDA Yellow Jacket 99.5:1 (60 rpm)", Brand.GOBILDA, 99.5, 60, 2786.2, kgcm(133.2)),
    GOBILDA_43_RPM("goBILDA Yellow Jacket 139:1 (43 rpm)", Brand.GOBILDA, 139, 43, 3895.9, kgcm(185)),
    GOBILDA_30_RPM("goBILDA Yellow Jacket 188:1 (30 rpm)", Brand.GOBILDA, 188, 30, 5281.1, kgcm(250)),

    REV_HD_HEX("REV HD Hex, no gearbox (6000 rpm)", Brand.REV, 1),
    REV_HD_HEX_3("REV HD Hex + UltraPlanetary 3:1", Brand.REV, UltraPlanetary.R3),
    REV_HD_HEX_4("REV HD Hex + UltraPlanetary 4:1", Brand.REV, UltraPlanetary.R4),
    REV_HD_HEX_5("REV HD Hex + UltraPlanetary 5:1", Brand.REV, UltraPlanetary.R5),
    REV_HD_HEX_9("REV HD Hex + UltraPlanetary 3:1 + 3:1", Brand.REV, UltraPlanetary.R3 * UltraPlanetary.R3),
    REV_HD_HEX_12("REV HD Hex + UltraPlanetary 3:1 + 4:1", Brand.REV, UltraPlanetary.R3 * UltraPlanetary.R4),
    REV_HD_HEX_15("REV HD Hex + UltraPlanetary 3:1 + 5:1", Brand.REV, UltraPlanetary.R3 * UltraPlanetary.R5),
    REV_HD_HEX_16("REV HD Hex + UltraPlanetary 4:1 + 4:1", Brand.REV, UltraPlanetary.R4 * UltraPlanetary.R4),
    REV_HD_HEX_20("REV HD Hex + UltraPlanetary 4:1 + 5:1", Brand.REV, UltraPlanetary.R4 * UltraPlanetary.R5),
    REV_HD_HEX_25("REV HD Hex + UltraPlanetary 5:1 + 5:1", Brand.REV, UltraPlanetary.R5 * UltraPlanetary.R5),
    REV_HD_HEX_27("REV HD Hex + UltraPlanetary 3:1 + 3:1 + 3:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R3 * UltraPlanetary.R3),
    REV_HD_HEX_36("REV HD Hex + UltraPlanetary 3:1 + 3:1 + 4:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R3 * UltraPlanetary.R4),
    REV_HD_HEX_45("REV HD Hex + UltraPlanetary 3:1 + 3:1 + 5:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R3 * UltraPlanetary.R5),
    REV_HD_HEX_48("REV HD Hex + UltraPlanetary 3:1 + 4:1 + 4:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R4 * UltraPlanetary.R4),
    REV_HD_HEX_60("REV HD Hex + UltraPlanetary 3:1 + 4:1 + 5:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R4 * UltraPlanetary.R5),
    REV_HD_HEX_64("REV HD Hex + UltraPlanetary 4:1 + 4:1 + 4:1", Brand.REV,
            UltraPlanetary.R4 * UltraPlanetary.R4 * UltraPlanetary.R4),
    REV_HD_HEX_75("REV HD Hex + UltraPlanetary 3:1 + 5:1 + 5:1", Brand.REV,
            UltraPlanetary.R3 * UltraPlanetary.R5 * UltraPlanetary.R5),
    REV_HD_HEX_80("REV HD Hex + UltraPlanetary 4:1 + 4:1 + 5:1", Brand.REV,
            UltraPlanetary.R4 * UltraPlanetary.R4 * UltraPlanetary.R5),
    REV_HD_HEX_100("REV HD Hex + UltraPlanetary 4:1 + 5:1 + 5:1", Brand.REV,
            UltraPlanetary.R4 * UltraPlanetary.R5 * UltraPlanetary.R5),
    REV_HD_HEX_125("REV HD Hex + UltraPlanetary 5:1 + 5:1 + 5:1", Brand.REV,
            UltraPlanetary.R5 * UltraPlanetary.R5 * UltraPlanetary.R5),
    REV_HD_HEX_SPUR_20("REV HD Hex + 20:1 spur gearbox", Brand.REV, 20, 300, 560, 0.105 * 20),
    REV_HD_HEX_SPUR_40("REV HD Hex + 40:1 spur gearbox", Brand.REV, 40, 150, 1120, 0.105 * 40),
    REV_CORE_HEX("REV Core Hex (125 rpm)", Brand.REV, 72, 125, 288, 3.2);

    /** Who makes it. */
    public enum Brand {
        GOBILDA, REV, OTHER
    }

    /** The real ratios of REV's UltraPlanetary cartridges (sold as 3:1, 4:1 and 5:1). */
    public static final class UltraPlanetary {
        public static final double R3 = 84.0 / 29.0;
        public static final double R4 = 76.0 / 21.0;
        public static final double R5 = 68.0 / 13.0;

        private UltraPlanetary() {
        }
    }

    /** REV HD Hex Motor without a gearbox. */
    private static final double HD_HEX_RPM = 6000;
    private static final double HD_HEX_TICKS = 28;
    private static final double HD_HEX_STALL_NM = 0.105;

    public final String label;
    public final Brand brand;
    /** Motor turns per output turn (the gearbox inside the motor). */
    public final double gearRatio;
    /** Output speed with no load at 12 V (rpm). */
    public final double freeRpm;
    /** Encoder ticks per output shaft turn (the motor's own encoder). */
    public final double ticksPerRevolution;
    /** Output torque when stalled at 12 V (N m). */
    public final double stallTorqueNm;

    MotorModel(String label, Brand brand, double gearRatio, double freeRpm, double ticksPerRevolution, double stallTorqueNm) {
        this.label = label;
        this.brand = brand;
        this.gearRatio = gearRatio;
        this.freeRpm = freeRpm;
        this.ticksPerRevolution = ticksPerRevolution;
        this.stallTorqueNm = stallTorqueNm;
    }

    /** A REV HD Hex Motor through UltraPlanetary cartridges with this total ratio. */
    MotorModel(String label, Brand brand, double ultraPlanetaryRatio) {
        this(label, brand, ultraPlanetaryRatio, HD_HEX_RPM / ultraPlanetaryRatio, HD_HEX_TICKS * ultraPlanetaryRatio,
                HD_HEX_STALL_NM * ultraPlanetaryRatio);
    }

    private static double kgcm(double kilogramCentimetres) {
        return kilogramCentimetres * 0.0980665;
    }

    public boolean isCustom() {
        return this == CUSTOM;
    }

    /** Ticks per output turn after more gearing: {@code outputTurnsPerMotorTurn} (14T driving 139T: 14 / 139). */
    public double ticksPerOutputTurn(double outputTurnsPerMotorTurn) {
        return ticksPerRevolution / outputTurnsPerMotorTurn;
    }

    /**
     * Surface speed of a wheel or roller with no load, in/s: free speed times the outside gearing
     * ({@code wheelTurnsPerMotorTurn}) times the circumference. NaN for CUSTOM. A real robot is slower.
     */
    public double wheelSpeed(double wheelDiameterInches, double wheelTurnsPerMotorTurn) {
        if (isCustom() || !(wheelDiameterInches > 0)) {
            return Double.NaN;
        }
        return freeRpm * wheelTurnsPerMotorTurn / 60.0 * Math.PI * wheelDiameterInches;
    }

    /** A starting kV for RPM control: power per output RPM at 12 V (about 1 / free speed). */
    public double kV(double outputTurnsPerMotorTurn) {
        return freeRpm <= 0 ? 0 : 1.0 / (freeRpm * outputTurnsPerMotorTurn);
    }

    /** "goBILDA Yellow Jacket 13.7:1 (435 rpm): 384.5 ticks/turn, 435 rpm, 1.83 N m". */
    public String describe() {
        if (isCustom()) {
            return "custom motor";
        }
        return String.format(Locale.US, "%s: %.1f ticks/turn, %.0f rpm, %.2f N m", label, ticksPerRevolution, freeRpm,
                stallTorqueNm);
    }

    /**
     * The short name the dashboard shows in its motor lists, for example "goBILDA 435 rpm (13.7:1)",
     * "REV HD Hex 20:1 (UltraPlanetary)" or "REV Core Hex". Code and saved values use name().
     */
    @Override
    public String toString() {
        if (isCustom()) {
            return "Custom (type the ticks)";
        }
        String id = name();
        if (brand == Brand.GOBILDA) {
            return String.format(Locale.US, "goBILDA %.0f rpm (%s:1)", freeRpm, plain(gearRatio));
        }
        if (this == REV_CORE_HEX) {
            return "REV Core Hex (125 rpm)";
        }
        if (this == REV_HD_HEX) {
            return "REV HD Hex (no gearbox)";
        }
        if (id.startsWith("REV_HD_HEX_SPUR_")) {
            return "REV HD Hex " + id.substring("REV_HD_HEX_SPUR_".length()) + ":1 (spur)";
        }
        return "REV HD Hex " + id.substring("REV_HD_HEX_".length()) + ":1 (UltraPlanetary)";
    }

    private static String plain(double value) {
        return value == Math.rint(value) ? String.valueOf((long) value) : String.valueOf(value);
    }

    /** The model's numbers for the dashboard. */
    public Map<String, Object> toMap() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("id", name());
        map.put("label", label);
        map.put("short", toString());
        map.put("brand", brand.name());
        map.put("gearRatio", round(gearRatio, 3));
        map.put("freeRpm", round(freeRpm, 1));
        map.put("ticks", round(ticksPerRevolution, 1));
        map.put("stallTorqueNm", round(stallTorqueNm, 3));
        return map;
    }

    static double round(double value, int digits) {
        double scale = Math.pow(10, digits);
        return Math.round(value * scale) / scale;
    }
}
