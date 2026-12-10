package com.baymax.baygo.control;

import java.util.Locale;

/** Gains for a PIDF controller. Fields are public so tuning OpModes can change them live. */
public class PIDFCoefficients {
    public double p;
    public double i;
    public double d;
    public double f;

    public PIDFCoefficients(double p, double i, double d, double f) {
        set(p, i, d, f);
    }

    public PIDFCoefficients set(double p, double i, double d, double f) {
        this.p = p;
        this.i = i;
        this.d = d;
        this.f = f;
        return this;
    }

    public PIDFCoefficients copy() {
        return new PIDFCoefficients(p, i, d, f);
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "P=%.4f I=%.4f D=%.4f F=%.4f", p, i, d, f);
    }
}
