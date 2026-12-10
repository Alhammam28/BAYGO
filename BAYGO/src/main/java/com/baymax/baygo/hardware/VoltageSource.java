package com.baymax.baygo.hardware;

/** Battery voltage for feedforward and voltage compensation. */
public interface VoltageSource {
    /** Always 12 V (simulations, or no voltage sensor). */
    VoltageSource NOMINAL = new VoltageSource() {
        @Override
        public double volts() {
            return 12;
        }
    };

    double volts();
}
