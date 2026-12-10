package com.baymax.baygo.util;

public enum Alliance {
    RED,
    BLUE;

    public boolean isRed() {
        return this == RED;
    }

    public boolean isBlue() {
        return this == BLUE;
    }

    public Alliance opposite() {
        return this == RED ? BLUE : RED;
    }
}
