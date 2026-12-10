package com.baymax.baygo.dashboard;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * Optional details for a field shown on the BAYGO Dashboard. Every public field of a registered
 * object is tunable without this; add it for a nicer label, a range, help text, or degrees.
 */
@Retention(RetentionPolicy.RUNTIME)
@Target(ElementType.FIELD)
public @interface Tune {
    /** Shown instead of the field name. */
    String label() default "";

    /** One line shown when hovering the value. */
    String help() default "";

    double min() default Double.NaN;

    double max() default Double.NaN;

    /** Size of one +/- click. Empty: about a tenth of the value. */
    double step() default Double.NaN;

    /** False when the value is only read at INIT: the dashboard marks it "next INIT". */
    boolean live() default true;

    /** Leave the field out of the dashboard. */
    boolean hidden() default false;

    /** The field holds radians; the dashboard shows and edits degrees. */
    boolean degrees() default false;
}
