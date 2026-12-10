package com.baymax.baygo.dashboard;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * One value the dashboard can change while the robot runs: a public field of a registered object
 * (or a static field), or any getter/setter pair. Values travel as text so every type works the
 * same way: numbers, whole numbers, true/false, enum choices and text.
 */
public final class Tunable {
    public enum Type {
        NUMBER, INTEGER, BOOLEAN, CHOICE, TEXT
    }

    /** Reads and writes the real value. */
    public interface Accessor {
        Object get();

        void set(Object value);
    }

    private final String id;
    private final String group;
    private final String name;
    private final Type type;
    private final Class<?> valueClass;
    private final String[] choices;
    /** What the page shows for each choice: the constant's toString() (an enum can override it). */
    private final String[] choiceLabels;
    private Accessor accessor;
    private Object defaultValue;
    private String label;
    private String help = "";
    private double min = Double.NaN;
    private double max = Double.NaN;
    private double step = Double.NaN;
    private boolean live = true;
    private boolean degrees;
    private String javaPath = "";

    private Tunable(String group, String name, Class<?> valueClass, Accessor accessor) {
        this.group = group;
        this.name = name;
        this.id = group.isEmpty() ? name : group + "/" + name;
        this.valueClass = valueClass;
        this.type = typeOf(valueClass);
        if (type == null) {
            throw new IllegalArgumentException("Cannot tune a " + valueClass.getSimpleName() + ": " + id);
        }
        this.accessor = accessor;
        this.label = name;
        if (valueClass.isEnum()) {
            Object[] constants = valueClass.getEnumConstants();
            choices = new String[constants.length];
            choiceLabels = new String[constants.length];
            for (int i = 0; i < constants.length; i++) {
                choices[i] = ((Enum<?>) constants[i]).name();
                choiceLabels[i] = String.valueOf(constants[i]);
            }
        } else {
            choices = new String[0];
            choiceLabels = choices;
        }
        this.defaultValue = accessor.get();
    }

    /** Null when the class cannot be tuned. */
    static Type typeOf(Class<?> valueClass) {
        if (valueClass == double.class || valueClass == float.class || valueClass == Double.class || valueClass == Float.class) {
            return Type.NUMBER;
        }
        if (valueClass == int.class || valueClass == long.class || valueClass == Integer.class || valueClass == Long.class) {
            return Type.INTEGER;
        }
        if (valueClass == boolean.class || valueClass == Boolean.class) {
            return Type.BOOLEAN;
        }
        if (valueClass.isEnum()) {
            return Type.CHOICE;
        }
        if (valueClass == String.class) {
            return Type.TEXT;
        }
        return null;
    }

    /** A public field of {@code target}, or a static field when {@code target} is null. */
    public static Tunable ofField(String group, final Object target, final Field field) {
        if (Modifier.isFinal(field.getModifiers())) {
            throw new IllegalArgumentException("Final field cannot be tuned: " + field.getName());
        }
        field.setAccessible(true);
        Tunable tunable = new Tunable(group, field.getName(), field.getType(), new Accessor() {
            @Override
            public Object get() {
                try {
                    return field.get(target);
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException(e);
                }
            }

            @Override
            public void set(Object value) {
                try {
                    field.set(target, value);
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException(e);
                }
            }
        });
        Tune tune = field.getAnnotation(Tune.class);
        if (tune != null) {
            if (!tune.label().isEmpty()) {
                tunable.label = tune.label();
            }
            tunable.help = tune.help();
            tunable.min = tune.min();
            tunable.max = tune.max();
            tunable.step = tune.step();
            tunable.live = tune.live();
            tunable.degrees = tune.degrees();
        }
        return tunable;
    }

    /** Any number with a getter and a setter. */
    public static Tunable ofNumber(String group, String name, final NumberGetter getter, final NumberSetter setter) {
        return new Tunable(group, name, double.class, new Accessor() {
            @Override
            public Object get() {
                return getter.get();
            }

            @Override
            public void set(Object value) {
                setter.set(((Number) value).doubleValue());
            }
        });
    }

    public interface NumberGetter {
        double get();
    }

    public interface NumberSetter {
        void set(double value);
    }

    // ---------------------------------------------------------------- details (chainable)

    public Tunable label(String text) {
        label = text;
        return this;
    }

    public Tunable help(String text) {
        help = text;
        return this;
    }

    public Tunable range(double minimum, double maximum) {
        min = minimum;
        max = maximum;
        return this;
    }

    public Tunable step(double size) {
        step = size;
        return this;
    }

    public Tunable live(boolean appliesImmediately) {
        live = appliesImmediately;
        return this;
    }

    public Tunable degrees(boolean showDegrees) {
        degrees = showDegrees;
        return this;
    }

    Tunable javaPath(String path) {
        javaPath = path;
        return this;
    }

    /** The object behind the value changed (a new OpMode built a new one): keep the code default. */
    void retarget(Accessor newAccessor) {
        accessor = newAccessor;
    }

    Accessor accessor() {
        return accessor;
    }

    // ---------------------------------------------------------------- reading and writing

    public String getId() {
        return id;
    }

    public String getGroup() {
        return group;
    }

    public String getName() {
        return name;
    }

    public Type getType() {
        return type;
    }

    public boolean isLive() {
        return live;
    }

    public Object getValue() {
        return accessor.get();
    }

    public Object getDefaultValue() {
        return defaultValue;
    }

    /** Value as the dashboard shows it (degrees for angle fields). */
    public String getText() {
        return format(accessor.get());
    }

    public String getDefaultText() {
        return format(defaultValue);
    }

    public boolean isChanged() {
        return !getText().equals(getDefaultText());
    }

    /** Sets the value from dashboard text. Throws IllegalArgumentException for bad input. */
    public void setText(String text) {
        accessor.set(parse(text));
    }

    public void reset() {
        accessor.set(defaultValue);
    }

    /** Java code that sets the current value, for pasting into the config file. */
    public String toJava() {
        String target = javaPath.isEmpty() ? id.replace('/', '.') : javaPath;
        Object value = accessor.get();
        String literal;
        switch (type) {
            case NUMBER:
                double number = ((Number) value).doubleValue();
                literal = degrees
                        ? String.format(Locale.US, "Math.toRadians(%s)", plain(Math.toDegrees(number)))
                        : plain(number) + (valueClass == float.class || valueClass == Float.class ? "f" : "");
                break;
            case INTEGER:
                literal = String.valueOf(value) + (valueClass == long.class || valueClass == Long.class ? "L" : "");
                break;
            case BOOLEAN:
                literal = String.valueOf(value);
                break;
            case CHOICE:
                literal = valueClass.getName().replace('$', '.') + "." + ((Enum<?>) value).name();
                break;
            default:
                literal = Json.quote(String.valueOf(value));
                break;
        }
        return target + " = " + literal + ";";
    }

    Map<String, Object> toMap() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("id", id);
        map.put("group", group);
        map.put("name", name);
        map.put("label", label);
        map.put("type", type.name());
        map.put("value", getText());
        map.put("default", getDefaultText());
        map.put("changed", isChanged());
        map.put("live", live);
        map.put("degrees", degrees);
        if (!help.isEmpty()) {
            map.put("help", help);
        }
        if (!Double.isNaN(min)) {
            map.put("min", min);
        }
        if (!Double.isNaN(max)) {
            map.put("max", max);
        }
        if (!Double.isNaN(step)) {
            map.put("step", step);
        }
        if (choices.length > 0) {
            map.put("choices", choices);
            if (!java.util.Arrays.equals(choices, choiceLabels)) {
                map.put("choiceLabels", choiceLabels);
            }
        }
        return map;
    }

    private String format(Object value) {
        if (value == null) {
            return "";
        }
        switch (type) {
            case NUMBER:
                double number = ((Number) value).doubleValue();
                return plain(degrees ? Math.toDegrees(number) : number);
            case CHOICE:
                return ((Enum<?>) value).name();
            default:
                return String.valueOf(value);
        }
    }

    private Object parse(String text) {
        String trimmed = text == null ? "" : text.trim();
        try {
            switch (type) {
                case NUMBER:
                    double number = Double.parseDouble(trimmed);
                    if (Double.isNaN(number) || Double.isInfinite(number)) {
                        throw new IllegalArgumentException("not a number: " + text);
                    }
                    if (!Double.isNaN(min) && number < min || !Double.isNaN(max) && number > max) {
                        throw new IllegalArgumentException(label + " must be between " + plain(min) + " and " + plain(max));
                    }
                    double stored = degrees ? Math.toRadians(number) : number;
                    if (valueClass == float.class || valueClass == Float.class) {
                        return (float) stored;
                    }
                    return stored;
                case INTEGER:
                    long whole = Math.round(Double.parseDouble(trimmed));
                    if (!Double.isNaN(min) && whole < min || !Double.isNaN(max) && whole > max) {
                        throw new IllegalArgumentException(label + " must be between " + plain(min) + " and " + plain(max));
                    }
                    if (valueClass == long.class || valueClass == Long.class) {
                        return whole;
                    }
                    return (int) whole;
                case BOOLEAN:
                    if (trimmed.equalsIgnoreCase("true") || trimmed.equals("1") || trimmed.equalsIgnoreCase("on")) {
                        return true;
                    }
                    if (trimmed.equalsIgnoreCase("false") || trimmed.equals("0") || trimmed.equalsIgnoreCase("off")) {
                        return false;
                    }
                    throw new IllegalArgumentException("true or false: " + text);
                case CHOICE:
                    for (Object constant : valueClass.getEnumConstants()) {
                        if (((Enum<?>) constant).name().equalsIgnoreCase(trimmed)) {
                            return constant;
                        }
                    }
                    throw new IllegalArgumentException("not one of the choices: " + text);
                default:
                    return text == null ? "" : text;
            }
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException("not a number: " + text);
        }
    }

    /** Shortest text that keeps the value (no 0.30000000000000004). */
    static String plain(double value) {
        if (Double.isNaN(value)) {
            return "NaN";
        }
        if (value == Math.rint(value) && Math.abs(value) < 1e15) {
            return String.valueOf((long) value);
        }
        String text = String.format(Locale.US, "%.10g", value);
        if (text.contains("e")) {
            String mantissa = text.substring(0, text.indexOf('e'));
            String exponent = text.substring(text.indexOf('e'));
            return trimZeros(mantissa) + exponent;
        }
        return trimZeros(text);
    }

    private static String trimZeros(String text) {
        if (!text.contains(".")) {
            return text;
        }
        String trimmed = text.replaceAll("0+$", "");
        return trimmed.endsWith(".") ? trimmed.substring(0, trimmed.length() - 1) : trimmed;
    }
}
