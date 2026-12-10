package com.baymax.baygo.dashboard;

import java.util.Collection;
import java.util.Locale;
import java.util.Map;

/** Small JSON writer for the dashboard (no external library on the robot). */
public final class Json {
    private Json() {
    }

    public static String quote(String text) {
        StringBuilder builder = new StringBuilder(text.length() + 2);
        appendString(builder, text);
        return builder.toString();
    }

    static void appendString(StringBuilder builder, String text) {
        builder.append('"');
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            switch (c) {
                case '"':
                    builder.append("\\\"");
                    break;
                case '\\':
                    builder.append("\\\\");
                    break;
                case '\n':
                    builder.append("\\n");
                    break;
                case '\r':
                    builder.append("\\r");
                    break;
                case '\t':
                    builder.append("\\t");
                    break;
                default:
                    if (c < 0x20 || c == '\u2028' || c == '\u2029') {
                        builder.append(String.format(Locale.US, "\\u%04x", (int) c));
                    } else {
                        builder.append(c);
                    }
            }
        }
        builder.append('"');
    }

    static void appendNumber(StringBuilder builder, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            builder.append("null");
        } else if (value == Math.rint(value) && Math.abs(value) < 1e15) {
            builder.append((long) value);
        } else {
            String text = String.format(Locale.US, "%.6g", value);
            int exponentStart = text.indexOf('e');
            String mantissa = exponentStart >= 0 ? text.substring(0, exponentStart) : text;
            String exponent = exponentStart >= 0 ? text.substring(exponentStart) : "";
            if (mantissa.indexOf('.') >= 0) {
                int end = mantissa.length();
                while (mantissa.charAt(end - 1) == '0') {
                    end--;
                }
                if (mantissa.charAt(end - 1) == '.') {
                    end--;
                }
                mantissa = mantissa.substring(0, end);
            }
            builder.append(mantissa).append(exponent);
        }
    }

    /** Appends numbers, booleans, strings, enums, maps, collections and double arrays. */
    static void append(StringBuilder builder, Object value) {
        if (value == null) {
            builder.append("null");
        } else if (value instanceof Double || value instanceof Float) {
            appendNumber(builder, ((Number) value).doubleValue());
        } else if (value instanceof Number) {
            builder.append(((Number) value).longValue());
        } else if (value instanceof Boolean) {
            builder.append(((Boolean) value) ? "true" : "false");
        } else if (value instanceof Map) {
            builder.append('{');
            boolean first = true;
            for (Map.Entry<?, ?> entry : ((Map<?, ?>) value).entrySet()) {
                if (!first) {
                    builder.append(',');
                }
                first = false;
                appendString(builder, String.valueOf(entry.getKey()));
                builder.append(':');
                append(builder, entry.getValue());
            }
            builder.append('}');
        } else if (value instanceof Collection) {
            builder.append('[');
            boolean first = true;
            for (Object item : (Collection<?>) value) {
                if (!first) {
                    builder.append(',');
                }
                first = false;
                append(builder, item);
            }
            builder.append(']');
        } else if (value instanceof double[]) {
            double[] array = (double[]) value;
            builder.append('[');
            for (int i = 0; i < array.length; i++) {
                if (i > 0) {
                    builder.append(',');
                }
                appendNumber(builder, array[i]);
            }
            builder.append(']');
        } else if (value instanceof Object[]) {
            builder.append('[');
            Object[] array = (Object[]) value;
            for (int i = 0; i < array.length; i++) {
                if (i > 0) {
                    builder.append(',');
                }
                append(builder, array[i]);
            }
            builder.append(']');
        } else if (value instanceof Enum) {
            appendString(builder, ((Enum<?>) value).name());
        } else {
            appendString(builder, String.valueOf(value));
        }
    }

    /** Maps, lists, double arrays, numbers, booleans, enums and text as JSON. */
    public static String toJson(Object value) {
        StringBuilder builder = new StringBuilder();
        append(builder, value);
        return builder.toString();
    }
}
