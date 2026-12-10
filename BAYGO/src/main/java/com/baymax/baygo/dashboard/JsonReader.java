package com.baymax.baygo.dashboard;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Small JSON reader for what the dashboard page sends: objects become LinkedHashMap, arrays
 * become ArrayList, numbers Double, plus String, Boolean and null.
 */
public final class JsonReader {
    private final String text;
    private int index;

    private JsonReader(String text) {
        this.text = text;
    }

    public static Object parse(String text) {
        if (text == null) {
            throw new IllegalArgumentException("no JSON");
        }
        JsonReader reader = new JsonReader(text);
        reader.skipSpace();
        Object value = reader.value();
        reader.skipSpace();
        if (reader.index != text.length()) {
            throw reader.error("unexpected text");
        }
        return value;
    }

    @SuppressWarnings("unchecked")
    public static Map<String, Object> parseObject(String text) {
        Object value = parse(text);
        if (!(value instanceof Map)) {
            throw new IllegalArgumentException("expected a JSON object");
        }
        return (Map<String, Object>) value;
    }

    private Object value() {
        if (index >= text.length()) {
            throw error("unexpected end");
        }
        char next = text.charAt(index);
        switch (next) {
            case '{':
                return object();
            case '[':
                return array();
            case '"':
                return string();
            case 't':
                return word("true", Boolean.TRUE);
            case 'f':
                return word("false", Boolean.FALSE);
            case 'n':
                return word("null", null);
            default:
                return number();
        }
    }

    private Map<String, Object> object() {
        Map<String, Object> map = new LinkedHashMap<>();
        index++;
        skipSpace();
        if (peek('}')) {
            index++;
            return map;
        }
        while (true) {
            skipSpace();
            String key = string();
            skipSpace();
            expect(':');
            skipSpace();
            map.put(key, value());
            skipSpace();
            if (peek(',')) {
                index++;
                continue;
            }
            expect('}');
            return map;
        }
    }

    private List<Object> array() {
        List<Object> list = new ArrayList<>();
        index++;
        skipSpace();
        if (peek(']')) {
            index++;
            return list;
        }
        while (true) {
            skipSpace();
            list.add(value());
            skipSpace();
            if (peek(',')) {
                index++;
                continue;
            }
            expect(']');
            return list;
        }
    }

    private String string() {
        expect('"');
        StringBuilder builder = new StringBuilder();
        while (index < text.length()) {
            char next = text.charAt(index++);
            if (next == '"') {
                return builder.toString();
            }
            if (next != '\\') {
                builder.append(next);
                continue;
            }
            if (index >= text.length()) {
                break;
            }
            char escaped = text.charAt(index++);
            switch (escaped) {
                case 'n':
                    builder.append('\n');
                    break;
                case 't':
                    builder.append('\t');
                    break;
                case 'r':
                    builder.append('\r');
                    break;
                case 'b':
                    builder.append('\b');
                    break;
                case 'f':
                    builder.append('\f');
                    break;
                case 'u':
                    if (index + 4 > text.length()) {
                        throw error("bad \\u escape");
                    }
                    builder.append((char) Integer.parseInt(text.substring(index, index + 4), 16));
                    index += 4;
                    break;
                default:
                    builder.append(escaped);
                    break;
            }
        }
        throw error("unfinished string");
    }

    private Double number() {
        int start = index;
        while (index < text.length() && "+-0123456789.eE".indexOf(text.charAt(index)) >= 0) {
            index++;
        }
        if (start == index) {
            throw error("unexpected character '" + text.charAt(index) + "'");
        }
        try {
            return Double.valueOf(text.substring(start, index));
        } catch (NumberFormatException e) {
            throw error("bad number");
        }
    }

    private Object word(String word, Object value) {
        if (!text.startsWith(word, index)) {
            throw error("expected " + word);
        }
        index += word.length();
        return value;
    }

    private boolean peek(char expected) {
        return index < text.length() && text.charAt(index) == expected;
    }

    private void expect(char expected) {
        if (!peek(expected)) {
            throw error("expected '" + expected + "'");
        }
        index++;
    }

    private void skipSpace() {
        while (index < text.length() && Character.isWhitespace(text.charAt(index))) {
            index++;
        }
    }

    private IllegalArgumentException error(String message) {
        return new IllegalArgumentException("JSON " + message + " at " + index);
    }
}
