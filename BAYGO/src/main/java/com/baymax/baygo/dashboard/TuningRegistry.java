package com.baymax.baygo.dashboard;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Properties;
import java.util.Set;
import java.util.TreeSet;

/**
 * Everything the dashboard can tune. Register config objects once (registering again is safe);
 * the dashboard then edits their public fields while OpModes run. "Save" keeps the edited values
 * on the robot so they survive a restart; "Export" turns them into Java for the config file.
 */
public final class TuningRegistry {
    private static final int MAX_DEPTH = 3;

    private final Map<String, Tunable> tunables = new LinkedHashMap<>();
    private final Properties saved = new Properties();
    private File storage;
    private int version;

    // ---------------------------------------------------------------- registering

    /**
     * Every public field of {@code target}: numbers, whole numbers, booleans, enums and text, plus
     * the fields of public objects inside it (for example the PIDF gains of a follower).
     *
     * @param group    dashboard group, for example "Follower"
     * @param javaPath how the object is reached in code, for "Export", for example "BaygoConfig.FOLLOWER"
     * @return number of values added
     */
    public synchronized int addObject(String group, String javaPath, Object target) {
        return addFields(group, javaPath, target, target.getClass(), false, 0);
    }

    /** Public static fields of a class (for example Shooter.feederPower). */
    public synchronized int addStatics(String group, String javaPath, Class<?> holder) {
        return addFields(group, javaPath, null, holder, true, 0);
    }

    /** One value with its own getter and setter. Registering the same id again replaces the getter and setter. */
    public synchronized Tunable add(Tunable tunable) {
        Tunable existing = tunables.get(tunable.getId());
        if (existing != null) {
            Object current = existing.getValue();
            boolean edited = existing.isChanged();
            existing.retarget(tunable.accessor());
            if (edited) {
                existing.accessor().set(current);
            }
            version++;
            return existing;
        }
        tunables.put(tunable.getId(), tunable);
        String savedText = saved.getProperty(tunable.getId());
        if (savedText != null) {
            try {
                tunable.setText(savedText);
            } catch (IllegalArgumentException ignored) {
                // A saved value that no longer fits (type or range changed) is ignored.
            }
        }
        version++;
        return tunable;
    }

    private int addFields(String group, String javaPath, Object target, Class<?> type, boolean statics, int depth) {
        int added = 0;
        for (Field field : type.getFields()) {
            boolean isStatic = Modifier.isStatic(field.getModifiers());
            if (isStatic != statics || field.isSynthetic()) {
                continue;
            }
            Tune tune = field.getAnnotation(Tune.class);
            if (tune != null && tune.hidden()) {
                continue;
            }
            String path = javaPath.isEmpty() ? field.getName() : javaPath + "." + field.getName();
            boolean isFinal = Modifier.isFinal(field.getModifiers());
            if (Tunable.typeOf(field.getType()) != null) {
                if (!isFinal) {
                    add(Tunable.ofField(group, target, field).javaPath(path));
                    added++;
                }
                continue;
            }
            if (depth >= MAX_DEPTH || field.getType().isArray() || field.getType().isPrimitive()) {
                continue;
            }
            Object child;
            try {
                child = field.get(target);
            } catch (IllegalAccessException e) {
                continue;
            }
            if (child != null && isTunableObject(child.getClass())) {
                String childGroup = group.isEmpty() ? field.getName() : group + "/" + field.getName();
                added += addFields(childGroup, path, child, child.getClass(), false, depth + 1);
            }
        }
        return added;
    }

    /** Objects worth opening: BAYGO and team classes with public non-final fields (not lists, maps, hardware). */
    private static boolean isTunableObject(Class<?> type) {
        String name = type.getName();
        if (name.startsWith("java.") || name.startsWith("android.") || name.startsWith("com.qualcomm.")
                || name.startsWith("org.firstinspires.ftc.robotcore")) {
            return false;
        }
        for (Field field : type.getFields()) {
            if (!Modifier.isStatic(field.getModifiers())) {
                return true;
            }
        }
        return false;
    }

    // ---------------------------------------------------------------- changing values

    public synchronized Tunable get(String id) {
        return tunables.get(id);
    }

    public synchronized List<Tunable> all() {
        return new ArrayList<>(tunables.values());
    }

    public synchronized int size() {
        return tunables.size();
    }

    /** Sets a value from dashboard text; throws IllegalArgumentException with a readable message. */
    public synchronized Tunable set(String id, String text) {
        Tunable tunable = tunables.get(id);
        if (tunable == null) {
            throw new IllegalArgumentException("unknown value: " + id);
        }
        tunable.setText(text);
        version++;
        return tunable;
    }

    /** Back to the value written in the code. */
    public synchronized void reset(String id) {
        Tunable tunable = tunables.get(id);
        if (tunable != null) {
            tunable.reset();
            version++;
        }
    }

    public synchronized void resetAll() {
        for (Tunable tunable : tunables.values()) {
            tunable.reset();
        }
        version++;
    }

    /** Changes every time a value or the list changes (the dashboard refreshes on it). */
    public synchronized int getVersion() {
        return version;
    }

    /** Values were changed directly in code (for example by dragging a spot): tell the dashboards. */
    public synchronized void touch() {
        version++;
    }

    // ---------------------------------------------------------------- saving on the robot

    /** Where "Save" keeps the values; loads what was saved there before and applies it. */
    public synchronized void setStorage(File file) {
        storage = file;
        saved.clear();
        if (file != null && file.isFile()) {
            try (InputStream input = new FileInputStream(file)) {
                saved.load(input);
            } catch (IOException ignored) {
                saved.clear();
            }
        }
        for (Tunable tunable : tunables.values()) {
            String savedText = saved.getProperty(tunable.getId());
            if (savedText != null) {
                try {
                    tunable.setText(savedText);
                } catch (IllegalArgumentException ignored) {
                    // ignore values that no longer fit
                }
            }
        }
        version++;
    }

    public synchronized File getStorage() {
        return storage;
    }

    /** Keeps every value that differs from the code on the robot. Returns how many were saved. */
    public synchronized int save() throws IOException {
        saved.clear();
        for (Tunable tunable : tunables.values()) {
            if (tunable.isChanged()) {
                saved.setProperty(tunable.getId(), tunable.getText());
            }
        }
        writeSaved();
        version++;
        return saved.size();
    }

    /**
     * Saves only the values whose id starts with {@code prefix} (for example a spot the drivers just
     * taught); every other saved value stays as it was, unsaved edits stay unsaved.
     */
    public synchronized int saveGroup(String prefix) throws IOException {
        int count = 0;
        for (Tunable tunable : tunables.values()) {
            if (!tunable.getId().startsWith(prefix)) {
                continue;
            }
            if (tunable.isChanged()) {
                saved.setProperty(tunable.getId(), tunable.getText());
                count++;
            } else {
                saved.remove(tunable.getId());
            }
        }
        writeSaved();
        version++;
        return count;
    }

    /** Saves exactly these values (for example the turret limits just marked); nothing else changes. */
    public synchronized int saveIds(String... ids) throws IOException {
        int count = 0;
        for (String id : ids) {
            Tunable tunable = tunables.get(id);
            if (tunable == null) {
                continue;
            }
            if (tunable.isChanged()) {
                saved.setProperty(id, tunable.getText());
                count++;
            } else {
                saved.remove(id);
            }
        }
        writeSaved();
        version++;
        return count;
    }

    private void writeSaved() throws IOException {
        if (storage == null) {
            return;
        }
        File parent = storage.getParentFile();
        if (parent != null && !parent.isDirectory() && !parent.mkdirs()) {
            throw new IOException("cannot create " + parent);
        }
        try (OutputStream output = new FileOutputStream(storage)) {
            saved.store(output, "BAYGO Dashboard saved values (delete this file to go back to the code values)");
        }
    }

    /** Deletes the saved values and goes back to the code values. */
    public synchronized void forgetSaved() {
        saved.clear();
        if (storage != null && storage.isFile() && !storage.delete()) {
            storage.deleteOnExit();
        }
        resetAll();
    }

    public synchronized Set<String> savedIds() {
        return new TreeSet<>(saved.stringPropertyNames());
    }

    // ---------------------------------------------------------------- profiles

    /** Profiles live next to the saved values, in a "profiles" folder. */
    private File profileFolder() {
        File parent = storage == null ? null : storage.getParentFile();
        return parent == null ? null : new File(parent, "profiles");
    }

    private File profileFile(String name) {
        File folder = profileFolder();
        if (folder == null || name == null || !name.matches("[A-Za-z0-9 _-]{1,40}")) {
            throw new IllegalArgumentException("profile names use letters, digits, space, - and _ (40 at most)");
        }
        return new File(folder, name.trim() + ".properties");
    }

    /** Names of the saved profiles (for example "competition", "practice"). */
    public synchronized List<String> profiles() {
        List<String> names = new ArrayList<>();
        File folder = profileFolder();
        File[] files = folder == null ? null : folder.listFiles();
        if (files != null) {
            for (File file : files) {
                if (file.getName().endsWith(".properties")) {
                    names.add(file.getName().substring(0, file.getName().length() - ".properties".length()));
                }
            }
        }
        java.util.Collections.sort(names);
        return names;
    }

    /** Keeps every current value (changed or not) under a name. Returns how many. */
    public synchronized int saveProfile(String name) throws IOException {
        File file = profileFile(name);
        File folder = file.getParentFile();
        if (!folder.isDirectory() && !folder.mkdirs()) {
            throw new IOException("cannot create " + folder);
        }
        Properties values = new Properties();
        for (Tunable tunable : tunables.values()) {
            values.setProperty(tunable.getId(), tunable.getText());
        }
        try (OutputStream output = new FileOutputStream(file)) {
            values.store(output, "BAYGO profile " + name);
        }
        return values.size();
    }

    /** Puts every value of a profile back (values that no longer exist are skipped). Returns how many. */
    public synchronized int loadProfile(String name) throws IOException {
        File file = profileFile(name);
        if (!file.isFile()) {
            throw new IOException("no profile '" + name + "'");
        }
        Properties values = new Properties();
        try (InputStream input = new FileInputStream(file)) {
            values.load(input);
        }
        int applied = 0;
        for (String id : values.stringPropertyNames()) {
            Tunable tunable = tunables.get(id);
            if (tunable != null) {
                try {
                    tunable.setText(values.getProperty(id));
                    applied++;
                } catch (IllegalArgumentException ignored) {
                    // a value that no longer fits its limits
                }
            }
        }
        version++;
        return applied;
    }

    public synchronized boolean deleteProfile(String name) {
        File file = profileFile(name);
        return file.isFile() && file.delete();
    }

    /** Every value as text, id -> value (for comparing two dashboards). */
    public synchronized Map<String, String> valuesById() {
        Map<String, String> values = new java.util.LinkedHashMap<>();
        for (Tunable tunable : tunables.values()) {
            values.put(tunable.getId(), tunable.getText());
        }
        return values;
    }

    // ---------------------------------------------------------------- export

    /** Java lines for every value that differs from the code, grouped, ready to paste. */
    public synchronized String toJava() {
        StringBuilder builder = new StringBuilder();
        String lastGroup = null;
        for (Tunable tunable : tunables.values()) {
            if (!tunable.isChanged()) {
                continue;
            }
            if (!tunable.getGroup().equals(lastGroup)) {
                lastGroup = tunable.getGroup();
                builder.append("// ").append(lastGroup).append('\n');
            }
            builder.append(tunable.toJava())
                    .append("    // code: ").append(tunable.getDefaultText()).append('\n');
        }
        if (builder.length() == 0) {
            builder.append("// Nothing changed: every value matches the code.\n");
        }
        return builder.toString();
    }

    synchronized List<Map<String, Object>> toJsonList() {
        List<Map<String, Object>> list = new ArrayList<>();
        for (Tunable tunable : tunables.values()) {
            Map<String, Object> map = tunable.toMap();
            map.put("saved", saved.containsKey(tunable.getId()));
            list.add(map);
        }
        return list;
    }
}
