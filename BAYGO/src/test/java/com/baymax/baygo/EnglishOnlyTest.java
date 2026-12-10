package com.baymax.baygo;

import static org.junit.Assert.assertTrue;

import org.junit.Assume;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * BAYGO is written in English: the library, the dashboard, the TeamCode examples and the docs
 * (README, strategy notes, GitHub templates) must not contain Arabic letters.
 */
public class EnglishOnlyTest {
    private static final List<String> TEXT_FILES = Arrays.asList(".java", ".kt", ".js", ".html", ".css", ".md", ".json",
            ".txt", ".properties", ".gradle", ".xml", ".cs", ".ps1", ".bat", ".yml", ".yaml", ".svg", ".pro", ".cfg");
    private static final List<String> SKIPPED_FOLDERS = Arrays.asList("build", ".gradle", ".git", ".idea", "out", "bin", "obj");

    @Test
    public void noArabicLettersInTheLibraryTheDashboardOrTheDocs() throws IOException {
        File module = moduleFolder();
        Assume.assumeTrue("BAYGO module folder not found from " + new File(".").getAbsolutePath(), module != null);
        List<File> roots = new ArrayList<>();
        roots.add(new File(module, "src"));
        roots.add(new File(module, "docs"));
        roots.add(new File(module, "README.md"));
        roots.add(new File(module, "STRATEGY.md"));
        File project = module.getParentFile();
        if (project != null && new File(project, "settings.gradle").isFile()) {
            roots.add(new File(project, "README.md"));
            roots.add(new File(project, ".github"));
            roots.add(new File(project, "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo"));
            roots.add(new File(project, "DashboardApp"));
        }
        List<String> problems = new ArrayList<>();
        int[] scanned = {0};
        for (File root : roots) {
            scan(root, problems, scanned);
        }
        System.out.println("English only: scanned " + scanned[0] + " files");
        assertTrue("some files were scanned", scanned[0] > 50);
        assertTrue("Arabic letters found (BAYGO is English only):\n" + join(problems), problems.isEmpty());
    }

    @Test
    public void theCheckSeesArabicButNotTheByteOrderMark() {
        assertTrue(hasArabic("\u0628"));
        assertTrue(hasArabic("BAYGO \u0645\u0643\u062a\u0628\u0629"));
        assertTrue(hasArabic("\uFEFB"));
        assertTrue(!hasArabic("\uFEFFBAYGO 2.6"));
        assertTrue(!hasArabic("Spot Lock, 435 rpm, 28 ticks"));
    }

    static boolean hasArabic(String text) {
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            boolean arabic = (c >= 0x0600 && c <= 0x06FF) || (c >= 0x0750 && c <= 0x077F) || (c >= 0x0870 && c <= 0x08FF)
                    || (c >= 0xFB50 && c <= 0xFDFF) || (c >= 0xFE70 && c <= 0xFEFE);
            if (arabic) {
                return true;
            }
        }
        return false;
    }

    private static void scan(File file, List<String> problems, int[] scanned) throws IOException {
        if (!file.exists()) {
            return;
        }
        if (file.isDirectory()) {
            if (SKIPPED_FOLDERS.contains(file.getName())) {
                return;
            }
            File[] children = file.listFiles();
            if (children != null) {
                Arrays.sort(children);
                for (File child : children) {
                    scan(child, problems, scanned);
                }
            }
            return;
        }
        String name = file.getName().toLowerCase(Locale.US);
        int dot = name.lastIndexOf('.');
        if (dot < 0 || !TEXT_FILES.contains(name.substring(dot))) {
            return;
        }
        scanned[0]++;
        List<String> lines = Files.readAllLines(file.toPath(), StandardCharsets.UTF_8);
        for (int i = 0; i < lines.size(); i++) {
            if (hasArabic(lines.get(i))) {
                problems.add(file.getPath() + ":" + (i + 1));
                if (problems.size() > 40) {
                    return;
                }
            }
        }
    }

    /** The BAYGO module folder (Gradle runs tests there; other runners may start in the project). */
    static File moduleFolder() {
        List<File> candidates = new ArrayList<>();
        String property = System.getProperty("baygo.module");
        if (property != null) {
            candidates.add(new File(property));
        }
        candidates.add(new File("."));
        candidates.add(new File("BAYGO"));
        try {
            File classes = new File(EnglishOnlyTest.class.getProtectionDomain().getCodeSource().getLocation().toURI());
            for (File folder = classes; folder != null; folder = folder.getParentFile()) {
                candidates.add(folder);
                candidates.add(new File(folder, "BAYGO"));
            }
        } catch (Exception ignored) {
            // no code source: the working folder candidates are enough
        }
        for (File candidate : candidates) {
            File marker = new File(candidate, "src/main/java/com/baymax/baygo/Baygo.java");
            if (marker.isFile()) {
                return candidate.getAbsoluteFile().toPath().normalize().toFile();
            }
        }
        return null;
    }

    private static String join(List<String> lines) {
        StringBuilder builder = new StringBuilder();
        for (String line : lines) {
            builder.append(line).append('\n');
        }
        return builder.toString();
    }
}
