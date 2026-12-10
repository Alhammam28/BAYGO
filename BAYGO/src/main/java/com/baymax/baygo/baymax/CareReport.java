package com.baymax.baygo.baymax;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * What one BAYMAX scan found: for each thing that is wrong, the part, how much it hurts (0 to 10),
 * the diagnosis and the treatment. The robot's pain is the worst finding.
 */
public final class CareReport {
    /** One thing that is wrong. */
    public static final class Finding {
        public final String part;
        public final int pain;
        public final String diagnosis;
        public final String treatment;

        Finding(String part, int pain, String diagnosis, String treatment) {
            this.part = part == null ? "" : part;
            this.pain = PainScale.clamp(pain);
            this.diagnosis = diagnosis == null ? "" : diagnosis;
            this.treatment = treatment == null ? "" : treatment;
        }

        Map<String, Object> toMap() {
            Map<String, Object> map = new LinkedHashMap<>();
            map.put("part", part);
            map.put("pain", pain);
            map.put("diagnosis", diagnosis);
            map.put("treatment", treatment);
            return map;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "%d/10 %s: %s%s", pain, part, diagnosis,
                    treatment.isEmpty() ? "" : " -> " + treatment);
        }
    }

    private final double time;
    private final List<Finding> findings = new ArrayList<>();

    public CareReport(double time) {
        this.time = time;
    }

    /** Adds a finding (pain 1 to 10; 0 or less is not a finding and is ignored). */
    public CareReport add(String part, int pain, String diagnosis, String treatment) {
        if (pain > 0) {
            findings.add(new Finding(part, pain, diagnosis, treatment));
        }
        return this;
    }

    /** The robot's pain: its worst finding (0 when healthy). */
    public int getPain() {
        int pain = 0;
        for (Finding finding : findings) {
            pain = Math.max(pain, finding.pain);
        }
        return pain;
    }

    public boolean isHealthy() {
        return findings.isEmpty();
    }

    /** Worst first (in the order they were found when equal). */
    public List<Finding> getFindings() {
        List<Finding> sorted = new ArrayList<>(findings);
        Collections.sort(sorted, new Comparator<Finding>() {
            @Override
            public int compare(Finding a, Finding b) {
                return b.pain - a.pain;
            }
        });
        return sorted;
    }

    /** The worst finding, or null when healthy. */
    public Finding worst() {
        List<Finding> sorted = getFindings();
        return sorted.isEmpty() ? null : sorted.get(0);
    }

    /** The finding for this part, or null. */
    public Finding find(String part) {
        for (Finding finding : findings) {
            if (finding.part.equals(part)) {
                return finding;
            }
        }
        return null;
    }

    /** When it was made (seconds, the robot's clock). */
    public double getTime() {
        return time;
    }

    /** "pain 3/10 (it hurts), 2 findings" */
    public String summary() {
        int pain = getPain();
        return String.format(Locale.US, "pain %d/10 (%s), %d finding%s", pain, PainScale.describe(pain),
                findings.size(), findings.size() == 1 ? "" : "s");
    }

    /** One line per finding, worst first. */
    public List<String> lines() {
        List<String> lines = new ArrayList<>();
        for (Finding finding : getFindings()) {
            lines.add(finding.toString());
        }
        return lines;
    }

    /** The findings for the dashboard, worst first, at most {@code limit}. */
    public List<Map<String, Object>> toMaps(int limit) {
        List<Map<String, Object>> maps = new ArrayList<>();
        for (Finding finding : getFindings()) {
            if (maps.size() >= limit) {
                break;
            }
            maps.add(finding.toMap());
        }
        return maps;
    }
}
