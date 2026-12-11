package com.baymax.baygo.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.Baygo;

import org.junit.Test;

/** The printable software summary for judges (/summary). */
public class JudgesSummaryTest {
    @Test
    public void theSummaryIsAPrintablePageAboutTheTeamsSoftware() {
        String page = JudgesSummary.html(new DashboardPractice() {
            @Override
            public void start(String alliance) {
            }

            @Override
            public void input(String state) {
            }

            @Override
            public void stop() {
            }

            @Override
            public boolean isRunning() {
                return false;
            }

            @Override
            public String challengesJson() {
                return "{\"challenges\":[{\"id\":\"SCORE_3\",\"label\":\"Score 3\",\"unit\":\"s\","
                        + "\"board\":[{\"driver\":\"<Ali>\",\"result\":7.43}]}]}";
            }
        });
        assertTrue(page.startsWith("<!doctype html>"));
        assertTrue(page.contains(Baygo.TEAM_NAME));
        assertTrue(page.contains("BAYGO " + Baygo.VERSION));
        assertTrue(page.contains("What the software does"));
        assertTrue(page.contains("Safety"));
        assertTrue(page.contains("Robot hardware"));
        assertTrue(page.contains("Testing"));
        assertTrue("practice bests, marked as simulated", page.contains("Driver practice (simulated)"));
        assertTrue(page.contains("7.4 s"));
        assertTrue("names are escaped", page.contains("&lt;Ali&gt;"));
        assertFalse(page.contains("<Ali>"));
        assertFalse("no scripts beyond the print button", page.contains("<script"));
        assertTrue(page.endsWith("</html>"));

        assertTrue("robot dashboards have no practice section",
                !JudgesSummary.html(null).contains("Driver practice (simulated)"));
        assertEquals("a &amp; b &quot;c&quot;", JudgesSummary.escape("a & b \"c\""));
    }
}
