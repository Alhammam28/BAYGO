package com.baymax.baygo.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.File;
import java.nio.file.Files;
import java.util.List;
import java.util.Map;

/** The battery book: numbered batteries, their runs, which one needs a charge and which one is weak. */
public class BatteryBookTest {
    private static void run(BatteryBook book, double rest, double lowest, double end) {
        book.sample(rest);                    // INIT, standing still
        book.startRun("TeleOp");
        book.sample(rest - 0.2);
        book.sample(lowest);
        book.sample(end);
        book.endRun();
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> battery(BatteryBook book, int number) {
        for (Map<String, Object> battery : (List<Map<String, Object>>) book.toMap().get("batteries")) {
            if (((Number) battery.get("number")).intValue() == number) {
                return battery;
            }
        }
        throw new AssertionError("no battery " + number);
    }

    @Test
    public void everyBatteryKeepsItsRunsAndGetsAdvice() throws Exception {
        BatteryBook book = new BatteryBook();
        book.settings.minRunSeconds = 0;
        File file = new File(Files.createTempDirectory("baygo-batteries").toFile(), "batteries.json");
        book.setFile(file);
        assertEquals(0, book.inRobot());
        assertTrue(book.describeInRobot().contains("not chosen"));

        // No battery chosen: the run is not kept.
        run(book, 13.5, 11.5, 13.0);
        assertEquals(0, ((Number) battery(book, 1).get("runs")).intValue());

        book.select(1);
        run(book, 13.6, 11.8, 13.1);
        Map<String, Object> first = battery(book, 1);
        assertEquals(1, ((Number) first.get("runs")).intValue());
        assertEquals(13.6, ((Number) first.get("start")).doubleValue(), 1e-9);
        assertEquals(11.8, ((Number) first.get("min")).doubleValue(), 1e-9);
        assertEquals(1.8, ((Number) first.get("drop")).doubleValue(), 1e-9);
        assertEquals("OK", first.get("status"));
        assertEquals(Boolean.TRUE, first.get("inRobot"));

        // Battery 2 ends low: charge it.
        assertEquals(2, book.next());
        run(book, 13.0, 11.4, 12.3);
        assertEquals("CHARGE", battery(book, 2).get("status"));

        // Battery 3 drops far more than battery 1 under the same driving: check it.
        book.select(3);
        run(book, 13.5, 10.6, 12.9);
        Map<String, Object> weak = battery(book, 3);
        assertEquals(weak.get("advice").toString(), "WEAK", weak.get("status"));

        // Falling under the brownout line is always WEAK.
        book.select(4);
        run(book, 13.2, 8.7, 12.8);
        assertEquals("WEAK", battery(book, 4).get("status"));

        // Y wraps around after the last battery.
        book.settings.batteries = 4;
        assertEquals(1, book.next());

        BatteryBook again = new BatteryBook();
        again.setFile(file);
        assertEquals(1, again.inRobot());
        assertEquals(1, ((Number) battery(again, 3).get("runs")).intValue());
        again.forget(3);
        assertEquals(0, ((Number) battery(again, 3).get("runs")).intValue());
    }
}
