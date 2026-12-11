package com.baymax.baygo.dashboard;

import com.baymax.baygo.Baygo;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * A one-page summary of the robot software for judges and the engineering portfolio, made from
 * what the dashboard already knows: the library version, the robot's parts, the test log, the
 * precision report, the battery book and the practice leaderboards. Served at /summary as a
 * printable page (English, light, no scripts).
 */
public final class JudgesSummary {
    /** Features of the library, as they work in the code. */
    private static final String[][] FEATURES = {
            {"Path following", "Bezier and line paths with a PIDF follower for heading, sideways error and the "
                    + "distance left, braking from measured deceleration, and a hold at the end of every path."},
            {"Auto-tuning", "BAYGO 15 tunes the follower on the field by itself: it measures the friction "
                    + "feedforward, then improves the heading, sideways and drive controllers one after the other "
                    + "until they stop getting better, then the spot lock. The team keeps or drops every change."},
            {"Auto Planner", "Autos are planned on the dashboard on the season's field and run there with the "
                    + "real follower on a simulated robot before they reach the robot."},
            {"Aiming", "The field is split in two halves: the robot aims at the CELL of the half it is in, "
                    + "follows the HIVE when it tips and computes distance, turret angle and flywheel speed."},
            {"Spot lock", "One button drives the robot to a spot (shooting, PARK or right here) and holds it "
                    + "there against pushing; the same button gives control back."},
            {"BAYMAX care", "Watches the robot during every run: a log of every problem with its time, a "
                    + "0 to 10 pain scale, and less TeleOp power while the battery sags so the hubs do not brown out."},
            {"Wheel slip", "Compares the drive encoders with the odometry: spinning wheels are reported and the "
                    + "power is eased until they grip again (traction control)."},
            {"Test log", "Every run that follows paths gets a test number with the values changed since the test "
                    + "before and how close each path ended, so the best values can be restored."},
            {"Driver practice", "Drivers practice on the laptop with the real TeleOp code on a simulated robot, "
                    + "with timed challenges and leaderboards."},
    };

    /** What keeps the robot and the field safe, as it works in the code. */
    private static final String[] SAFETY = {
            "Odometry that returns garbage stops the drive motors instead of driving blind.",
            "Sudden jumps in the odometry are ignored and counted.",
            "Slides, lifts and arms switch their motors off when they stall, and keep soft limits set by hand.",
            "Low battery care lowers TeleOp power while the battery sags.",
            "Spinning wheels are detected and the power eased (traction control).",
            "Button clashes and a missing start pose are reported in INIT, before the match.",
    };

    private JudgesSummary() {
    }

    /** The page. {@code practice} may be null (robot dashboards have no practice simulator). */
    public static String html(DashboardPractice practice) {
        StringBuilder page = new StringBuilder(16000);
        String team = Baygo.TEAM_NAME + " #" + Baygo.TEAM_NUMBER;
        String today = new SimpleDateFormat("d MMM yyyy", Locale.US).format(new Date());
        page.append("<!doctype html><html lang=\"en\"><head><meta charset=\"utf-8\">")
                .append("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">")
                .append("<title>").append(escape(team)).append(" - robot software summary</title><style>")
                .append(STYLE).append("</style></head><body><main>");
        page.append("<header><div><h1>").append(escape(team)).append("</h1><p class=\"sub\">Robot software summary, ")
                .append("BAYGO ").append(escape(Baygo.VERSION)).append(", ").append(escape(today)).append("</p></div>")
                .append("<button class=\"print\" type=\"button\" onclick=\"window.print()\">Print</button></header>");

        page.append("<section><h2>What the software does</h2><dl class=\"features\">");
        for (String[] feature : FEATURES) {
            page.append("<dt>").append(escape(feature[0])).append("</dt><dd>").append(escape(feature[1])).append("</dd>");
        }
        page.append("</dl></section>");

        page.append("<section><h2>Safety</h2><ul>");
        for (String line : SAFETY) {
            page.append("<li>").append(escape(line)).append("</li>");
        }
        page.append("</ul></section>");

        appendParts(page);
        appendTests(page);
        appendPrecision(page);
        appendBatteries(page);
        appendPractice(page, practice);

        page.append("<footer>Made by the BAYGO Dashboard from the team's own runs. Numbers come from the robot's ")
                .append("test log, precision report and battery book; simulated results are marked.</footer>")
                .append("</main></body></html>");
        return page.toString();
    }

    private static void appendParts(StringBuilder page) {
        List<Map<String, Object>> parts = BaygoDashboard.parts();
        page.append("<section><h2>Robot hardware</h2>");
        if (parts.isEmpty()) {
            page.append("<p class=\"none\">No parts registered yet: they appear after an OpMode with BaygoRobot runs.</p>");
        } else {
            page.append("<table><tr><th>Part</th><th>Details</th></tr>");
            for (Map<String, Object> part : parts) {
                page.append("<tr><td class=\"name\">").append(escape(String.valueOf(part.get("name")))).append("</td><td>");
                Object info = part.get("info");
                if (info instanceof Map) {
                    List<String> details = new ArrayList<>();
                    for (Map.Entry<?, ?> entry : ((Map<?, ?>) info).entrySet()) {
                        details.add(escape(entry.getKey() + ": " + entry.getValue()));
                    }
                    page.append(String.join("<br>", details));
                }
                page.append("</td></tr>");
            }
            page.append("</table>");
        }
        page.append("</section>");
    }

    @SuppressWarnings("unchecked")
    private static void appendTests(StringBuilder page) {
        Map<String, Object> log = BaygoDashboard.testLog().toMap();
        List<Object> tests = log.get("tests") instanceof List ? (List<Object>) log.get("tests") : new ArrayList<>();
        page.append("<section><h2>Testing</h2>");
        if (tests.isEmpty()) {
            page.append("<p class=\"none\">No tests in the test log yet.</p></section>");
            return;
        }
        Map<String, Integer> runs = new LinkedHashMap<>();
        Map<String, Map<String, Object>> best = new LinkedHashMap<>();
        for (Object item : tests) {
            if (!(item instanceof Map)) {
                continue;
            }
            Map<String, Object> test = (Map<String, Object>) item;
            String opMode = String.valueOf(test.get("opMode"));
            runs.put(opMode, (runs.containsKey(opMode) ? runs.get(opMode) : 0) + 1);
            if (Boolean.TRUE.equals(test.get("best"))) {
                best.put(opMode, test);
            }
        }
        page.append("<p>").append(tests.size()).append(" numbered tests in the test log. The best test of each OpMode:</p>")
                .append("<table><tr><th>OpMode</th><th>Tests</th><th>Best</th><th>Mean end error</th><th>Worst</th>")
                .append("<th>Mean path time</th></tr>");
        for (Map.Entry<String, Integer> entry : runs.entrySet()) {
            Map<String, Object> test = best.get(entry.getKey());
            page.append("<tr><td class=\"name\">").append(escape(entry.getKey())).append("</td><td>").append(entry.getValue())
                    .append("</td>");
            if (test == null) {
                page.append("<td colspan=\"4\">-</td>");
            } else {
                page.append("<td>test ").append(escape(String.valueOf(test.get("number")))).append("</td><td>")
                        .append(inches(test.get("meanError"))).append("</td><td>").append(inches(test.get("worstError")))
                        .append("</td><td>").append(seconds(test.get("meanSeconds"))).append("</td>");
            }
            page.append("</tr>");
        }
        page.append("</table></section>");
    }

    @SuppressWarnings("unchecked")
    private static void appendPrecision(StringBuilder page) {
        Map<String, Object> report = BaygoDashboard.precision().toMap();
        List<Object> points = report.get("points") instanceof List ? (List<Object>) report.get("points") : new ArrayList<>();
        page.append("<section><h2>Precision</h2>");
        if (points.isEmpty()) {
            page.append("<p class=\"none\">No points measured yet.</p></section>");
            return;
        }
        Object tolerance = report.get("tolerance") instanceof Map
                ? ((Map<String, Object>) report.get("tolerance")).get("position") : null;
        page.append("<p>Where the robot stopped at each named point, over every autonomous run")
                .append(tolerance == null ? "" : " (on target: within " + escape(String.valueOf(tolerance)) + " in)")
                .append(".</p><table><tr><th>Point</th><th>OpMode</th><th>Runs</th><th>Mean error</th><th>Worst</th>")
                .append("<th>On target</th></tr>");
        for (Object item : points) {
            if (!(item instanceof Map)) {
                continue;
            }
            Map<String, Object> point = (Map<String, Object>) item;
            page.append("<tr><td class=\"name\">").append(escape(String.valueOf(point.get("name")))).append("</td><td>")
                    .append(escape(String.valueOf(point.get("opMode")))).append("</td><td>")
                    .append(escape(String.valueOf(point.get("runs")))).append("</td><td>").append(inches(point.get("mean")))
                    .append("</td><td>").append(inches(point.get("worst"))).append("</td><td>")
                    .append(percent(point.get("inside"))).append("</td></tr>");
        }
        page.append("</table></section>");
    }

    @SuppressWarnings("unchecked")
    private static void appendBatteries(StringBuilder page) {
        Map<String, Object> book = BaygoDashboard.batteries().toMap();
        List<Object> batteries = book.get("batteries") instanceof List ? (List<Object>) book.get("batteries") : new ArrayList<>();
        List<Map<String, Object>> used = new ArrayList<>();
        for (Object item : batteries) {
            if (item instanceof Map && TestLog.number(((Map<String, Object>) item).get("runs")) > 0) {
                used.add((Map<String, Object>) item);
            }
        }
        page.append("<section><h2>Batteries</h2>");
        if (used.isEmpty()) {
            page.append("<p class=\"none\">No battery runs recorded yet.</p></section>");
            return;
        }
        page.append("<table><tr><th>Battery</th><th>Runs</th><th>Last start</th><th>Lowest</th><th>Status</th></tr>");
        for (Map<String, Object> battery : used) {
            page.append("<tr><td class=\"name\">#").append(escape(String.valueOf(battery.get("number")))).append("</td><td>")
                    .append(escape(String.valueOf(battery.get("runs")))).append("</td><td>").append(volts(battery.get("start")))
                    .append("</td><td>").append(volts(battery.get("min"))).append("</td><td>")
                    .append(escape(String.valueOf(battery.get("status")))).append(": ")
                    .append(escape(String.valueOf(battery.get("advice")))).append("</td></tr>");
        }
        page.append("</table></section>");
    }

    @SuppressWarnings("unchecked")
    private static void appendPractice(StringBuilder page, DashboardPractice practice) {
        if (practice == null) {
            return;
        }
        Object parsed;
        try {
            parsed = JsonReader.parse(practice.challengesJson());
        } catch (RuntimeException e) {
            return;
        }
        if (!(parsed instanceof Map) || !(((Map<String, Object>) parsed).get("challenges") instanceof List)) {
            return;
        }
        StringBuilder rows = new StringBuilder();
        for (Object item : (List<Object>) ((Map<String, Object>) parsed).get("challenges")) {
            if (!(item instanceof Map)) {
                continue;
            }
            Map<String, Object> challenge = (Map<String, Object>) item;
            List<Object> board = challenge.get("board") instanceof List ? (List<Object>) challenge.get("board") : null;
            if (board == null || board.isEmpty() || !(board.get(0) instanceof Map)) {
                continue;
            }
            Map<String, Object> first = (Map<String, Object>) board.get(0);
            double result = TestLog.number(first.get("result"));
            String unit = String.valueOf(challenge.get("unit"));
            rows.append("<tr><td class=\"name\">").append(escape(String.valueOf(challenge.get("label")))).append("</td><td>")
                    .append(escape("s".equals(unit) ? String.format(Locale.US, "%.1f s", result)
                            : String.format(Locale.US, "%d %s", Math.round(result), unit)))
                    .append("</td><td>").append(escape(String.valueOf(first.get("driver")))).append("</td><td>")
                    .append(board.size()).append("</td></tr>");
        }
        if (rows.length() == 0) {
            return;
        }
        page.append("<section><h2>Driver practice (simulated)</h2><p>Best results of the timed driver challenges, ")
                .append("driven on the laptop with the real TeleOp code on a simulated robot.</p>")
                .append("<table><tr><th>Challenge</th><th>Best</th><th>Driver</th><th>Results kept</th></tr>")
                .append(rows).append("</table></section>");
    }

    private static String inches(Object value) {
        double number = TestLog.number(value);
        return Double.isNaN(number) ? "-" : String.format(Locale.US, "%.2f in", number);
    }

    private static String seconds(Object value) {
        double number = TestLog.number(value);
        return Double.isNaN(number) ? "-" : String.format(Locale.US, "%.1f s", number);
    }

    private static String volts(Object value) {
        double number = TestLog.number(value);
        return Double.isNaN(number) ? "-" : String.format(Locale.US, "%.2f V", number);
    }

    private static String percent(Object value) {
        double number = TestLog.number(value);
        return Double.isNaN(number) ? "-" : String.format(Locale.US, "%.0f %%", 100 * number);
    }

    static String escape(String text) {
        if (text == null) {
            return "";
        }
        StringBuilder escaped = new StringBuilder(text.length() + 16);
        for (char c : text.toCharArray()) {
            switch (c) {
                case '<':
                    escaped.append("&lt;");
                    break;
                case '>':
                    escaped.append("&gt;");
                    break;
                case '&':
                    escaped.append("&amp;");
                    break;
                case '"':
                    escaped.append("&quot;");
                    break;
                default:
                    escaped.append(c);
            }
        }
        return escaped.toString();
    }

    private static final String STYLE = ""
            + ":root{color-scheme:light}"
            + "body{margin:0;background:#f4f4f2;color:#18181A;font:15px/1.5 Alexandria,'Segoe UI',system-ui,Arial,sans-serif}"
            + "main{max-width:880px;margin:24px auto;background:#fff;padding:32px 40px;border-radius:12px;"
            + "box-shadow:0 2px 12px rgba(0,0,0,.08)}"
            + "header{display:flex;align-items:flex-start;justify-content:space-between;gap:16px;"
            + "border-bottom:4px solid #D1242A;padding-bottom:12px;margin-bottom:8px}"
            + "h1{margin:0;font-size:26px}h2{font-size:17px;margin:22px 0 8px;color:#D1242A}"
            + ".sub{margin:2px 0 0;color:#55555c}"
            + ".print{background:#D1242A;color:#fff;border:0;border-radius:8px;padding:8px 16px;font:inherit;cursor:pointer}"
            + "dl.features{display:grid;grid-template-columns:150px 1fr;gap:6px 16px;margin:0}"
            + "dt{font-weight:700}dd{margin:0}"
            + "ul{margin:0;padding-left:20px}"
            + "table{width:100%;border-collapse:collapse;font-size:13.5px}"
            + "th,td{text-align:left;padding:5px 8px;border-bottom:1px solid #e4e4e0;vertical-align:top}"
            + "th{background:#f4f4f2;font-weight:700}td.name{font-weight:600}"
            + ".none{color:#77777d}"
            + "footer{margin-top:24px;padding-top:10px;border-top:1px solid #e4e4e0;color:#77777d;font-size:12.5px}"
            + "@media print{body{background:#fff}main{box-shadow:none;margin:0;max-width:none;padding:0}.print{display:none}"
            + "section{break-inside:avoid}}"
            + "@media (max-width:640px){main{padding:20px}dl.features{grid-template-columns:1fr}}";
}
