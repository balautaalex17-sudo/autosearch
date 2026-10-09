import org.firstinspires.ftc.teamcode.Auto.BallSearchController;
import org.firstinspires.ftc.teamcode.Auto.BallSearchController.*;
import java.util.*;

/** Disposable pixel measurements. Fixture stop areas are not robot calibration values. */
public class BallSearchControllerTest {
    static int checks;
    static final Pose ORIGIN = new Pose(0, 0, 0);
    static final List<Target> NONE = Collections.emptyList();
    static Target ball(double area, double offset) {
        return new Target("ball", 160 + offset, 120, Math.sqrt(area / Math.PI), area, 320, 240);
    }
    static List<Target> targets(Target... t) { return Arrays.asList(t); }
    static Settings settings() {
        Settings s = new Settings(); s.stopBlobAreaPixels = 2400; return s;
    }
    static BallSearchController controller() { return new BallSearchController(settings()); }
    static void check(boolean value, String message) {
        checks++; if (!value) throw new AssertionError(message);
    }
    static void near(double a, double b, String message) {
        check(Math.abs(a - b) < 1e-8, message + ": " + a + " != " + b);
    }
    static void stopped(Command c, String message) { check(c.forward == 0 && c.turn == 0, message); }
    static void calibration() {
        check(Double.isNaN(new Settings().stopBlobAreaPixels), "no invented default stop area");
        stopped(new BallSearchController(new Settings()).update(0, ORIGIN, targets(ball(900, 0)), true),
                "uncalibrated automatic attempt cannot move");
        for (double invalid : new double[]{Double.NaN, Double.POSITIVE_INFINITY, -1, 0, 49, 20001}) {
            Settings s = settings(); s.stopBlobAreaPixels = invalid;
            BallSearchController c = new BallSearchController(s);
            stopped(c.update(0, ORIGIN, NONE, true), "invalid measured area cannot move");
            check(c.getState() == State.STOPPED, "invalid threshold latched");
        }
        for (double valid : new double[]{50, 600, 2400, 20000})
            check(BallSearchController.isValidStopArea(valid), "sample area bounds inclusive");
        near(BallSearchController.measureStopArea(targets(ball(1800, 0), ball(500, 50)), .08),
                1800, "calibration copies largest centered raw area");
        for (List<Target> rejected : Arrays.asList(NONE, targets(ball(900, 30)),
                targets(new Target("ball", 160, 205, 20, 900, 320, 240)), targets((Target)null)))
            check(Double.isNaN(BallSearchController.measureStopArea(rejected, .08)),
                    "calibration needs a centered complete valid circle");
        check(Double.isNaN(BallSearchController.measureStopArea(null, .08)), "null calibration frame rejected");
    }
    static void selectionAndApproach() {
        BallSearchController c = controller();
        Command cmd = c.update(0, ORIGIN, targets(ball(450, 0), ball(900, 50)), true);
        near(c.getTrackedTarget().areaPixels, 900, "largest area selected");
        check(cmd.forward == 0 && cmd.turn > 0 && cmd.turn <= .25, "right turn before approach");
        c = controller();
        cmd = c.update(0, ORIGIN, targets(ball(900, -50)), true);
        check(cmd.forward == 0 && cmd.turn < 0, "left turn before approach");
        c = controller();
        stopped(c.update(0, ORIGIN, targets(ball(900, 0)), true), "centered ball does not rotate");
        cmd = c.update(.16, ORIGIN, targets(ball(900, 0)), true);
        check(cmd.forward > 0 && cmd.forward <= .2, "bounded approach after alignment hold");
        double initialPower = cmd.forward;
        c.update(.2, new Pose(100, 80, .3), targets(ball(1800, 0)), true);
        check(c.getState() == State.APPROACHING, "target uses pixels, not odometry-derived ball distance");
        check(c.update(.22, ORIGIN, targets(ball(2200, 0)), true).forward < initialPower,
                "larger image slows approach");
        stopped(c.update(.3, ORIGIN, targets(ball(2400, 0)), true), "measured stop area ends approach");
        check(c.getState() == State.ARRIVED, "arrival recorded at measured image size");
        stopped(c.update(.31, ORIGIN, targets(ball(600, 40)), true), "arrival remains stopped while held");
        for (double area : new double[]{2400, 3000, 6000}) {
            c = controller();
            stopped(c.update(0, ORIGIN, targets(ball(area, 0)), true), "already large ball confirms alignment");
            stopped(c.update(.16, ORIGIN, targets(ball(area, 0)), true), "already large ball never advances");
            check(c.getState() == State.ARRIVED, "already large ball reaches threshold");
        }
        c = controller();
        c.update(0, ORIGIN, targets(ball(900, 0)), true);
        c.update(.16, ORIGIN, targets(ball(900, 0)), true);
        cmd = c.update(.2, ORIGIN, targets(ball(900, 50)), true);
        check(c.getState() == State.ALIGNING && cmd.forward == 0 && cmd.turn > 0,
                "large pixel offset stops and realigns");
        c = controller();
        c.update(0, ORIGIN, targets(ball(900, 0)), true);
        c.update(.16, ORIGIN, targets(ball(900, 0)), true);
        cmd = c.update(.2, ORIGIN, targets(ball(900, 5)), true);
        check(cmd.forward > 0 && cmd.turn > 0, "small pixel offset permits steering");
        c = controller();
        List<Target> clipped = targets(new Target("ball", 160, 205, 20, 900, 320, 240));
        c.update(0, ORIGIN, clipped, true);
        stopped(c.update(.16, ORIGIN, clipped, true), "incomplete ROI area cannot advance blindly");
    }
    static BallSearchController locked() {
        BallSearchController c = controller();
        c.update(0, ORIGIN, targets(ball(900, 0)), true);
        c.update(.16, ORIGIN, targets(ball(900, 0)), true); return c;
    }
    static void identity() {
        BallSearchController c = controller();
        c.update(0, ORIGIN, targets(ball(900, 0), ball(450, 40)), true);
        c.update(.16, ORIGIN, targets(ball(1100, 40), ball(900, 0)), true);
        near(c.getTrackedTarget().centerX, 160, "new larger neighbor does not replace selected ball");
        stopped(c.update(.2, ORIGIN, targets(ball(1100, 40)), true), "known neighbor cannot replace vanished ball");
        check(c.getTrackedTarget() == null, "lost target not reported as present");
        stopped(c.update(.61, ORIGIN, NONE, true), "target loss returns to search without blind forward motion");
        check(c.getState() == State.SEARCHING, "new search after loss");
        for (double secondOffset : new double[]{8, 10, 12}) {
            List<Target> candidates = targets(ball(900, -8), ball(900, secondOffset), ball(900, 35));
            for (int[] order : new int[][]{{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}}) {
                c = locked();
                stopped(c.update(.2, ORIGIN, targets(candidates.get(order[0]), candidates.get(order[1]),
                        candidates.get(order[2])), true), "ambiguous matches stop independent of list order");
                check(c.getTrackedTarget() == null, "ambiguous candidates not accepted");
                stopped(c.update(.21, ORIGIN, targets(ball(900, 0)), true), "recovery confirms alignment again");
                check(c.update(.37, ORIGIN, targets(ball(900, 0)), true).forward > 0,
                        "unambiguous original recovers");
            }
        }
        for (boolean reverse : new boolean[]{false, true}) {
            c = locked(); List<Target> candidates = targets(ball(900, 0), ball(900, 20));
            if (reverse) Collections.reverse(candidates);
            check(c.update(.2, ORIGIN, candidates, true).forward > 0, "clear match still works");
            near(c.getTrackedTarget().centerX, 160, "clear match independent of order");
        }
        c = controller();
        List<Target> neighbors = targets(ball(900, 0), ball(800, 18), ball(700, -18));
        c.update(0, ORIGIN, neighbors, true); c.update(.16, ORIGIN, neighbors, true);
        c.update(.18, ORIGIN, targets(ball(900, 0)), true);
        stopped(c.update(.2, ORIGIN, targets(ball(800, 18)), true), "occluded known neighbor remembered");
        c = locked();
        stopped(c.update(.2, ORIGIN, targets(ball(900, 100)), true), "sudden unmatched jump cannot substitute target");
        c = locked();
        stopped(c.update(.2, ORIGIN, targets(ball(4000, 0)), true), "implausible abrupt size jump rejected");
        c = controller(); List<Target> crowd = new ArrayList<>();
        for (int i=0; i<66; i++) crowd.add(ball(1000-i, i));
        stopped(c.update(0, ORIGIN, crowd, true), "competitor capacity cannot overflow silently");
        check(c.getState() == State.STOPPED, "crowded association halts");
    }
    static Target at(double x, double area) { return ball(area, x - 160); }
    static void movingSceneIdentity() {
        for (boolean mirror : new boolean[]{false, true}) {
            for (boolean reverse : new boolean[]{false, true}) {
                double direction = mirror ? -1 : 1;
                Target old = at(160 + direction * 60, 120), neighbor = at(160 + direction * 100, 115);
                List<Target> before = targets(old, neighbor);
                if (reverse) Collections.reverse(before);
                BallSearchController c = controller();
                c.update(0, ORIGIN, before, true);
                Target selected = at(old.centerX - direction * 24, 120);
                Target other = at(neighbor.centerX - direction * 24, 115);
                List<Target> shifted = targets(selected, other);
                if (reverse) Collections.reverse(shifted);
                Command command = c.update(.167, ORIGIN, shifted, true);
                check(c.getTrackedTarget() == selected, "common camera movement preserves chosen identity");
                check(command.forward == 0, "off-center shifted target still aligns before advancing");
                for (Target lone : new Target[]{selected, other}) {
                    c = controller(); c.update(0, ORIGIN, before, true);
                    stopped(c.update(.167, ORIGIN, targets(lone), true), "one survivor cannot prove prior identity");
                    check(c.getTrackedTarget() == null, "uncertain survivor not reported as original");
                }
            }
        }
        for (double shift : new double[]{-24, 0, 24}) {
            for (int[] order : new int[][]{{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}}) {
                Target[] initial = {at(160,130), at(200,120), at(240,115)};
                BallSearchController c = controller();
                c.update(0, ORIGIN, targets(initial[order[0]],initial[order[1]],initial[order[2]]), true);
                Target n1 = at(200+shift,120), n2 = at(240+shift,115);
                List<Target> survivors = order[0] % 2 == 0 ? targets(n1,n2) : targets(n2,n1);
                stopped(c.update(.167, ORIGIN, survivors, true), "neighbor-only scene cannot fabricate original target");
                check(c.getTrackedTarget() == null, "selected-absent explanation rejects substitution");
                Target recovered = at(160+shift,130);
                Command command = c.update(.25, ORIGIN, targets(n2,recovered,n1), true);
                check(c.getTrackedTarget() == recovered && command.forward == 0,
                        "true original reacquires with alignment confirmation");
            }
        }
        BallSearchController c = controller();
        c.update(0, ORIGIN, targets(at(160,130),at(200,120),at(240,115),at(80,60)), true);
        Target selected = at(136,130);
        c.update(.1, ORIGIN, targets(at(56,60),at(216,115),selected,at(176,120)), true);
        check(c.getTrackedTarget() == selected, "four-ball image translation keeps identity");
        selected = at(142,130);
        c.update(.2, ORIGIN, targets(at(222,115),at(182,120),selected), true);
        check(c.getTrackedTarget() == selected, "temporarily hidden competitor is not false scene evidence");
        stopped(c.update(.3, ORIGIN, targets(at(185,120),at(225,115)), true),
                "translated remembered scene still recognizes original loss");
        selected = at(145,130);
        c.update(.35, ORIGIN, targets(selected,at(185,120),at(225,115),at(65,60)), true);
        check(c.getTrackedTarget() == selected, "translated ghost and original can return together");
    }
    static BallSearchController fullScan() {
        BallSearchController c = controller();
        c.update(0, ORIGIN, NONE, true);
        c.update(1, new Pose(0,0,-Math.PI/2), NONE, true);
        c.update(2, new Pose(0,0,-Math.PI), NONE, true);
        c.update(3, new Pose(0,0,Math.PI/2), NONE, true);
        stopped(c.update(4, ORIGIN, NONE, true), "scan complete pauses before relocating");
        check(c.getState() == State.RELOCATING, "full scan handles heading wrap"); return c;
    }
    static void faultsAndSearch() {
        BallSearchController c = locked();
        stopped(c.update(.2, ORIGIN, NONE, true), "loss immediately removes power");
        stopped(c.update(.61, ORIGIN, NONE, true), "loss timeout removes power");
        Command cmd = c.update(.62, ORIGIN, NONE, true);
        check(cmd.forward == 0 && cmd.turn > 0, "lost ball triggers scan");
        c = locked();
        stopped(c.update(.2, ORIGIN, targets(ball(900,0)), false), "stale image stops immediately");
        stopped(c.update(1.21, ORIGIN, targets(ball(900,0)), false), "long camera fault halts");
        check(c.getState() == State.STOPPED, "fault latches stop");
        stopped(c.update(1.3, ORIGIN, targets(ball(900,0)), true), "healthy camera cannot restart latched attempt");
        c = fullScan(); cmd = c.update(4.1, ORIGIN, NONE, true);
        check(cmd.forward > 0 && cmd.turn == 0, "short search relocation");
        stopped(c.update(4.5, new Pose(6,0,0), NONE, true), "Pinpoint bounds robot relocation only");
        check(c.getState() == State.SEARCHING, "scan resumes after relocation");
        c = fullScan();
        check(c.update(4.1, ORIGIN, targets(ball(900,40)), true).forward == 0,
                "visible ball interrupts relocation");
        c = fullScan(); stopped(c.update(6.1, ORIGIN, NONE, true), "stalled relocation times out");
        c = controller(); c.update(0, ORIGIN, NONE, true);
        stopped(c.update(12, ORIGIN, NONE, true), "stalled scan times out");
        c = locked(); stopped(c.update(28, ORIGIN, targets(ball(900,0)), true), "attempt bounded by 28 seconds");
        c = controller(); stopped(c.update(0, new Pose(Double.NaN,0,0), NONE, true), "invalid pose halts");
        c = controller(); stopped(c.update(Double.NaN, ORIGIN, NONE, true), "invalid clock halts");
        c = controller(); c.update(1, ORIGIN, NONE, true);
        stopped(c.update(.5, ORIGIN, NONE, true), "backward time halts");
        c = controller(); c.update(0, ORIGIN, targets(ball(Double.NaN,0), ball(49,0), ball(20001,0), ball(900,0)), true);
        near(c.getTrackedTarget().areaPixels, 900, "invalid areas excluded");
        c = controller(); cmd = c.update(0, ORIGIN, null, true);
        check(cmd.forward == 0 && cmd.turn > 0, "null list treated as empty image");
    }
    public static void main(String[] args) {
        calibration(); selectionAndApproach(); identity(); movingSceneIdentity(); faultsAndSearch();
        System.out.println("PASS: " + checks + " measured-area, pixel tracking, target identity, approach and search checks");
    }
}
