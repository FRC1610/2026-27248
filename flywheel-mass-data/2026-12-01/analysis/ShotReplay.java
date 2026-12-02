import org.firstinspires.ftc.teamcode.launcher.LaunchSequence;

import java.io.BufferedReader;
import java.io.FileReader;
import java.util.ArrayList;
import java.util.List;

/**
 * Feeds a Main 2026 log (beam, launch held, flywheel setpoint/actual) through LaunchSequence and
 * prints each ball leaving the beam and each shot it detects. The real run's uptake followed
 * the old code, so this checks detection on the measured dips, not the whole sequence.
 */
public class ShotReplay {
    public static void main(String[] a) throws Exception {
        BufferedReader in = new BufferedReader(new FileReader(a[0]));
        String[] h = in.readLine().split(",");
        int iT = idx(h, "t_s"), iB = idx(h, "beam_blocked"), iH = idx(h, "launch_held"),
                iS = idx(h, "setpoint_rpm"), iA = idx(h, "actual_rpm");
        List<String[]> rows = new ArrayList<>();
        for (String l; (l = in.readLine()) != null; ) rows.add(l.split(",", -1));
        LaunchSequence s = new LaunchSequence(false);
        double last = Double.NaN;
        int shots = 0, passes = 0;
        for (String[] r : rows) {
            double t = Double.parseDouble(r[iT]);
            double dt = Double.isNaN(last) ? 0 : t - last;
            last = t;
            boolean beam = r[iB].equals("1") || r[iB].equalsIgnoreCase("true");
            boolean held = r[iH].equals("1") || r[iH].equalsIgnoreCase("true");
            double sp = Double.parseDouble(r[iS]);
            double act = Double.parseDouble(r[iA]);
            s.update(beam, held && sp > 0, false, sp, act, dt);
            if (s.didBallPassThisLoop()) { passes++; System.out.printf("%7.2f ball left beam%n", t); }
            if (s.wasShotThisLoop()) { shots++; System.out.printf("%7.2f SHOT %d (rpm %.0f)%n", t, shots, act); }
        }
        System.out.printf("balls left beam %d, shots detected %d%n", passes, shots);
    }

    static int idx(String[] h, String n) {
        for (int i = 0; i < h.length; i++) if (h[i].equals(n)) return i;
        throw new IllegalArgumentException(n);
    }
}
