import org.firstinspires.ftc.teamcode.launcher.LaunchSequence;

/** Scripted scenarios for the intake preload (no physics; beam and RPM are scripted). */
public class PreloadSim {
    interface Script { boolean beam(double t); double rpm(double t); }

    public static void main(String[] a) {
        // A: ball 1 staged at the beam; it leaves the beam at 0.15 s; ball 2 reaches the beam at
        // 0.30 s (preloaded) and stays; shot 1 dip at 0.37 s; ball 2 leaves the beam at 0.75 s,
        // shot 2 dip at 0.97 s.
        run("A: preloaded ball waits at the beam", new Script() {
            public boolean beam(double t) { return t < 0.15 || (t >= 0.30 && t < 0.75); }
            public double rpm(double t) { return dip(t, 0.37) + dip(t, 0.97) + 2500; }
        });
        // B: ball 2 goes straight past the beam (0.30-0.34 s) before shot 1 at 0.37 s; shot 2 dip
        // at 0.62 s.
        missed();
        run("B: two balls in the uptake", new Script() {
            public boolean beam(double t) { return t < 0.15 || (t >= 0.30 && t < 0.34); }
            public double rpm(double t) { return dip(t, 0.37) + dip(t, 0.62) + 2500; }
        });
    }

    static void missed() {
        // C: ball leaves the beam at 0.15 s, its shot is never seen (no dip), nothing comes back
        // to the beam: the stuck reverse should count it and go back to loading.
        run("C: shot not seen, uptake empty", new Script() {
            public boolean beam(double t) { return t < 0.15; }
            public double rpm(double t) { return 2500; }
        });
        // D: ball really stuck: reverse brings it back to the beam at +0.3 s.
        run("D: real stuck ball", new Script() {
            public boolean beam(double t) { return t < 0.15 || (t > 1.15 && t < 1.25) || (t > 2.5 && t < 2.6); }
            public double rpm(double t) { return 2500; }
        });
    }

    /** A shot: -180 RPM at t0, recovering over 0.24 s. */
    static double dip(double t, double t0) {
        if (t < t0) return 0;
        double x = (t - t0) / 0.24;
        return x >= 1 ? 0 : -180 * (1 - x);
    }

    static void run(String name, Script s) {
        System.out.println("== " + name);
        LaunchSequence q = new LaunchSequence(true);
        double dt = 0.02;
        // flywheel ready first (held at speed)
        for (int i = 0; i < 20; i++) q.update(true, true, false, 2500, 2500, dt);
        LaunchSequence.State last = null;
        boolean lastPre = false;
        for (double t = 0; t < 4.0; t += dt) {
            LaunchSequence.State st = q.update(s.beam(t), true, false, 2500, s.rpm(t), dt);
            if (st != last || q.isIntakePreloading() != lastPre || q.wasShotThisLoop()
                    || q.didPreloadReachBeamThisLoop() || q.didSecondBallPassThisLoop()
                    || q.didBallPassThisLoop() || q.didAssumeShotThisLoop() || q.didUnjamStartThisLoop()) {
                System.out.printf("  %.2f %-9s beam=%-5b rpm=%4.0f preload=%-5b%s%s%s%s%s%s%n", t, st,
                        s.beam(t), s.rpm(t), q.isIntakePreloading(),
                        q.didBallPassThisLoop() ? " BALL_PASSED" : "",
                        q.didPreloadReachBeamThisLoop() ? " PRELOAD_AT_BEAM" : "",
                        q.didSecondBallPassThisLoop() ? " TWO_IN_UPTAKE" : "",
                        q.wasShotThisLoop() ? " SHOT#" + q.getShots() : "", q.didAssumeShotThisLoop() ? " ASSUMED_SHOT#" + q.getShots() : "", q.didUnjamStartThisLoop() ? " UNJAM" : "");
                last = st;
                lastPre = q.isIntakePreloading();
            }
        }
        System.out.printf("  shots %d, unjams %d%n", q.getShots(), q.getUnjams());
    }
}
