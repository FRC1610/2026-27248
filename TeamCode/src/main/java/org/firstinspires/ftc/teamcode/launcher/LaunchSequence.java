package org.firstinspires.ftc.teamcode.launcher;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Launch sequence state machine: ball loading and the hold-to-launch sequence for Main 2026. Pure logic, no hardware: call
 * {@link #update} once per loop and drive the intake/uptake from the returned {@link State}.
 * All timings and thresholds are read live from {@link LaunchTuning} (editable in Panels).
 *
 * <p>indexBeam1 is at the uptake entrance. A ball "staged" at the beam is blocking it; a ball
 * "pending" has moved past the beam into the uptake (blocked -> clear) and has not been shot.
 *
 * <ul>
 *   <li><b>Loading (launch not held):</b> while the intake runs forward, the uptake also runs
 *       until a ball is staged at the beam (or one is already pending). The uptake then stops;
 *       the intake keeps following the driver.
 *   <li><b>Launching (launch held, flywheel on):</b> one ball at a time. With a ball staged or
 *       pending, wait until the flywheel is ready (back within LAUNCH_READY_TOLERANCE_RPM below
 *       its setpoint after the previous shot) plus FEED_DELAY_AFTER_READY_SEC, then run the
 *       uptake with the intake stopped until the shot is detected. After a shot, pause
 *       LOAD_DELAY_AFTER_SHOT_SEC ({@link State#SETTLING}); then, with no ball, run the intake and
 *       uptake until the next ball is staged. Repeat.
 *   <li><b>Intake nudge:</b> the beam can see a ball that isn't touching the uptake rollers
 *       yet. While FEEDING or PUSHING with the ball still in the beam (not yet passed), the
 *       intake is pulsed: NUDGE_DELAY_SEC off, NUDGE_PULSE_SEC on, repeating until the ball
 *       leaves the beam ({@link #isIntakeNudging()}).
 *   <li><b>Shot:</b> the flywheel falling more than SHOT_DROP_RPM below its setpoint or its
 *       recent peak, whichever is higher (the peak decays at SHOT_PEAK_DECAY_RPM_PER_SEC), so a
 *       ball fed while the flywheel is overspeed still counts. Detection (re-)arms once the
 *       flywheel is back within SHOT_REARM_RPM of its setpoint, so spin-up does not count.
 *       With SHOT_NEEDS_BALL_PAST_BEAM, a drop only counts while a ball has passed the beam and
 *       not been launched yet. The flywheel must also be at least SHOT_REARM_RPM below its
 *       setpoint, so settling from an overshoot does not count.
 *   <li><b>Second ball in the uptake:</b> a ball can pass the beam before the one ahead of it is
 *       launched. It is remembered and becomes the pending ball after that shot, so its own shot
 *       counts too. If it then doesn't launch and reversing doesn't bring it back to the beam, it
 *       is forgotten (the two balls launched together and counted as one shot).
 *   <li><b>Pre-stage:</b> if launch starts with a ball already past the beam (it coasted into
 *       the uptake while loading), the uptake first reverses it back to the beam
 *       (REVERSING, {@link #isPrestaging()}) so it gets a running start, then it is fed normally.
 *       PRESTAGE_PENDING_BALL turns this off.
 *   <li><b>Stuck ball:</b> feeding for STUCK_TIMEOUT_SEC (from the start of feeding, or from
 *       the ball passing the beam) with no shot. The uptake reverses at UNJAM_POWER until the
 *       ball is seen at the beam again (at most STUCK_REVERSE_MAX_SEC), then pushes at
 *       STUCK_PUSH_POWER until the shot. If no shot within STUCK_PUSH_MAX_SEC it reverses and
 *       pushes again, up to MAX_UNJAMS_PER_BALL times, then stops ({@link State#STUCK}) until
 *       launch is released.
 *   <li><b>Intake jam (ball not reaching the beam):</b> while launching and LOADING with fewer
 *       than Constants.LAUNCH_BALL_CAPACITY shots this burst (so a ball should still be in the
 *       robot), if no ball reaches the beam within INTAKE_JAM_TIMEOUT_SEC the intake runs at
 *       INTAKE_UNJAM_POWER (reverse) for INTAKE_UNJAM_REVERSE_SEC, then forward again
 *       ({@link #isIntakeReversing()}), up to MAX_INTAKE_UNJAMS_PER_BALL times per ball; from
 *       the second pulse on a ball it uses INTAKE_UNJAM_STRONG_POWER for
 *       INTAKE_UNJAM_STRONG_REVERSE_SEC ({@link #getIntakeUnjamPower()}). After that it keeps
 *       loading forward.
 * </ul>
 */
public class LaunchSequence {
    /** What the intake and uptake should do this loop. */
    public enum State {
        /** No ball staged or pending and not loading: uptake off, intake follows the driver. */
        IDLE,
        /** Uptake forward (loading speed) until a ball is staged. Intake forward while launching. */
        LOADING,
        /** Launch not held, ball staged/pending: uptake off, intake follows the driver. */
        HOLDING,
        /** Launch held, ball staged/pending, flywheel not ready yet: uptake and intake off. */
        WAITING,
        /** Uptake forward (feed speed) until the shot; intake off (except nudges). */
        FEEDING,
        /** Launch held, just shot: pause LOAD_DELAY_AFTER_SHOT_SEC before loading. All off. */
        SETTLING,
        /**
         * Stuck ball or pre-stage: uptake reverse until the ball is back at the beam; intake off.
         */
        REVERSING,
        /** Stuck ball: uptake forward at STUCK_PUSH_POWER until the shot; intake off. */
        PUSHING,
        /** Retries used up: uptake and intake off until launch is released. */
        STUCK
    }

    private State state = State.IDLE;
    private boolean beamWasBlocked;
    private boolean ballPending = false;
    /** Balls that passed the beam behind the pending one, still to be launched. */
    private int ballsBehindPending = 0;
    /** The pending ball was one of ballsBehindPending: it may already have left with that shot. */
    private boolean pendingWasBehind = false;
    /**
     * The pending ball was fed past the beam in this launch and nothing has reversed since. Only
     * then is another ball at the beam a second one: a ball that coasted past while loading can
     * roll back to the beam and pass it twice (2026-12-10 logs).
     */
    private boolean pendingFedForward = false;
    /** A second ball reached the beam while pendingFedForward. */
    private boolean secondBallAtBeam = false;
    private boolean shotArmed = false;
    private boolean flywheelReady = false;
    /** Recent peak flywheel RPM, decaying at SHOT_PEAK_DECAY_RPM_PER_SEC (shot detection). */
    private double peakRpm = 0;
    /** A shot has happened since the flywheel was turned on (feed-early tolerance applies). */
    private boolean recoveringFromShot = false;
    private double readyHeldSec = 0;
    private double sinceShotSec = Double.POSITIVE_INFINITY;
    private double feedSec = 0;
    private double reverseSec = 0;
    private double pushSec = 0;
    private int unjamsThisBall = 0;
    private int shots = 0;
    private int unjams = 0;
    private double nudgeSec = 0;
    private boolean intakeNudging = false;
    private int nudges = 0;
    private boolean wasLaunchActive = false;
    /** REVERSING is a pre-stage (running start for a ball already past the beam), not an unjam. */
    private boolean prestaging = false;
    private int prestages = 0;
    /** Shots since launch (re)started; limits the intake jam-clear to balls still expected. */
    private int burstShots = 0;
    /** burstShots starts here on the next launch start (a retry's earlier shots); then 0. */
    private int shotsBeforeBurst = 0;
    // Intake jam-clear (ball stuck before the beam while loading during a launch).
    private double loadWaitSec = 0;
    private boolean intakeReversing = false;
    private double intakeReverseSec = 0;
    private int intakeUnjamsThisBall = 0;
    private int intakeUnjams = 0;
    // One-loop events, for logging.
    private boolean intakeUnjamThisLoop = false;
    private boolean prestageThisLoop = false;
    private boolean shotThisLoop = false;
    private boolean ballPassedThisLoop = false;
    private boolean unjamThisLoop = false;

    /** @param beamBlockedAtStart a ball in the beam at START is staged, not yet pending */
    public LaunchSequence(boolean beamBlockedAtStart) {
        this.beamWasBlocked = beamBlockedAtStart;
    }

    /**
     * Shots already fired before the next launch start (auto retry of a launch): they count
     * toward LAUNCH_BALL_CAPACITY for the intake jam-clear, so it doesn't reverse the intake
     * for balls that were already launched. Applies to the next launch start only.
     */
    public void setShotsBeforeBurst(int shots) {
        shotsBeforeBurst = Math.max(0, shots);
    }

    /**
     * Runs one step.
     *
     * @param beamBlocked   indexBeam1 sees a ball
     * @param launchActive   the launch command is held and the flywheel is on (and no emergency)
     * @param intakeForward the driver is running the intake forward
     * @param setpointRpm   commanded flywheel RPM (0 when off)
     * @param actualRpm     measured flywheel RPM
     * @param dtSec         seconds since the previous call
     */
    public State update(boolean beamBlocked, boolean launchActive, boolean intakeForward,
                        double setpointRpm, double actualRpm, double dtSec) {
        shotThisLoop = false;
        prestageThisLoop = false;
        ballPassedThisLoop = false;
        unjamThisLoop = false;
        intakeUnjamThisLoop = false;
        State next = step(beamBlocked, launchActive, intakeForward, setpointRpm, actualRpm, dtSec);
        updateNudge(beamBlocked, dtSec);
        updateIntakeUnjam(beamBlocked, launchActive, dtSec);
        return next;
    }

    /**
     * Intake jam-clear: while launching and LOADING with no ball at the beam or in the uptake, a
     * ball that should still be in the robot (fewer than LAUNCH_BALL_CAPACITY shots this burst)
     * but hasn't reached the beam within INTAKE_JAM_TIMEOUT_SEC gets a short intake reverse.
     */
    private void updateIntakeUnjam(boolean beamBlocked, boolean launchActive, double dtSec) {
        boolean waitingForBall = launchActive && state == State.LOADING && !beamBlocked
                && !ballPending;
        if (!waitingForBall) {
            loadWaitSec = 0;
            intakeReversing = false;
            // A ball arrived (or launch stopped): the next wait starts with fresh retries.
            if (beamBlocked || ballPending || !launchActive) intakeUnjamsThisBall = 0;
            return;
        }
        if (intakeReversing) {
            intakeReverseSec += dtSec;
            if (intakeReverseSec >= intakeUnjamReverseSec()) {
                intakeReversing = false;
                loadWaitSec = 0; // give the forward intake a full timeout again
            }
            return;
        }
        loadWaitSec += dtSec;
        if (LaunchTuning.INTAKE_UNJAM_ENABLED
                && burstShots < Constants.LAUNCH_BALL_CAPACITY
                && intakeUnjamsThisBall < LaunchTuning.MAX_INTAKE_UNJAMS_PER_BALL
                && loadWaitSec > LaunchTuning.INTAKE_JAM_TIMEOUT_SEC) {
            intakeReversing = true;
            intakeReverseSec = 0;
            intakeUnjamsThisBall++;
            intakeUnjams++;
            intakeUnjamThisLoop = true;
        }
    }

    /**
     * Intake nudge while the uptake feeds a ball that is still in the beam: off for
     * NUDGE_DELAY_SEC (give the rollers a chance), then on for NUDGE_PULSE_SEC, repeat.
     */
    private void updateNudge(boolean beamBlocked, double dtSec) {
        boolean ballNotOnRollers = (state == State.FEEDING || state == State.PUSHING)
                && beamBlocked && !ballPending;
        double cycle = LaunchTuning.NUDGE_DELAY_SEC + LaunchTuning.NUDGE_PULSE_SEC;
        if (!ballNotOnRollers || cycle <= 0) {
            nudgeSec = 0;
            intakeNudging = false;
            return;
        }
        nudgeSec += dtSec;
        boolean nudgeNow = nudgeSec % cycle >= LaunchTuning.NUDGE_DELAY_SEC;
        if (nudgeNow && !intakeNudging) nudges++;
        intakeNudging = nudgeNow;
    }

    private State step(boolean beamBlocked, boolean launchActive, boolean intakeForward,
                       double setpointRpm, double actualRpm, double dtSec) {
        boolean feedingForward = launchActive
                && (state == State.FEEDING || state == State.WAITING);
        if (!feedingForward) {
            pendingFedForward = false;
            secondBallAtBeam = false;
        }
        if (!beamWasBlocked && beamBlocked) secondBallAtBeam = ballPending && pendingFedForward;
        // A ball moved past the beam into the uptake.
        if (beamWasBlocked && !beamBlocked) {
            if (!ballPending) {
                ballPending = true;
                pendingWasBehind = false;
                pendingFedForward = feedingForward;
                ballPassedThisLoop = true;
                feedSec = 0; // stuck timer now measures the trip from the beam to the flywheel
            } else if (secondBallAtBeam) {
                ballsBehindPending++;
            }
            secondBallAtBeam = false;
        }
        beamWasBlocked = beamBlocked;

        // Shot detection and the "ready to feed" latch, only once the flywheel has reached speed.
        sinceShotSec += dtSec;
        if (setpointRpm > 0) {
            double underspeed = setpointRpm - actualRpm;
            // Measure the drop from the recent peak too, so a shot fed while the flywheel is
            // overspeed (overshoot, rebound) still counts. The slow decay lets the peak follow
            // the PID settling back down without that ever looking like a shot.
            peakRpm = Math.max(actualRpm,
                    peakRpm - Constants.SHOT_PEAK_DECAY_RPM_PER_SEC * dtSec);
            double drop = Math.max(setpointRpm, peakRpm) - actualRpm;
            boolean ballInUptake = ballPending || !Constants.SHOT_NEEDS_BALL_PAST_BEAM;
            // Settling from an overshoot or a one-loop encoder spike is not a shot: a ball also
            // pulls the flywheel below its setpoint by more than the re-arm level.
            if (shotArmed && ballInUptake && drop > LaunchTuning.SHOT_DROP_RPM
                    && underspeed >= LaunchTuning.SHOT_REARM_RPM) {
                shotThisLoop = true;
                shots++;
                burstShots++;
                shotArmed = false;
                flywheelReady = false;
                // The next ball may already be in the uptake.
                ballPending = ballsBehindPending > 0;
                pendingWasBehind = ballPending;
                if (ballPending) ballsBehindPending--;
                sinceShotSec = 0;
                peakRpm = actualRpm;
            } else if (!shotArmed && underspeed < LaunchTuning.SHOT_REARM_RPM) {
                shotArmed = true;
            }
            if (shotThisLoop) recoveringFromShot = true;
            // Feeding early (within LAUNCH_READY_TOLERANCE_RPM) only works while recovering from
            // a shot: the flywheel finishes recovering while the ball travels. On a spin-up from
            // rest it is still well short when the ball arrives, so the first ball waits until
            // the flywheel is within FIRST_SHOT_READY_TOLERANCE_RPM.
            double readyTolerance = recoveringFromShot ? LaunchTuning.LAUNCH_READY_TOLERANCE_RPM
                    : LaunchTuning.FIRST_SHOT_READY_TOLERANCE_RPM;
            // After a shot this doesn't wait for detection to re-arm (SHOT_REARM_RPM): that happens
            // while the ball travels, well before it can reach the flywheel.
            if (!shotThisLoop && (shotArmed || recoveringFromShot)
                    && underspeed <= readyTolerance) {
                flywheelReady = true; // latched until the next shot (ignores speed-reading noise)
            }
        } else {
            shotArmed = false;
            flywheelReady = false;
            recoveringFromShot = false; // flywheel off: the next shot starts from a spin-up
            peakRpm = actualRpm;
        }
        readyHeldSec = flywheelReady ? readyHeldSec + dtSec : 0;
        if (shotThisLoop) {
            unjamsThisBall = 0;
            prestaging = false;
            state = State.IDLE; // pick the next step below
        }
        boolean launchStarted = launchActive && !wasLaunchActive;
        wasLaunchActive = launchActive;
        if (launchStarted) {
            burstShots = shotsBeforeBurst;
            shotsBeforeBurst = 0;
        }

        if (!launchActive) {
            // Releasing launch after giving up: start fresh next time.
            if (state == State.STUCK) forgetBalls();
            unjamsThisBall = 0;
            prestaging = false;
            if (intakeForward && !beamBlocked && !ballPending) {
                state = State.LOADING;
            } else {
                state = beamBlocked || ballPending ? State.HOLDING : State.IDLE;
            }
            return state;
        }

        // ---- Launch held ----
        // Pre-stage: launch started with a ball already inside the uptake (past the beam, from
        // rest). Reverse it back to the beam first so it gets a running start.
        if (launchStarted && LaunchTuning.PRESTAGE_PENDING_BALL && ballPending && !beamBlocked) {
            prestaging = true;
            prestages++;
            prestageThisLoop = true;
            reverseSec = 0;
            state = State.REVERSING;
            return state;
        }
        if (state == State.STUCK) return state;
        if (state == State.REVERSING) {
            reverseSec += dtSec;
            if (!beamBlocked && reverseSec < LaunchTuning.STUCK_REVERSE_MAX_SEC) return state;
            if (prestaging) {
                // Back at the beam: it is now a staged ball and is fed normally below (if the
                // reverse timed out without seeing it, it stays pending and is fed from there).
                prestaging = false;
                if (beamBlocked) {
                    // With two balls inside, it is the rear one that came back.
                    if (ballsBehindPending > 0) ballsBehindPending--;
                    else ballPending = false;
                }
                state = State.WAITING;
            } else if (pendingWasBehind && !beamBlocked) {
                // Nothing came back: it left together with the ball ahead of it.
                forgetBalls();
                unjamsThisBall = 0;
                state = State.LOADING;
                return state;
            } else {
                state = State.PUSHING; // stuck ball back at the beam (or reverse timed out)
                pushSec = 0;
                return state;
            }
        }
        if (state == State.PUSHING) {
            pushSec += dtSec;
            if (pushSec < LaunchTuning.STUCK_PUSH_MAX_SEC) return state;
            return startUnjam(beamBlocked);
        }

        if (!ballPending && !beamBlocked) {
            // Just shot: optional pause before pulling the next ball in.
            state = sinceShotSec < LaunchTuning.LOAD_DELAY_AFTER_SHOT_SEC
                    ? State.SETTLING : State.LOADING;
            return state;
        }
        if (state != State.FEEDING
                && (!flywheelReady || readyHeldSec < LaunchTuning.FEED_DELAY_AFTER_READY_SEC)) {
            state = State.WAITING;
            return state;
        }
        if (state != State.FEEDING) {
            state = State.FEEDING;
            feedSec = 0;
        }
        feedSec += dtSec;
        if (LaunchTuning.STUCK_RECOVERY_ENABLED && feedSec > LaunchTuning.STUCK_TIMEOUT_SEC) {
            return startUnjam(beamBlocked);
        }
        return state;
    }

    private State startUnjam(boolean beamBlocked) {
        if (!LaunchTuning.STUCK_RECOVERY_ENABLED) {
            state = State.FEEDING;
            return state;
        }
        if (unjamsThisBall >= LaunchTuning.MAX_UNJAMS_PER_BALL) {
            state = State.STUCK;
            return state;
        }
        unjamsThisBall++;
        unjams++;
        unjamThisLoop = true;
        reverseSec = 0;
        pushSec = 0;
        // Ball already at the beam (it never left it): push straight away.
        state = beamBlocked ? State.PUSHING : State.REVERSING;
        return state;
    }

    private void forgetBalls() {
        ballPending = false;
        pendingWasBehind = false;
        ballsBehindPending = 0;
    }

    /** Forget the balls in the uptake (e.g. everything was reversed back out). */
    public void clearPendingBall() {
        forgetBalls();
        unjamsThisBall = 0;
        prestaging = false;
        intakeReversing = false;
        loadWaitSec = 0;
        intakeUnjamsThisBall = 0;
        if (state != State.IDLE && state != State.HOLDING) state = State.IDLE;
    }

    /** True while the intake should run at {@link #getIntakeUnjamPower()} to free a jammed ball. */
    public boolean isIntakeReversing() {
        return intakeReversing;
    }

    /**
     * Intake power for the current jam-clear pulse: INTAKE_UNJAM_POWER (gentle) for the first
     * pulse on a ball, INTAKE_UNJAM_STRONG_POWER from the second.
     */
    public double getIntakeUnjamPower() {
        return intakeUnjamsThisBall >= 2 ? LaunchTuning.INTAKE_UNJAM_STRONG_POWER
                : LaunchTuning.INTAKE_UNJAM_POWER;
    }

    /** Length (s) of the current jam-clear pulse; longer from the second pulse on a ball. */
    private double intakeUnjamReverseSec() {
        return intakeUnjamsThisBall >= 2 ? LaunchTuning.INTAKE_UNJAM_STRONG_REVERSE_SEC
                : LaunchTuning.INTAKE_UNJAM_REVERSE_SEC;
    }

    /** Total intake jam-clear reverses this OpMode. */
    public int getIntakeUnjams() {
        return intakeUnjams;
    }

    /** Intake jam-clear reverses while waiting for the current ball. */
    public int getIntakeUnjamsThisBall() {
        return intakeUnjamsThisBall;
    }

    /** An intake jam-clear reverse started in the last {@link #update}. */
    public boolean didIntakeUnjamStartThisLoop() {
        return intakeUnjamThisLoop;
    }

    public State getState() {
        return state;
    }

    public boolean isBallPending() {
        return ballPending;
    }

    /** The flywheel has recovered since the last shot (feeding is allowed). */
    public boolean isFlywheelReady() {
        return flywheelReady;
    }

    /** Shot detection is armed (the flywheel has been back near its setpoint since the last shot). */
    public boolean isShotArmed() {
        return shotArmed;
    }

    public int getShots() {
        return shots;
    }

    /** Total reverse/push attempts this OpMode. */
    public int getUnjams() {
        return unjams;
    }

    /** Reverse/push attempts on the current ball. */
    public int getUnjamsThisBall() {
        return unjamsThisBall;
    }

    /** True while the intake should pulse forward to push a staged ball onto the rollers. */
    public boolean isIntakeNudging() {
        return intakeNudging;
    }

    /** Total intake nudge pulses this OpMode. */
    public int getNudges() {
        return nudges;
    }

    /** REVERSING is currently a pre-stage (running start), not a stuck-ball unjam. */
    public boolean isPrestaging() {
        return prestaging;
    }

    /** Total pre-stages this OpMode. */
    public int getPrestages() {
        return prestages;
    }

    /** A pre-stage started in the last {@link #update}. */
    public boolean didPrestageStartThisLoop() {
        return prestageThisLoop;
    }

    /** A shot was detected in the last {@link #update}. */
    public boolean wasShotThisLoop() {
        return shotThisLoop;
    }

    /** A ball passed the beam into the uptake in the last {@link #update}. */
    public boolean didBallPassThisLoop() {
        return ballPassedThisLoop;
    }

    /** A stuck-ball recovery (reverse/push) started in the last {@link #update}. */
    public boolean didUnjamStartThisLoop() {
        return unjamThisLoop;
    }
}
