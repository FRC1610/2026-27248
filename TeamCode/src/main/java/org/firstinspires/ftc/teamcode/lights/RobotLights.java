package org.firstinspires.ftc.teamcode.lights;

import org.firstinspires.ftc.teamcode.Constants;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

/**
 * Robot status lights on the goBILDA Prism LED driver (I2C, configured as "prism").
 *
 * <p>The strip is 48 LEDs in segments of 6 + 6 + 12 + 6 + 6 + 12 (LEDs 0-5, 6-11, 12-23,
 * 24-29, 30-35, 36-47). A base state covers the whole strip; a warning, if any, blinks on top
 * of the two 12-LED segments (PRISM_WARNING_SEGMENTS) so the base state still shows on the
 * others.
 *
 * <p>The base states are Artboards saved on the Prism once by Prism Light Setup (see
 * {@link #saveArtboards}); during a match this class only switches between them. Warnings are
 * sent live as two Blink layers. Nothing is written unless the base state or warning changes.
 * If no "prism" is in the robot configuration, every call does nothing. The snake animations run
 * at PRISM_SNAKE_SPEED, PRISM_SNAKE_SPACING apart, at PRISM_BRIGHTNESS; the police lights run
 * at PRISM_LAUNCHING_BRIGHTNESS. All base states cover LEDs 0 to PRISM_LED_COUNT - 1.
 *
 * <p>Base states:
 * <ul>
 *   <li>YELLOW_IDLE: yellow snakes - power-on (Artboard 0, played by the Prism itself), and
 *       during the match whenever no ball is loaded and the flywheel is off
 *   <li>ALLIANCE_RED / ALLIANCE_BLUE: red / blue snakes (from allianceToggle) during INIT,
 *       and during the match with no ball loaded while the flywheel is running
 *   <li>BALL_SPINUP: purple snakes - ball loaded, flywheel off or not within
 *       LIGHTS_FLYWHEEL_READY_TOLERANCE_RPM of its setpoint
 *   <li>BALL_READY: green snakes - ball loaded, flywheel at speed and (with tracking on) the
 *       turret aimed at the goal
 *   <li>BALL_READY_NOT_AIMED: green pulse - ball loaded and flywheel at speed, but tracking is
 *       on and the turret is not aimed (no target, or off by more than LIGHTS_AIM_TOLERANCE_DEG)
 *   <li>LAUNCHING: police lights - while the launch command runs (overrides the others)
 * </ul>
 *
 * <p>Warnings (on the 12-LED segments, Blink at PRISM_WARNING_BRIGHTNESS), highest first:
 * <ul>
 *   <li>ENDGAME: pink - the last LIGHTS_ENDGAME_WARNING_SEC of TeleOp
 *   <li>BALL_STUCK: red / white - the launch sequence gave up on a stuck ball
 *   <li>NO_HEADING: orange - no heading at all, driving robot-centric
 *   <li>NO_LIMELIGHT: white - the Limelight is not sending data
 * </ul>
 * The single-color warnings blink against transparent (the Prism's "off" for a layer), so the
 * base state shows through between blinks.
 */
public class RobotLights {
    public enum State {
        YELLOW_IDLE(Constants.PRISM_ARTBOARD_POWER_ON),
        ALLIANCE_RED(Constants.PRISM_ARTBOARD_RED),
        ALLIANCE_BLUE(Constants.PRISM_ARTBOARD_BLUE),
        BALL_SPINUP(Constants.PRISM_ARTBOARD_BALL_SPINUP),
        BALL_READY(Constants.PRISM_ARTBOARD_BALL_READY),
        LAUNCHING(Constants.PRISM_ARTBOARD_LAUNCHING),
        BALL_READY_NOT_AIMED(Constants.PRISM_ARTBOARD_BALL_READY_NOT_AIMED);

        public final int artboard;

        State(int artboard) {
            this.artboard = artboard;
        }
    }

    /** Warnings blinked on the 12-LED segments, in priority order (see {@link #pickWarning}). */
    public enum Warning {
        NONE(null, null),
        ENDGAME(Color.PINK, Color.TRANSPARENT),
        BALL_STUCK(Color.RED, Color.WHITE),
        NO_HEADING(Color.ORANGE, Color.TRANSPARENT),
        NO_LIMELIGHT(Color.WHITE, Color.TRANSPARENT);

        public final Color primary;
        public final Color secondary;

        Warning(Color primary, Color secondary) {
            this.primary = primary;
            this.secondary = secondary;
        }
    }

    private final GoBildaPrismDriver prism;
    private State current = null;
    private Warning currentWarning = Warning.NONE;
    private Warning warning = Warning.NONE;

    public RobotLights(HardwareMap hardwareMap) {
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, "prism");
    }

    /** True if a "prism" device is in the robot configuration. */
    public boolean isPresent() {
        return prism != null;
    }

    /** Last base state sent (null before the first one). */
    public State getState() {
        return current;
    }

    /** Warning showing on the 12-LED segments (NONE if none). */
    public Warning getWarning() {
        return currentWarning;
    }

    /**
     * Highest-priority warning that applies: endgame, then ball stuck, then no heading, then no
     * Limelight.
     */
    public static Warning pickWarning(boolean endgame, boolean ballStuck, boolean noHeading,
                                      boolean noLimelight) {
        if (endgame) return Warning.ENDGAME;
        if (ballStuck) return Warning.BALL_STUCK;
        if (noHeading) return Warning.NO_HEADING;
        if (noLimelight) return Warning.NO_LIMELIGHT;
        return Warning.NONE;
    }

    /** True during the last LIGHTS_ENDGAME_WARNING_SEC of TeleOp (seconds since START). */
    public static boolean isEndgameWarning(double teleOpSec) {
        return teleOpSec >= Constants.TELEOP_DURATION_SEC - Constants.LIGHTS_ENDGAME_WARNING_SEC
                && teleOpSec < Constants.TELEOP_DURATION_SEC;
    }

    /**
     * Sets the warning for the 12-LED segments; sent with the next {@link #show} /
     * {@link #update}. NONE removes it.
     */
    public void setWarning(Warning warning) {
        this.warning = warning == null ? Warning.NONE : warning;
    }

    /**
     * Shows a base state, plus the warning set with {@link #setWarning}. Only writes to the
     * Prism when either differs from what is showing. A change clears the Prism, loads the
     * base Artboard, then adds the warning layers on top, so no old warning is left behind.
     */
    public void show(State state) {
        if (prism == null || (state == current && warning == currentWarning)) return;
        // Clearing is only needed to remove old warning layers.
        display(prism, state.artboard, warning,
                currentWarning != Warning.NONE || warning != Warning.NONE);
        current = state;
        currentWarning = warning;
    }

    /**
     * Loads a base Artboard and blinks a warning (NONE for none) on the 12-LED segments, the
     * same way the match lights do. Also used by Prism Light Setup to preview the warnings.
     *
     * @param clearFirst clear every layer first (needed to remove an earlier warning)
     */
    public static void display(GoBildaPrismDriver prism, int baseArtboard, Warning warning,
                               boolean clearFirst) {
        if (clearFirst) prism.clearAllAnimations();
        prism.loadAnimationsFromArtboard(artboard(baseArtboard));
        if (warning == null || warning == Warning.NONE) return;
        for (int i = 0; i < Constants.PRISM_WARNING_SEGMENTS.length; i++) {
            PrismAnimations.Blink blink = new PrismAnimations.Blink(
                    warning.primary, warning.secondary, Constants.PRISM_WARNING_BLINK_PERIOD_MS,
                    Constants.PRISM_WARNING_BLINK_PERIOD_MS / 2);
            blink.setBrightness(Constants.PRISM_WARNING_BRIGHTNESS);
            blink.setStartIndex(Constants.PRISM_WARNING_SEGMENTS[i][0]);
            blink.setStopIndex(Constants.PRISM_WARNING_SEGMENTS[i][1]);
            prism.insertAndUpdateAnimation(WARNING_LAYERS[i], blink);
        }
    }

    /** Layers for the warning segments, above the base Artboard (layer 0). */
    private static final GoBildaPrismDriver.LayerHeight[] WARNING_LAYERS = {
            GoBildaPrismDriver.LayerHeight.LAYER_1, GoBildaPrismDriver.LayerHeight.LAYER_2};

    /** Alliance color from allianceToggle (used during INIT). */
    public void showAlliance(boolean redAlliance) {
        show(redAlliance ? State.ALLIANCE_RED : State.ALLIANCE_BLUE);
    }

    /**
     * Match-time lights, with the turret counted as aimed (for OpModes without aim feedback).
     */
    public void update(boolean redAlliance, boolean launching, boolean ballLoaded,
                       boolean flywheelOn, double flywheelSetpointRpm, double flywheelActualRpm) {
        update(redAlliance, launching, ballLoaded, flywheelOn, flywheelSetpointRpm,
                flywheelActualRpm, true);
    }

    /**
     * Match-time lights:
     * <ul>
     *   <li>launch command running: police lights
     *   <li>ball loaded, flywheel on and within LIGHTS_FLYWHEEL_READY_TOLERANCE_RPM of its
     *       setpoint: green snakes if aimed, green pulse if not
     *   <li>ball loaded otherwise: purple snakes
     *   <li>no ball, flywheel running: alliance color
     *   <li>no ball, flywheel off: yellow
     * </ul>
     *
     * @param aimed true if the turret is on the goal, or tracking is off (no aim to check)
     */
    public void update(boolean redAlliance, boolean launching, boolean ballLoaded,
                       boolean flywheelOn, double flywheelSetpointRpm, double flywheelActualRpm,
                       boolean aimed) {
        if (launching) {
            show(State.LAUNCHING);
        } else if (ballLoaded) {
            show(!isFlywheelAtSpeed(flywheelOn, flywheelSetpointRpm, flywheelActualRpm)
                    ? State.BALL_SPINUP
                    : aimed ? State.BALL_READY : State.BALL_READY_NOT_AIMED);
        } else if (flywheelOn) {
            showAlliance(redAlliance);
        } else {
            show(State.YELLOW_IDLE);
        }
    }

    public static boolean isFlywheelAtSpeed(boolean flywheelOn, double setpointRpm,
                                            double actualRpm) {
        return flywheelOn && setpointRpm > 0
                && Math.abs(actualRpm - setpointRpm) <= Constants.LIGHTS_FLYWHEEL_READY_TOLERANCE_RPM;
    }

    /**
     * True if the turret is on the goal: a target is visible and the aim error is within
     * LIGHTS_AIM_TOLERANCE_DEG. The aim error is the Limelight error plus the
     * launch-on-the-move lead (with a lead, the turret is meant to point off the goal by it).
     *
     * @param txDeg   Limelight tx (deg), NaN if no target
     * @param leadDeg TurretTracker lead (deg, CCW+)
     */
    public static boolean isAimed(boolean targetVisible, double txDeg, double leadDeg) {
        if (!targetVisible || !Double.isFinite(txDeg)) return false;
        double goalMinusTurretDeg = -Constants.TURRET_TX_SIGN * txDeg;
        double errorDeg = goalMinusTurretDeg + (Double.isFinite(leadDeg) ? leadDeg : 0);
        return Math.abs(errorDeg) <= Constants.LIGHTS_AIM_TOLERANCE_DEG;
    }

    /**
     * Writes the seven Artboards to the Prism's memory, sets the strip length to
     * PRISM_LED_COUNT and makes Artboard 0 (yellow) the power-on default. Run once (Prism Light
     * Setup); the Prism keeps them across power cycles.
     */
    public static void saveArtboards(GoBildaPrismDriver prism) throws InterruptedException {
        prism.setStripLength(Constants.PRISM_LED_COUNT);
        Thread.sleep(50);

        saveSnakes(prism, Constants.PRISM_ARTBOARD_POWER_ON, Color.YELLOW);
        saveSnakes(prism, Constants.PRISM_ARTBOARD_RED, Color.RED);
        saveSnakes(prism, Constants.PRISM_ARTBOARD_BLUE, Color.BLUE);
        saveSnakes(prism, Constants.PRISM_ARTBOARD_BALL_SPINUP, Color.PURPLE);
        saveSnakes(prism, Constants.PRISM_ARTBOARD_BALL_READY, Color.GREEN);
        save(prism, Constants.PRISM_ARTBOARD_LAUNCHING,
                policeLights(Constants.PRISM_LAUNCHING_POLICE_STYLE),
                Constants.PRISM_LAUNCHING_BRIGHTNESS);
        PrismAnimations.Pulse notAimed = new PrismAnimations.Pulse(Color.GREEN, Color.TRANSPARENT,
                Constants.PRISM_NOT_AIMED_PULSE_PERIOD_MS);
        save(prism, Constants.PRISM_ARTBOARD_BALL_READY_NOT_AIMED, notAimed,
                Constants.PRISM_BRIGHTNESS);

        GoBildaPrismDriver.Artboard powerOn = artboard(Constants.PRISM_ARTBOARD_POWER_ON);
        prism.setDefaultBootArtboard(powerOn);
        prism.enableDefaultBootArtboard(true);
        Thread.sleep(50);
        prism.loadAnimationsFromArtboard(powerOn);
    }

    /**
     * Snakes of the color over an unlit background, PRISM_SNAKE_SPACING LEDs apart, at
     * PRISM_SNAKE_SPEED.
     */
    private static void saveSnakes(GoBildaPrismDriver prism, int artboard, Color color)
            throws InterruptedException {
        PrismAnimations.Snakes snakes = new PrismAnimations.Snakes(color);
        snakes.setBackgroundColor(Color.TRANSPARENT);
        snakes.setSpacingBetween(Constants.PRISM_SNAKE_SPACING);
        snakes.setSpeed(Constants.PRISM_SNAKE_SPEED);
        save(prism, artboard, snakes, Constants.PRISM_BRIGHTNESS);
    }

    /** Police lights in style 1, 2 or 3 (anything else = 1). */
    public static PrismAnimations.PoliceLights policeLights(int style) {
        PrismAnimations.PoliceLights police = new PrismAnimations.PoliceLights();
        police.setPoliceLightsStyle(style == 2 ? PrismAnimations.PoliceLights.PoliceLightsStyle.Style2
                : style == 3 ? PrismAnimations.PoliceLights.PoliceLightsStyle.Style3
                : PrismAnimations.PoliceLights.PoliceLightsStyle.Style1);
        return police;
    }

    /**
     * Shows police lights in a style live on the whole strip (not saved), at
     * PRISM_LAUNCHING_BRIGHTNESS, for previewing in Prism Light Setup.
     */
    public static void previewPoliceLights(GoBildaPrismDriver prism, int style) {
        PrismAnimations.PoliceLights police = policeLights(style);
        police.setBrightness(Constants.PRISM_LAUNCHING_BRIGHTNESS);
        police.setStartIndex(0);
        police.setStopIndex(Constants.PRISM_LED_COUNT - 1);
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, police);
    }

    /** Applies the brightness and shared LED range, then saves the animation to an Artboard. */
    private static void save(GoBildaPrismDriver prism, int artboard,
                             PrismAnimations.AnimationBase animation, int brightness)
            throws InterruptedException {
        animation.setBrightness(brightness);
        animation.setStartIndex(0);
        animation.setStopIndex(Constants.PRISM_LED_COUNT - 1);

        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, animation);
        Thread.sleep(50);
        prism.saveCurrentAnimationsToArtboard(artboard(artboard));
        Thread.sleep(100); // give the Prism time to store it before the next write
    }

    public static GoBildaPrismDriver.Artboard artboard(int index) {
        return GoBildaPrismDriver.Artboard.values()[index];
    }
}
