package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.lights.RobotLights;

/**
 * One-time setup for the goBILDA Prism ("prism"): saves the robot's light Artboards to the
 * Prism and makes Artboard 0 (yellow) play at power-on. The Prism keeps these across power
 * cycles, so this only needs to run again if the Artboards are changed or overwritten (for
 * example with the Prism Configurator).
 *
 * <p>Gamepad1 after START: A = save the Artboards; d-pad left/right = preview each one, then
 * each warning (not saved on the Prism; sent live during a match) over the yellow idle Artboard,
 * then the three police lights styles (to choose PRISM_LAUNCHING_POLICE_STYLE).
 */
@Utility(name = "Prism Light Setup",
        description = "Saves the robot's light Artboards to the Prism (run once)")
public class PrismLightSetup extends LinearOpMode {

    /**
     * One preview: a base Artboard, plus a warning on the 12-LED segments (NONE for none); or,
     * with policeStyle 1-3, police lights in that style sent live (not saved).
     */
    private static final class Preview {
        final String name;
        final int artboard;
        final RobotLights.Warning warning;
        final int policeStyle;

        Preview(String name, int artboard, RobotLights.Warning warning) {
            this(name, artboard, warning, 0);
        }

        Preview(String name, int artboard, RobotLights.Warning warning, int policeStyle) {
            this.name = name;
            this.artboard = artboard;
            this.warning = warning;
            this.policeStyle = policeStyle;
        }
    }

    private static Preview police(int style) {
        return new Preview("Police lights style " + style + " (live; launching uses style "
                + Constants.PRISM_LAUNCHING_POLICE_STYLE + ")", 0, RobotLights.Warning.NONE, style);
    }

    private static final Preview[] PREVIEWS = {
            new Preview("0: Power on / idle (yellow snakes)",
                    Constants.PRISM_ARTBOARD_POWER_ON, RobotLights.Warning.NONE),
            new Preview("1: Red alliance (red snakes)",
                    Constants.PRISM_ARTBOARD_RED, RobotLights.Warning.NONE),
            new Preview("2: Blue alliance (blue snakes)",
                    Constants.PRISM_ARTBOARD_BLUE, RobotLights.Warning.NONE),
            new Preview("3: Ball loaded, spinning up (purple snakes)",
                    Constants.PRISM_ARTBOARD_BALL_SPINUP, RobotLights.Warning.NONE),
            new Preview("4: Ball loaded, at speed, aimed (green snakes)",
                    Constants.PRISM_ARTBOARD_BALL_READY, RobotLights.Warning.NONE),
            new Preview("5: Launching (police lights)",
                    Constants.PRISM_ARTBOARD_LAUNCHING, RobotLights.Warning.NONE),
            new Preview("6: Ball loaded, at speed, not aimed (green pulse)",
                    Constants.PRISM_ARTBOARD_BALL_READY_NOT_AIMED, RobotLights.Warning.NONE),
            new Preview("Warning: endgame (pink blink) over idle",
                    Constants.PRISM_ARTBOARD_POWER_ON, RobotLights.Warning.ENDGAME),
            new Preview("Warning: ball stuck (red/white blink) over idle",
                    Constants.PRISM_ARTBOARD_POWER_ON, RobotLights.Warning.BALL_STUCK),
            new Preview("Warning: no heading (orange blink) over idle",
                    Constants.PRISM_ARTBOARD_POWER_ON, RobotLights.Warning.NO_HEADING),
            new Preview("Warning: no Limelight (white blink) over idle",
                    Constants.PRISM_ARTBOARD_POWER_ON, RobotLights.Warning.NO_LIMELIGHT),
            police(1), police(2), police(3)};

    @Override
    public void runOpMode() throws InterruptedException {
        GoBildaPrismDriver prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");

        telemetry.addData("Prism device ID (3 = OK)", prism.getDeviceID());
        telemetry.addData("Firmware", prism.getFirmwareVersionString());
        telemetry.addLine("After START: A = save robot Artboards 0-6 and set yellow as power-on.");
        telemetry.addLine("D-pad left/right = preview Artboards, then the warnings.");
        telemetry.addLine("This overwrites Artboards 0-6 on the Prism.");
        telemetry.update();

        waitForStart();

        int preview = 0;
        String status = "Press A to save the Artboards.";
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                telemetry.addLine("Saving Artboards...");
                telemetry.update();
                RobotLights.saveArtboards(prism);
                preview = 0;
                status = "Saved Artboards 0-6; yellow (0) plays at power-on.";
            }
            boolean changed = false;
            if (gamepad1.dpadRightWasPressed()) {
                preview = (preview + 1) % PREVIEWS.length;
                changed = true;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                preview = (preview + PREVIEWS.length - 1) % PREVIEWS.length;
                changed = true;
            }
            if (changed && PREVIEWS[preview].policeStyle != 0) {
                RobotLights.previewPoliceLights(prism, PREVIEWS[preview].policeStyle);
            } else if (changed) {
                // Always clear first, so a warning preview doesn't stay on the next one.
                RobotLights.display(prism, PREVIEWS[preview].artboard, PREVIEWS[preview].warning,
                        true);
            }

            telemetry.addLine(status);
            telemetry.addData("Previewing", PREVIEWS[preview].name);
            telemetry.addLine("A: save   D-pad left/right: preview");
            telemetry.update();
            sleep(20);
        }
    }
}
