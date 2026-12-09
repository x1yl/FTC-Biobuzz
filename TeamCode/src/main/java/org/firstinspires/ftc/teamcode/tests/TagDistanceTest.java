package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;
import java.util.Locale;

/**
 * Detailed live measurements to the AprilTag(s) in view, in inches and feet.
 *
 * This does NOT need a field map or the robot's position - it only uses the
 * per-tag 3D pose, so it works with a single tag stuck on a wall.
 *
 * Requirements in the Limelight web UI:
 *   - Pipeline = Fiducial Markers (AprilTag), family 36h11.
 *   - Advanced -> Full 3D = ON.
 *   - AprilTag size set to the REAL size of your tag (FTC tags are ~6.5 in).
 *   - Ideally set the camera pose (LL Forward/Right/Up in meters) so the
 *     "robot origin" is the center of the robot, not the camera lens.
 *
 * What the screen shows, per tag:
 *   Distance to wall ... straight out from the tag/wall (perpendicular)
 *   Diagonal to tag .... straight-line (3D) distance to the tag center
 *   Tag height ......... tag center height above the robot's floor origin
 *   Horizontal (floor) . distance along the floor, ignoring height
 *   Side offset ........ left/right of the tag (0 = straight ahead)
 *
 * The display refreshes slowly (see DISPLAY_PERIOD_MS) and can be frozen
 * with the A button so you can read a snapshot without it changing.
 */
@TeleOp(name = "Tag Distance Test (Limelight)", group = "Vision")
public class TagDistanceTest extends LinearOpMode {

    private static final String LIMELIGHT_NAME = "limelight";
    private static final int APRILTAG_PIPELINE = 0;

    // How often the screen is rebuilt. Bigger = easier to read, slower updates.
    private static final long DISPLAY_PERIOD_MS = 750;

    // How many extra tags (besides the closest) to list in the summary.
    private static final int MAX_EXTRA_TAGS = 3;

    @Override
    public void runOpMode() {
        Limelight3A limelight;
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        } catch (IllegalArgumentException e) {
            limelight = null;
        }
        if (limelight == null) {
            telemetry.addLine("Limelight NOT FOUND.");
            telemetry.addLine("Add it in Configure Robot and name it \"" + LIMELIGHT_NAME + "\".");
            telemetry.update();
            waitForStart();
            return;
        }

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addLine("APRILTAG DISTANCE TEST");
        telemetry.addLine("Aim the camera at a tag.");
        telemetry.addLine("Screen refreshes slowly; press A to freeze.");
        telemetry.update();
        waitForStart();

        ElapsedTime displayTimer = new ElapsedTime();
        boolean frozen = false;
        boolean aWasPressed = false;

        while (opModeIsActive()) {
            // A button toggles a frozen snapshot so you can read it.
            boolean aNow = gamepad1.a;
            boolean aPressed = aNow && !aWasPressed;
            aWasPressed = aNow;

            if (aPressed) {
                frozen = !frozen;
                renderScreen(limelight.getLatestResult(), frozen);
                displayTimer.reset();
            } else if (!frozen && displayTimer.milliseconds() >= DISPLAY_PERIOD_MS) {
                displayTimer.reset();
                renderScreen(limelight.getLatestResult(), false);
            }

            sleep(20);
        }

        limelight.stop();
    }

    /** Rebuilds the whole telemetry screen (throttled by the caller). */
    private void renderScreen(LLResult result, boolean frozen) {
        telemetry.clearAll();
        telemetry.addLine("==================================================");
        telemetry.addLine("        APRILTAG DISTANCE TEST   (A = freeze)");
        telemetry.addLine("==================================================");
        if (frozen) {
            telemetry.addLine("*** FROZEN SNAPSHOT - press A to go live ***");
        }
        telemetry.addLine();

        if (result == null || !result.isValid()) {
            telemetry.addLine("No valid Limelight result right now.");
            telemetry.addLine("  - Is an AprilTag in view?");
            telemetry.addLine("  - Is Full 3D enabled in the pipeline?");
            telemetry.addLine("  - Is the Limelight on the right pipeline (" + APRILTAG_PIPELINE + ")?");
            telemetry.update();
            return;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        telemetry.addLine(String.format(Locale.US,
                "Tags in view: %d        Data age: %d ms", tags.size(), result.getStaleness()));
        telemetry.addLine();

        if (tags.isEmpty()) {
            telemetry.addLine("Limelight is running but sees NO tags.");
            telemetry.addLine("Point the camera straight at the AprilTag.");
            telemetry.update();
            return;
        }

        // Find the closest tag (smallest 3D distance).
        int closestIndex = -1;
        double closestDiag = Double.MAX_VALUE;
        for (int i = 0; i < tags.size(); i++) {
            double[] m = metrics(tags.get(i));
            if (m != null && m[4] < closestDiag) {
                closestDiag = m[4];
                closestIndex = i;
            }
        }

        if (closestIndex < 0) {
            telemetry.addLine("A tag is visible but has no 3D pose.");
            telemetry.addLine("Turn on Full 3D in the Limelight pipeline.");
            telemetry.update();
            return;
        }

        // --- Detailed block for the closest tag ---
        LLResultTypes.FiducialResult closest = tags.get(closestIndex);
        double[] m = metrics(closest);
        double wall = m[0];
        double side = m[1];
        double height = m[2];
        double horiz = m[3];
        double diag = m[4];

        telemetry.addLine("----------- CLOSEST TAG -----------");
        telemetry.addLine(String.format(Locale.US, "  ID %d   (family %s)",
                closest.getFiducialId(), closest.getFamily()));
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "Distance to wall ....... %6.1f in   (%s)",
                wall, feetInches(wall)));
        telemetry.addLine(String.format(Locale.US, "Diagonal to tag ........ %6.1f in   (%s)",
                diag, feetInches(diag)));
        telemetry.addLine(String.format(Locale.US, "Tag height above floor . %6.1f in   (%s)",
                height, feetInches(height)));
        telemetry.addLine(String.format(Locale.US, "Horizontal (floor) ..... %6.1f in   (%s)",
                horiz, feetInches(horiz)));
        telemetry.addLine(String.format(Locale.US, "Side offset ............ %+6.1f in   (%s)",
                side, side == 0 ? "straight ahead" : (side > 0 ? "one side" : "other side")));
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US,
                "Camera angles: tx %+.1f deg, ty %+.1f deg, area %.1f%%",
                closest.getTargetXDegrees(), closest.getTargetYDegrees(), closest.getTargetArea()));

        // --- Summary of the other tags in view ---
        int extrasShown = 0;
        for (int i = 0; i < tags.size() && extrasShown < MAX_EXTRA_TAGS; i++) {
            if (i == closestIndex) {
                continue;
            }
            double[] om = metrics(tags.get(i));
            if (om == null) {
                continue;
            }
            if (extrasShown == 0) {
                telemetry.addLine();
                telemetry.addLine("--------- OTHER TAGS IN VIEW ---------");
            }
            telemetry.addLine(String.format(Locale.US,
                    "  ID %d: wall %.1f in, diagonal %.1f in, height %.1f in",
                    tags.get(i).getFiducialId(), om[0], om[4], om[2]));
            extrasShown++;
        }

        telemetry.addLine();
        telemetry.addLine("--------------------------------------");
        telemetry.addLine("wall   = straight out from the tag");
        telemetry.addLine("diag   = straight-line to tag center");
        telemetry.addLine("height = tag center above floor origin");
        telemetry.update();
    }

    /**
     * @return {wall, side, height, horizontal, diagonal} in inches, or null if
     *         this tag has no 3D pose.
     */
    private static double[] metrics(LLResultTypes.FiducialResult tag) {
        Pose3D rel = tag.getRobotPoseTargetSpace();
        if (rel == null) {
            return null;
        }
        // Robot pose in the tag's frame: X = right, Y = down, Z = out of the tag.
        Position p = rel.getPosition().toUnit(DistanceUnit.INCH);
        double wall = p.z;    // perpendicular distance from the tag plane / wall
        double side = p.x;    // lateral offset
        double height = p.y;  // downward offset from tag center to robot origin
        double horizontal = Math.sqrt(p.x * p.x + p.z * p.z);
        double diagonal = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return new double[] {wall, side, height, horizontal, diagonal};
    }

    /** Formats inches as e.g. "3 ft 5.2 in". */
    private static String feetInches(double inches) {
        double abs = Math.abs(inches);
        int feet = (int) (abs / 12.0);
        double rem = abs - feet * 12.0;
        return String.format(Locale.US, "%s%d ft %.1f in", inches < 0 ? "-" : "", feet, rem);
    }
}
