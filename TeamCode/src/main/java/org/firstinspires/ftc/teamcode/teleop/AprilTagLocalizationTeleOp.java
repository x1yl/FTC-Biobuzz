/* Copyright (c) 2025 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConstants;

import java.util.List;

/**
 * Reads AprilTags with a Limelight3A and reports where the robot is on the field.
 *
 * Set up for LAST YEAR'S GAME tags, which are stationary and therefore give
 * accurate absolute field localization (unlike the BIOBUZZ tags, which move).
 *
 * How it works:
 *   1. The Limelight detects AprilTags and, because the field tag map is configured
 *      in the Limelight UI, it directly outputs the robot's field pose ("botpose").
 *   2. This OpMode reads that botpose and displays X, Y, Z (inches) and yaw (deg).
 *   3. The goBILDA Pinpoint's gyro heading is fed to the Limelight every loop so it
 *      can use MegaTag2, which is far more accurate while the robot is moving.
 *   4. The displayed pose is rejected when the data is stale, when no tags
 *      contributed, or while the robot is spinning too fast to trust.
 *
 * ============================ CALIBRATION ============================
 * Everything below must be set up before the pose numbers are trustworthy.
 *
 * Limelight web UI (http://limelight.local:5801):
 *   - Pipeline type: Fiducial Markers (AprilTag), family 36h11.
 *   - Advanced tab: enable "Full 3D".
 *   - Upload/select LAST YEAR'S field map (.fmap) so botpose is field-relative.
 *   - Camera pose: LL Forward / LL Right / LL Up in METERS (not inches),
 *     plus LL Roll / Pitch / Yaw in degrees. This is the camera's position on
 *     the robot relative to the center of the robot's footprint.
 *
 * Robot:
 *   - Pinpoint must be rigidly mounted and the robot kept still during START
 *     so the gyro can calibrate.
 *
 * In this file:
 *   - START_FIELD_YAW_DEG seeds the gyro to the robot's known heading at start.
 *   - HEADING_SIGN flips the gyro direction if the pose moves mirrored.
 * =====================================================================
 */
@TeleOp(name = "AprilTag Field Localization (Limelight)", group = "Vision")
public class AprilTagLocalizationTeleOp extends LinearOpMode {

    // ---------------------------- CONFIG ----------------------------

    // Name of the Limelight3A device as configured in the Robot Controller app.
    private static final String LIMELIGHT_NAME = "limelight";

    // AprilTag pipeline index holding last year's field map.
    private static final int APRILTAG_PIPELINE = 0;

    // Alliance color: "RED", "BLUE", or "NEUTRAL". Only affects the displayed X/Y
    // so the driver sees a consistent view.
    private static final String ALLIANCE_COLOR = "RED";

    // Heading the robot has AT START, in the FTC field frame (degrees).
    // FTC frame for Into The Deep (square field):
    //   0   = facing +X (away from the audience, toward the rear wall)
    //   90  = facing +Y (from the Red Wall toward Blue = into the field for RED)
    //   180 = facing -X (toward the audience)
    //   -90 = facing -Y (toward the Red Wall)
    // Red alliance robot squared up facing into the field = +Y = 90 degrees.
    private static final double START_FIELD_YAW_DEG = 90.0;

    // Flip to -1.0 if the pose moves mirrored (e.g. driving forward decreases Y
    // when it should increase). Verify once on the field.
    private static final double HEADING_SIGN = 1.0;

    // Data is only trusted when fresher than this (milliseconds).
    private static final long MAX_STALENESS_MS = 250;

    // Ignore the pose while spinning faster than this (degrees per second).
    private static final double MAX_HEADING_RATE_DPS = 360.0;

    // ---------------------------- STATE ----------------------------

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;
    private double headingAtStartDeg;

    /** Wrap an angle in degrees to (-180, 180]. */
    private static double wrapDegrees(double deg) {
        double d = deg % 360.0;
        if (d <= -180.0) {
            d += 360.0;
        } else if (d > 180.0) {
            d -= 360.0;
        }
        return d;
    }

    @Override
    public void runOpMode() {
        // --- Limelight (required) ---
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        } catch (IllegalArgumentException e) {
            limelight = null;
        }
        if (limelight == null) {
            telemetry.addData("Limelight", "NOT FOUND - check device name: " + LIMELIGHT_NAME);
            telemetry.update();
            waitForStart();
            return;
        }

        // --- Pinpoint (optional; enables MegaTag2) ---
        pinpoint = null;
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.resetPosAndIMU();
        } catch (IllegalArgumentException e) {
            pinpoint = null;
        }

        limelight.setPollRateHz(100); // ask for fresh data 100x per second
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addLine("AprilTag Field Localization");
        telemetry.addLine(pinpoint != null
                ? "Pinpoint found. Keep the robot STILL until START."
                : "No Pinpoint: using MegaTag1 (less accurate while moving).");
        telemetry.addLine("Touch START to begin.");
        telemetry.update();
        waitForStart();

        // Calibrate the gyro while the robot is still, then remember its raw value.
        if (pinpoint != null) {
            telemetry.addLine("Calibrating gyro - keep the robot still...");
            telemetry.update();
            pinpoint.recalibrateIMU();
            sleep(400);
            pinpoint.update();
            headingAtStartDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        }

        while (opModeIsActive()) {
            // --- Feed the gyro heading to the Limelight every frame (MegaTag2) ---
            double headingDeg = 0;
            double headingRateDps = 0;
            if (pinpoint != null) {
                pinpoint.update();
                // Field yaw = known start heading + (change in gyro since start).
                // This is sign-safe: flipping HEADING_SIGN only reverses the delta,
                // it does not corrupt the seeded starting heading.
                headingDeg = wrapDegrees(START_FIELD_YAW_DEG
                        + HEADING_SIGN * (pinpoint.getHeading(AngleUnit.DEGREES) - headingAtStartDeg));
                headingRateDps = HEADING_SIGN * pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                limelight.updateRobotOrientation(headingDeg);
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                int tagCount = result.getBotposeTagCount();
                long staleness = result.getStaleness();
                boolean fresh = staleness < MAX_STALENESS_MS;
                boolean movingTooFast = Math.abs(headingRateDps) > MAX_HEADING_RATE_DPS;
                boolean trustworthy = tagCount > 0 && fresh && !movingTooFast;

                Pose3D botPose = (pinpoint != null) ? result.getBotpose_MT2() : result.getBotpose();

                if (botPose != null && trustworthy) {
                    double x = botPose.getPosition().x;
                    double y = botPose.getPosition().y;
                    if ("RED".equals(ALLIANCE_COLOR)) {
                        y = -y;
                    } else if ("BLUE".equals(ALLIANCE_COLOR)) {
                        x = -x;
                    }

                    telemetry.addData("Robot X (in)", "%.1f", x);
                    telemetry.addData("Robot Y (in)", "%.1f", y);
                    telemetry.addData("Robot Z (in)", "%.1f", botPose.getPosition().z);
                    telemetry.addData("Robot Yaw (deg)", "%.1f", botPose.getOrientation().getYaw());
                    telemetry.addData("Mode", pinpoint != null ? "MegaTag2" : "MegaTag1");
                } else if (botPose == null) {
                    telemetry.addData("Botpose", "null - field map uploaded in Limelight UI?");
                } else {
                    String why = !fresh ? "stale data"
                            : tagCount <= 0 ? "no tags in map"
                            : "turning too fast";
                    telemetry.addData("Pose skipped", why);
                }

                telemetry.addData("Gyro heading (deg)", "%.1f", headingDeg);
                telemetry.addData("Tags used / seen", "%d / %d", tagCount, result.getFiducialResults().size());
                telemetry.addData("Staleness (ms)", staleness);

                // --- Individual tags seen this frame ---
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                for (LLResultTypes.FiducialResult tag : tags) {
                    telemetry.addLine(String.format("ID %d  (%s)  tx=%.1f  ty=%.1f",
                            tag.getFiducialId(),
                            tag.getFamily(),
                            tag.getTargetXDegrees(),
                            tag.getTargetYDegrees()));
                }
            } else {
                telemetry.addData("Limelight", "No valid result - no tags in view?");
            }

            telemetry.update();
            sleep(20);
        }

        limelight.stop();
    }
}
