package org.firstinspires.ftc.teamcode.TeleOp;




import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.Controllers.Heading_Controller;

@TeleOp(name = "TeleOp REV5 FINAL")
@Disabled
public class TeleOp_FINAL_1 extends OpMode {

    // Pedro Pathing
    private Follower follower;
    private PoseFactory poseFactory;
    private Pose startPose;

    // Heading Controller
    private Heading_Controller headingController;

    // Drive values
    private double forward;
    private double lateral;
    private double driverTurn;
    private double finalTurn;

    // Slow mode
    private static final double SLOW_MODE = 0.30;
    private double driveMultiplier = 1.0;

    @Override
    public void init() {

        // Initialize Pedro Pathing
        poseFactory = PoseFactory.degrees();
        startPose = poseFactory.of(72, 72, 0);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        // Initialize the Heading Controller using the same Follower
        headingController = new Heading_Controller();
        headingController.initialize(follower);

        telemetry.addLine("TeleOp REV5 initialized");
        telemetry.addLine("Heading Controller ready");
        telemetry.update();
    }

    @Override
    public void start() {

        // Reset heading control when the OpMode starts
        headingController.reset();
    }

    @Override
    public void loop() {

        // Read Gamepad 1 movement controls
        forward = -gamepad1.left_stick_y;
        lateral = -gamepad1.left_stick_x;
        driverTurn = -gamepad1.right_stick_x;

        // Invert movement and manual rotation with LEFT BUMPER
        // Heading correction is not inverted
        if (gamepad1.left_bumper) {
            forward *= -1;
            lateral *= -1;
            driverTurn *= -1;
        }

        // Calculate heading correction
        double headingCorrection = headingController.update(driverTurn);

        // Determine the final rotation command
        if (headingController.isDriverTurning()) {

            // Driver has priority while manually turning
            finalTurn = driverTurn;

        } else if (headingController.isCapturingHeading()) {

            // Wait before activating heading correction
            finalTurn = 0;

        } else {

            // Apply automatic heading correction
            finalTurn = headingCorrection;
        }

        // Slow mode with LEFT TRIGGER
        if (gamepad1.left_trigger > 0.1) {
            driveMultiplier = SLOW_MODE;
        } else {
            driveMultiplier = 1.0;
        }

        // Apply speed multiplier
        forward *= driveMultiplier;
        lateral *= driveMultiplier;
        finalTurn *= driveMultiplier;

        // Send movement commands to Pedro Pathing
        follower.manual(forward, lateral, finalTurn);

        // Update Pedro Pathing
        follower.update();

        // Telemetry
        telemetry.addData("Current Heading",
                Math.toDegrees(headingController.getCurrentHeading()));

        telemetry.addData("Target Heading",
                Math.toDegrees(headingController.getTargetHeading()));

        telemetry.addData("Heading Error",
                Math.toDegrees(headingController.getHeadingError()));

        telemetry.addData("Heading Correction",
                headingController.getHeadingCorrection());

        telemetry.addData("Driver Turning",
                headingController.isDriverTurning());

        telemetry.addData("Capturing Heading",
                headingController.isCapturingHeading());

        telemetry.addData("Heading Hold Active",
                headingController.isHeadingHoldActive());

        telemetry.addData("Drive Multiplier", driveMultiplier);

        telemetry.update();
    }
}