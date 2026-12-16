package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.Controllers.Heading_Controller;

@TeleOp(name = "TeleOp BIOBUZZ L", group = "Tests")

public class TeleOp_L extends OpMode {

    private Follower follower;

    // ==========================================
    // HEADING CONTROLLER
    // ==========================================

    private Heading_Controller headingController;

    // ==========================================
    // DRIVE VARIABLES
    // ==========================================

    private double forward;
    private double strafe;
    private double turn;

    private double headingCorrection;
    private double finalTurn;

    @Override
    public void init() {

        // Initialize Pedro Pathing
        follower = Constants.create(hardwareMap);

        // Initialize Heading Controller
        headingController = new Heading_Controller();

        telemetry.addLine("HEADING HOLD");
        telemetry.addLine("Pedro Pathing Initialized");
        telemetry.addLine("Ready to START");
        telemetry.update();
    }

    @Override
    public void start() {

        // Capture initial heading
        follower.update();

        headingController.initialize(follower);
    }

    @Override
    public void loop() {

        // ======================================
        // 1. GAMEPAD INPUTS
        // ======================================

        forward = -gamepad1.left_stick_y;

        strafe = gamepad1.left_stick_x;

        turn = gamepad1.right_stick_x;


        // ======================================
        // 2. HEADING CONTROLLER
        // ======================================

        headingCorrection =
                headingController.update(turn);


        // ======================================
        // 3. FINAL ROTATION
        // ======================================

        finalTurn = turn + headingCorrection;

        finalTurn = Math.max(
                -1.0,
                Math.min(1.0, finalTurn)
        );


        // ======================================
        // 4. PEDRO PATHING
        // ======================================

        follower.manual(
                forward,
                strafe,
                finalTurn
        );

        follower.update();


        // ======================================
        // 5. TELEMETRY
        // ======================================

        telemetry.addLine("===== HEADING HOLD =====");

        telemetry.addData(
                "Current Heading",
                "%.2f deg",
                Math.toDegrees(
                        headingController.getCurrentHeading()
                )
        );

        telemetry.addData(
                "Target Heading",
                "%.2f deg",
                Math.toDegrees(
                        headingController.getTargetHeading()
                )
        );

        telemetry.addData(
                "Heading Error",
                "%.2f deg",
                Math.toDegrees(
                        headingController.getHeadingError()
                )
        );

        telemetry.addData(
                "Correction",
                "%.4f",
                headingCorrection
        );

        telemetry.addData(
                "Final Turn",
                "%.4f",
                finalTurn
        );

        telemetry.addLine("===== CONTROLLER STATUS =====");

        telemetry.addData(
                "Driver Turning",
                headingController.isDriverTurning()
        );

        telemetry.addData(
                "Capturing Heading",
                headingController.isCapturingHeading()
        );

        telemetry.addData(
                "Heading Hold Active",
                headingController.isHeadingHoldActive()
        );

        telemetry.addLine("===== PID PARAMETERS =====");

        telemetry.addData("KP", headingController.getKP());
        telemetry.addData("KI", headingController.getKI());
        telemetry.addData("KD", headingController.getKD());

        telemetry.update();
    }

    @Override
    public void stop() {
        // Reset Heading Controller
        headingController.reset();
    }
}