package org.firstinspires.ftc.teamcode.Subsystems.Controllers;

import com.pedropathing.follower.Follower;

/*
 * HEADING CONTROLLER
 *
 * PURPOSE:
 * Maintains the robot's heading automatically using a PID controller.
 *
 * MAIN FUNCTIONS:
 * 1. Reads the robot's current heading from Pedro Pathing.
 * 2. Detects when the driver is manually rotating the robot.
 * 3. Waits for the robot to stabilize after releasing the joystick.
 * 4. Captures the new heading as the target heading.
 * 5. Calculates the heading error.
 * 6. Applies PID correction to maintain the target heading.
 * 7. Provides telemetry data through public getter methods.
 *
 * HOW TO USE:
 * Initialize this controller with an existing Pedro Pathing Follower.
 * Call update(driverTurn) inside the TeleOp loop.
 * Use the returned value as the robot's heading correction.
 *
 * IMPORTANT:
 * This class does not control motors or update the Follower.
 * Those responsibilities remain in the main TeleOp class.
 */

public class Heading_Controller {

    // Pedro Pathing
    private Follower follower;

    // HEADING HOLD
    private double targetHeading;
    private double currentHeading;
    private double headingError;

    private boolean wasTurning = false;
    private boolean capturingHeading = false;
    private boolean driverTurning = false;

    private long headingReleaseTime;

    // PID
    private double headingIntegral = 0;
    private double previousHeadingError = 0;
    private long previousTime;

    private double headingCorrection = 0;

    // PID CONFIGURATION
    public static double KP = 0.79;
    public static double KI = 0.0;
    public static double KD = 0.0025;

    // CONTROL CONFIGURATION
    public static double TURN_DEADBAND = 0.05;
    public static double HEADING_CAPTURE_DELAY = 0.20;

    // INITIALIZATION
    public void initialize(Follower follower) {

        this.follower = follower;

        currentHeading = follower.pose().heading();
        targetHeading = currentHeading;

        resetPID();

        wasTurning = false;
        capturingHeading = false;
        driverTurning = false;

    }

    // RESET HEADING CONTROLLER
    public void reset() {

        currentHeading = follower.pose().heading();
        targetHeading = currentHeading;

        headingIntegral = 0;
        previousHeadingError = 0;
        headingCorrection = 0;

        previousTime = System.nanoTime();

        wasTurning = false;
        capturingHeading = false;
        driverTurning = false;

    }

    // MAIN HEADING UPDATE
    public double update(double driverTurn) {

        // CURRENT HEADING
        currentHeading = follower.pose().heading();

        headingError = normalizeAngle(
                targetHeading - currentHeading
        );

        driverTurning =
                Math.abs(driverTurn) > TURN_DEADBAND;

        headingCorrection = 0;

        // 1. DRIVER IS TURNING
        if (driverTurning) {

            wasTurning = true;
            capturingHeading = false;

            resetPID();

        }

        // 2. DRIVER RELEASED THE JOYSTICK
        else if (wasTurning && !capturingHeading) {

            capturingHeading = true;

            headingReleaseTime = System.nanoTime();

            resetPID();

        }

        // 3. WAIT FOR ROBOT STABILIZATION
        else if (capturingHeading) {

            long currentTime = System.nanoTime();

            double elapsedTime =
                    (currentTime - headingReleaseTime)
                            / 1_000_000_000.0;

            if (elapsedTime >= HEADING_CAPTURE_DELAY) {

                currentHeading = follower.pose().heading();

                targetHeading = currentHeading;

                headingError = 0;

                resetPID();

                capturingHeading = false;
                wasTurning = false;

            }

        }

        // 4. NORMAL HEADING HOLD
        else {

            headingError = normalizeAngle(
                    targetHeading - currentHeading
            );

            long currentTime = System.nanoTime();

            double deltaTime =
                    (currentTime - previousTime)
                            / 1_000_000_000.0;

            previousTime = currentTime;

            if (deltaTime <= 0) {
                deltaTime = 0.001;
            }

            // PROPORTIONAL
            double proportional =
                    KP * headingError;

            // INTEGRAL
            headingIntegral +=
                    headingError * deltaTime;

            double integral =
                    KI * headingIntegral;

            // DERIVATIVE
            double derivative =
                    (headingError - previousHeadingError)
                            / deltaTime;

            double derivativeTerm =
                    KD * derivative;

            previousHeadingError = headingError;

            // PID OUTPUT
            headingCorrection =
                    proportional
                            + integral
                            + derivativeTerm;

            // LIMIT CORRECTION
            headingCorrection =
                    Math.max(
                            -1.0,
                            Math.min(1.0, headingCorrection)
                    );

        }

        return headingCorrection;
    }

    // RESET PID VARIABLES
    private void resetPID() {

        headingIntegral = 0;
        previousHeadingError = 0;

        previousTime = System.nanoTime();

    }

    // NORMALIZE ANGLE
    private double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }

        return angle;
    }

    // ==========================================
    // PUBLIC DATA / TELEMETRY
    // ==========================================

    public double getCurrentHeading() {
        return currentHeading;
    }

    public double getTargetHeading() {
        return targetHeading;
    }

    public double getHeadingError() {
        return headingError;
    }

    public double getHeadingCorrection() {
        return headingCorrection;
    }

    public boolean isDriverTurning() {
        return driverTurning;
    }

    public boolean isCapturingHeading() {
        return capturingHeading;
    }

    public boolean isHeadingHoldActive() {
        return !driverTurning && !capturingHeading;
    }

    public double getHeadingIntegral() {
        return headingIntegral;
    }

    public double getKP() {
        return KP;
    }

    public double getKI() {
        return KI;
    }

    public double getKD() {
        return KD;
    }

}