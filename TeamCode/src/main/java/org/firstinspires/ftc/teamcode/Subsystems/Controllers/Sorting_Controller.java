
package org.firstinspires.ftc.teamcode.Subsystems.Controllers;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Hardware.Mecanism;

public class Sorting_Controller {

    // --------- HARDWARE ---------
    private Mecanism mecanism;

    // --------- SORTING STATES ---------
    private boolean middle = true;
    private boolean detectionActive = false;

    // --------- TIMERS ---------
    private final ElapsedTime detectionTimer = new ElapsedTime();

    private static final double DETECTION_DELAY = 1.0;
    private static final double DETECTION_DISTANCE = 5.2;

    // --------- TELEMETRY DATA ---------
    private double sensorDistance = 0;

    private String sortingStatus = "WAITING";

    private boolean nectarDetected = false;
    private boolean pollenDetected = false;

    // =================================================
    // INITIALIZATION
    // =================================================

    public void init(Mecanism mecanism) {

        this.mecanism = mecanism;

        mecanism.intake_1(0);
        mecanism.pusher(0);

        mecanism.disable_clasificator();
        mecanism.servo_selector(0);

        middle = true;
        detectionActive = false;

        sortingStatus = "WAITING";
    }

    // =================================================
    // MAIN UPDATE
    // =================================================

    public void update(boolean intakeActive) {

        // --------- DISTANCE SENSOR ---------
        sensorDistance = mecanism.getDistance(DistanceUnit.CM);

        // --------- AUTOMATIC SORTING ---------

        if (sensorDistance < DETECTION_DISTANCE && middle) {

            mecanism.enable_clasificator();

            mecanism.clasificator(0.14);
            mecanism.servo_selector(0.79);

            detectionTimer.reset();

            detectionActive = true;
            middle = false;

            nectarDetected = true;
            pollenDetected = false;

            sortingStatus = "NECTAR";
        }

        // --------- DETECTION DELAY ---------

        if (detectionActive) {

            if (detectionTimer.seconds() >= DETECTION_DELAY) {

                mecanism.clasificator(0.19);

                mecanism.disable_clasificator();

                mecanism.servo_selector(0);

                middle = true;
                detectionActive = false;

                nectarDetected = false;
                pollenDetected = true;

                sortingStatus = "POLLEN";
            }
        }

        // --------- DRIVER INTAKE CONTROL ---------

        if (intakeActive) {

            mecanism.intake_1(1.0);
            mecanism.pusher(1.0);

        } else {

            mecanism.intake_1(0);
            mecanism.pusher(0);
        }

        // --------- RESET STATUS ---------

        if (!detectionActive && middle && sortingStatus.equals("POLLEN")) {
            sortingStatus = "WAITING";
        }
    }

    // =================================================
    // TELEMETRY GETTERS
    // =================================================

    public double getSensorDistance() {
        return sensorDistance;
    }

    public String getSortingStatus() {
        return sortingStatus;
    }

    public boolean isMiddle() {
        return middle;
    }

    public boolean isDetectionActive() {
        return detectionActive;
    }

    public boolean isNectarDetected() {
        return nectarDetected;
    }

    public boolean isPollenDetected() {
        return pollenDetected;
    }

}