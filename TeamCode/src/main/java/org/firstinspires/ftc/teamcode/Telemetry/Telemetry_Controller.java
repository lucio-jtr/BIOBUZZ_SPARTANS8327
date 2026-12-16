
package org.firstinspires.ftc.teamcode.Telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Controllers.Sorting_Controller;

public class Telemetry_Controller {

    private Telemetry telemetry;

    // --------- INITIALIZATION ---------

    public void init(Telemetry telemetry) {
        this.telemetry = telemetry;
    }

    // --------- MAIN UPDATE ---------

    public void update(Sorting_Controller sortingController) {

        telemetry.clearAll();

        telemetry.addLine("========== SPARTANS 8327 ==========");
        telemetry.addLine("             TELEOP");
        telemetry.addLine("===================================");

        // --------- SORTING ---------

        telemetry.addLine(" ");
        telemetry.addLine("---------- SORTING ----------");

        telemetry.addData(
                "Sorting Status",
                sortingController.getSortingStatus()
        );

        telemetry.addData(
                "Distance (cm)",
                "%.2f",
                sortingController.getSensorDistance()
        );

        telemetry.addData(
                "Detection Active",
                sortingController.isDetectionActive()
        );

        telemetry.addData(
                "Middle Available",
                sortingController.isMiddle()
        );

        telemetry.addData(
                "Nectar Detected",
                sortingController.isNectarDetected()
        );

        telemetry.addData(
                "Pollen Detected",
                sortingController.isPollenDetected()
        );

        telemetry.addLine("===================================");

        telemetry.update();
    }
}