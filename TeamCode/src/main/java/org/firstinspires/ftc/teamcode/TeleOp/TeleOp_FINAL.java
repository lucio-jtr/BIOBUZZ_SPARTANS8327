package org.firstinspires.ftc.teamcode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Hardware.Mecanism;
import org.firstinspires.ftc.teamcode.Subsystems.Controllers.Sorting_Controller;
import org.firstinspires.ftc.teamcode.Telemetry.Telemetry_Controller;

@TeleOp(name = "SPARTANS - TeleOp FINAL")
public class TeleOp_FINAL extends OpMode {

    private Mecanism mecanism = new Mecanism();

    //TL: CONTROLLERS

    private Sorting_Controller sortingController =
            new Sorting_Controller();

    // =============================================
    // TELEMETRY
    // =============================================

    private Telemetry_Controller telemetryController =
            new Telemetry_Controller();

    // =============================================
    // INITIALIZATION
    // =============================================

    @Override
    public void init() {

        // --------- HARDWARE ---------

        mecanism.initAll(hardwareMap);

        // --------- CONTROLLERS ---------

        sortingController.init(mecanism);

        // --------- TELEMETRY ---------

        telemetryController.init(telemetry);

        telemetry.addLine("SPARTANS 8327");
        telemetry.addLine("TeleOp Initialized");
        telemetry.update();
    }

    // =============================================
    // LOOP
    // =============================================

    @Override
    public void loop() {

        // =========================================
        // DRIVER 1 - CONTROLS
        // =========================================

        // Intake
        boolean intakeActive = gamepad1.right_trigger > 0.5;

        // =========================================
        // CONTROLLERS UPDATE
        // =========================================

        sortingController.update(intakeActive);

        // =========================================
        // TELEMETRY UPDATE
        // =========================================

        telemetryController.update(sortingController);
    }

    // =============================================
    // STOP
    // =============================================

    @Override
    public void stop() {

        mecanism.intake_1(0);
        mecanism.intake_2(0);

        mecanism.pusher(0);
        mecanism.shooter(0);
    }
}