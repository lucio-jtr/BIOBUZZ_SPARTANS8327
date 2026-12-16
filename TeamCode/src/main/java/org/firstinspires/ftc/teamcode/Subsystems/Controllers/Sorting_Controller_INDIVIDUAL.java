package org.firstinspires.ftc.teamcode.Subsystems.Controllers;



import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Hardware.Mecanism;


@TeleOp(name = "Sorting Controller", group = "Controller")
public class Sorting_Controller_INDIVIDUAL extends OpMode {
    private DistanceSensor distanceSensor;

    Mecanism mecanism = new Mecanism();

    //TL: servo:
    boolean servo_angle_RBflag;
    boolean servo_angle_LBflag;
    double servo_angle_pos = 0.19;

    boolean middle = true;


    // Control del tiempo del shooter
    private ElapsedTime shooterTimer = new ElapsedTime();

    private double SHOOTER_DELAY = 1.0; // Segundos que permanecerá encendido

    private boolean shooterActive = false;


    private ElapsedTime detectionTimer = new ElapsedTime();

    private double DETECTION_DELAY = 1.0; // Segundos de espera antes del shooter

    private boolean detectionActive = false;

    @Override
    public void init(){
        distanceSensor = hardwareMap.get(DistanceSensor.class, "sensor_distance");

        mecanism.initAll(hardwareMap);
        //mecanism.turret(servo_angle_pos);

        mecanism.disable_clasificator();
        mecanism.servo_selector(0);
    }


    @Override
    public void loop (){
        double sensor_distance = distanceSensor.getDistance(DistanceUnit.CM);

        if (sensor_distance < 5.2 && middle == true) {
            mecanism.enable_clasificator();
            mecanism.clasificator(0.14);
            mecanism.servo_selector(0.79);
            telemetry.addLine("NECTAR");

            detectionTimer.reset();
            detectionActive = true;

            middle = false;
        }

// Esperar antes de activar el shooter
        if (detectionActive && !shooterActive) {

            if (detectionTimer.seconds() >= DETECTION_DELAY) {

                //mecanism.shooter(1.0);

                //shooterTimer.reset();
                //shooterActive = true;

                mecanism.clasificator(0.19);
                mecanism.disable_clasificator();
                mecanism.servo_selector(0);
                telemetry.addLine("POLLEN");
                middle = true;

                detectionActive = false;
            }
        }

        /*if (shooterActive) {

            if (shooterTimer.seconds() >= SHOOTER_DELAY) {
                //mecanism.shooter(0);

                mecanism.turret(0.19);
                mecanism.desactivar_servo();

                switch1 = false;
                middle = true;
                shooterActive = false;
            }
        }*/




        /*if (gamepad1.dpad_left) {
            mecanism.shooter(1.0);
            middle = false;
        }
        if (gamepad1.dpad_right) {
            mecanism.shooter(0);
            middle = true;
        }



        if (gamepad1.a) {
            middle = true;
        }
        if (gamepad1.b) {
            middle = false;
        }*/

        if (gamepad1.right_trigger_pressed) {
            mecanism.intake_1(1.0);
            mecanism.pusher(1.0);
        }
        else {
            mecanism.intake_1(0);
            mecanism.pusher(0);
        }

        telemetry.addData("Servo pos: ", servo_angle_pos);
        telemetry.addData("range", String.format("%.01f mm", distanceSensor.getDistance(DistanceUnit.MM)));
        telemetry.addData("range", String.format("%.01f cm", distanceSensor.getDistance(DistanceUnit.CM)));
        telemetry.addData("range", String.format("%.01f m", distanceSensor.getDistance(DistanceUnit.METER)));
        telemetry.addData("range", String.format("%.01f in", distanceSensor.getDistance(DistanceUnit.INCH)));

        telemetry.update();
    }
}