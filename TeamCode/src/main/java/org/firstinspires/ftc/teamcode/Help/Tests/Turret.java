package org.firstinspires.ftc.teamcode.Help.Tests;



import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret")
public class Turret extends OpMode {

    //TL: Servos:

    private Servo turret;
    private Servo servo_angle;
    private Servo servo_selector;


    double turret_pos = 0.43;
    double servo_angle_pos = 0.73;
    double servo_selector_pos = 0.54;

    final double SERVO_INCREMENT = 0.01;

    final double SERVO_MIN = 0.0;
    final double SERVO_MAX = 1.0;


    //TL: Shooter:

    private DcMotorEx shooter;

    // RPM objetivo de la rueda lanzadora
    double targetWheelRPM = 0;

    final double RPM_INCREMENT = 100;

    final double MAX_MOTOR_RPM = 7000;

    // 1 vuelta del motor = 1.5 vueltas de la rueda
    final double GEAR_RATIO = 1.5;

    double motorRPM;

    double ticksPerRev;


    //TL: Shooter direction:

    boolean shooterReverse = false;
    boolean shooterReverseFlag = false;


    //TL: Servo Flags:

    boolean turret_left_flag;
    boolean turret_right_flag;

    boolean angle_left_flag;
    boolean angle_right_flag;

    boolean selector_left_flag;
    boolean selector_right_flag;


    //TL: RPM Flags:

    boolean rpm_up_flag;
    boolean rpm_down_flag;


    @Override
    public void init() {

        turret = hardwareMap.get(
                Servo.class, "turret");

        servo_angle = hardwareMap.get(
                Servo.class, "servo_angle");

        servo_selector = hardwareMap.get(
                Servo.class, "servo_selector");

        shooter = hardwareMap.get(
                DcMotorEx.class, "shooter");


        //TL: Servo positions:

        turret.setPosition(turret_pos);

        servo_angle.setPosition(servo_angle_pos);

        servo_selector.setPosition(servo_selector_pos);


        //TL: Shooter:

        shooter.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setVelocity(0);

        ticksPerRev =
                shooter.getMotorType().getTicksPerRev();


        telemetry.addLine("Turret listo");

        telemetry.addData(
                "Ticks por revolución",
                ticksPerRev);

        telemetry.update();
    }


    @Override
    public void loop() {
        //TL: TURRET:

        boolean turret_left = gamepad2.dpad_left;
        boolean turret_right = gamepad2.dpad_right;

        if (turret_left && !turret_left_flag) {
            turret_pos -= SERVO_INCREMENT;
        }

        if (turret_right && !turret_right_flag) {
            turret_pos += SERVO_INCREMENT;
        }

        turret_pos = Range.clip(
                turret_pos, SERVO_MIN, SERVO_MAX);

        turret.setPosition(turret_pos);

        turret_left_flag = turret_left;
        turret_right_flag = turret_right;


        //TL: Servo angle:

        boolean angle_left = gamepad2.left_bumper;
        boolean angle_right = gamepad2.right_bumper;

        if (angle_left && !angle_left_flag) {
            servo_angle_pos -= SERVO_INCREMENT;
        }

        if (angle_right && !angle_right_flag) {
            servo_angle_pos += SERVO_INCREMENT;
        }

        servo_angle_pos = Range.clip(
                servo_angle_pos, SERVO_MIN, SERVO_MAX);

        servo_angle.setPosition(servo_angle_pos);

        angle_left_flag = angle_left;
        angle_right_flag = angle_right;


        //TL: Servo selector:

        boolean selector_left = gamepad2.x;
        boolean selector_right = gamepad2.y;

        if (selector_left && !selector_left_flag) {
            servo_selector_pos -= SERVO_INCREMENT;
        }

        if (selector_right && !selector_right_flag) {
            servo_selector_pos += SERVO_INCREMENT;
        }

        servo_selector_pos = Range.clip(
                servo_selector_pos, SERVO_MIN, SERVO_MAX);

        servo_selector.setPosition(servo_selector_pos);

        selector_left_flag = selector_left;
        selector_right_flag = selector_right;


        //TL: Shooter RPM:

        boolean rpm_up = gamepad1.dpad_up;
        boolean rpm_down = gamepad1.dpad_down;

        if (rpm_up && !rpm_up_flag) {
            targetWheelRPM += RPM_INCREMENT;
        }

        if (rpm_down && !rpm_down_flag) {
            targetWheelRPM -= RPM_INCREMENT;
        }

        rpm_up_flag = rpm_up;
        rpm_down_flag = rpm_down;


        // Evitar RPM negativas
        targetWheelRPM = Math.max(
                0, targetWheelRPM);


        //TL: Change direction:

        boolean reverseButton = gamepad1.a;

        if (reverseButton && !shooterReverseFlag) {

            shooterReverse = !shooterReverse;
        }

        shooterReverseFlag = reverseButton;


        //TL: RPM convertion:

        // RPM de rueda -> RPM de motor
        motorRPM = targetWheelRPM / GEAR_RATIO;

        motorRPM = Range.clip(
                motorRPM, 0, MAX_MOTOR_RPM);


        // Convertir RPM a ticks por segundo
        double targetTicksPerSecond =
                motorRPM * ticksPerRev / 60.0;


        //TL: Aplicar velocidad:

        if (shooterReverse) {

            shooter.setVelocity(
                    -targetTicksPerSecond);

        } else {

            shooter.setVelocity(
                    targetTicksPerSecond);
        }


        //TL: Telemetry:

        telemetry.addLine("Servos: ");

        telemetry.addData(
                "Turret position",
                turret_pos);

        telemetry.addData("Servo Angle position", servo_angle_pos);

        telemetry.addData("Selector position", servo_selector_pos);


        telemetry.addLine("Shooter: ");

        telemetry.addData("Wheel RPM target", targetWheelRPM);

        telemetry.addData("Motor RPM target", motorRPM);

        telemetry.addData("Motor RPM actual", shooter.getVelocity() * 60.0 / ticksPerRev);

        telemetry.addData("Direction", shooterReverse ? "REVERSE" : "FORWARD");

        telemetry.addData("Encoder ticks/sec", shooter.getVelocity());

        telemetry.update();
    }


    @Override
    public void stop() {
        shooter.setVelocity(0);
    }
}
