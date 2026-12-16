package org.firstinspires.ftc.teamcode.Help.Fixed;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "Motor RPM Control", group = "TeleOp")

public class MotorRPM extends OpMode {

    private DcMotorEx motor;

    // CAMBIAR SEGUN EL MODELO DEL MOTOR
    private static final double TICKS_PER_REV = 537.7;

    private static final double STEP_RPM = 50;

    private double targetRPM = 0;

    private boolean previousUp = false;
    private boolean previousDown = false;
    private boolean previousA = false;

    private VoltageSensor batteryVoltage;

    @Override
    public void init() {

        // Nombre configurado en el Robot Controller
        motor = hardwareMap.get(DcMotorEx.class, "motor");

        motor.setDirection(DcMotor.Direction.REVERSE);

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motor.setVelocity(0);

        batteryVoltage = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Motor RPM Control");
        telemetry.addLine("Listo para iniciar");
        telemetry.update();
    }

    @Override
    public void loop() {

        // SUBIR RPM
        if (gamepad1.dpad_up && !previousUp) {
            targetRPM += STEP_RPM;
        }

        // BAJAR RPM
        if (gamepad1.dpad_down && !previousDown) {
            targetRPM -= STEP_RPM;
        }

        // Limitar RPM entre 0 y 300
        targetRPM = Math.min(targetRPM, 300);
        targetRPM = Math.max(targetRPM, 0);

        // BOTON A: detener
        if (gamepad1.a && !previousA) {
            targetRPM = 0;
        }

        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousA = gamepad1.a;

        // Convertir RPM a ticks por segundo
        double targetTicksPerSecond = targetRPM * TICKS_PER_REV / 60.0;

        // CONTROL DE VELOCIDAD
        motor.setVelocity(targetTicksPerSecond);

        // Leer encoder
        double currentTicksPerSecond = motor.getVelocity();

        double currentRPM = currentTicksPerSecond * 60.0 / TICKS_PER_REV;

        // INFORMACION EN DRIVER STATION
        telemetry.addData("RPM deseadas", "%.1f", targetRPM);

        telemetry.addData("RPM actuales", "%.1f", currentRPM);

        telemetry.addData("Error RPM", "%.1f", targetRPM - currentRPM);

        telemetry.addData("Potencia", "%.2f", motor.getPower());

        telemetry.addData("Bateria (V)", "%.2f V", batteryVoltage.getVoltage());

        telemetry.update();
    }

    @Override
    public void stop() {
        targetRPM = 0;
        motor.setVelocity(0);
        motor.setPower(0);
    }
}