package org.firstinspires.ftc.teamcode.Subsystems.Hardware;



import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**TL: PORTS
 *>>Control Hub:
 * motores:
 *  ("rightFront")  //0
 *  ("leftFront")    //1
 *  ("rightRear")    //2
 *  ("leftRear")  //3
 * Servos:
 *  ("saca_flores") //0
 *  ("servo_angle") //1
 *  ("servo_selector") //2
 *  ("clasificator") //3
 *  ("turret") //4
 * <p>
 * I2C:
 *  ("pinpoint") = 1
 *  ("sensor_distance") = 2
 *
 *
 *>>Expansion Hub;
 * motores:
 *  ("intake_1") = 0
 *  ("intake_2") = 1
 *  ("pusher") = 2
 *  ("shooter") = 3
 * servos:
 *
 */

public class Mecanism {
    // Tl:--------- INTAKE ---------
    public DcMotor intake_1;
    public DcMotor intake_2;

    // TL: -------- TURRET ---------
    public Servo turret;
    public Servo servo_angle;
    public Servo servo_selector;
    public DcMotor shooter;

    //TL: --------- SACAFLORES ----------
    public Servo saca_flores;

    //TL: --------- SORTING PART ----------
    public DcMotor pusher;
    public Servo clasificator;

    //TL: ------------ SENSORS ------------
    public DistanceSensor sensor_distance;


    public void initAll(HardwareMap hwMap){
        // Tl:--------- INTAKE ---------
        intake_1 = hwMap.get(DcMotor.class, "intake_1");
        intake_1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake_2 = hwMap.get(DcMotor.class, "intake_2");
        intake_2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        // TL: -------- TURRET ---------
        turret = hwMap.get(Servo.class, "turret");

        servo_angle = hwMap.get(Servo.class, "servo_angle");

        servo_selector = hwMap.get(Servo.class, "servo_selector");

        //fixme: Shooter motor needs encoder
        shooter = hwMap.get(DcMotor.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        //TL: --------- SACAFLORES ----------
        saca_flores = hwMap.get(Servo.class, "saca_flores");


        //TL: --------- SORTING PART ----------
        pusher = hwMap.get(DcMotor.class, "pusher");
        pusher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        clasificator = hwMap.get(Servo.class, "clasificator");


        //TL: ------------ SENSORS ------------
        sensor_distance = hwMap.get(DistanceSensor.class, "sensor_distance");
    }

    // Tl:--------- INTAKE ---------
    public void intake_1(double power) {
        intake_1.setPower(power);
    }
    public void intake_2(double power) {
        intake_2.setPower(power);
    }


    // TL: -------- TURRET ---------
    public void turret(double position) {
        turret.setPosition(position);
    }
    public void servo_angle(double position) {
        //MAX --> 0.8
        //MIN --> 0.43
        servo_angle.setPosition(position);
    }
    public void servo_selector(double position) {
        //Nectar --> 0.79
        //Pollen --> 0
        servo_selector.setPosition(position);
    }
    //fixme: Shooter is missing with encoder
    public void shooter(double power) {
        shooter.setPower(power);
    }


    //TL: --------- SACAFLORES ----------
    public void saca_flores(double position) {
        //NO ACTIVE: 0
        //ACTIVE:
        saca_flores.setPosition(position);
    }


    //TL: --------- SORTING PART ----------
    public void pusher(double power) {
        pusher.setPower(power);
    }
    public void clasificator(double position) {
        //MAX --> 0.19
        //MIN --> 0.14
        clasificator.setPosition(position);
    }
    public void enable_clasificator() {
        clasificator.getController().pwmEnable();
    }
    public void disable_clasificator() {
        clasificator.getController().pwmDisable();
    }


    //TL: ------------ SENSORS ------------
    public double getDistance(DistanceUnit unit) {
        return sensor_distance.getDistance(unit);
    }
}