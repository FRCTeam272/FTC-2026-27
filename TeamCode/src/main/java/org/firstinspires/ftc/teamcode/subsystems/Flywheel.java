package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.teamcode.util.Context;

@Config
public final class Flywheel {

    public static PIDFCoefficients MOTOR_VELO_PID = new PIDFCoefficients(22, 0, 0, 16.1); //tuned 12/10/26

    // Original BangBang Flywheel Method, didn't regain speed very well
//    public static double kP = 0.0072; //NOT R^2!!! Tune incrementally per instructions in SysldTuner
//    public static double kV = 0.0004;
//    public static double kS = 0.2948;
    public static int velocityTolerance = 30;
    private final DcMotorEx flywheelMotor;

    private VoltageSensor batteryVoltageSensor;
    private final Context context;
    private Mode mode = Mode.OFF;
    private double target = 0; //was 1500, put at 0 once there is a shooting controller
    private double manualAdjust = 0;
    private final double MAX_VELOCITY = 2000; // max allowed target velocity

    public Flywheel(Context context) {
        this.context = context;

        // ================== MOTORS ================== \\
        flywheelMotor = context.motor("flywheel");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // RUE limits max motor speed to 85% by default
        // Raise that limit to 100%
        MotorConfigurationType motorConfigurationType = flywheelMotor.getMotorType().clone();
        motorConfigurationType.setAchieveableMaxRPMFraction(1.0);
        flywheelMotor.setMotorType(motorConfigurationType);

        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER); //was WITHOUT for original

        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        batteryVoltageSensor = context.hardwareMap.voltageSensor.iterator().next();
    }

    public void setTarget(double target) {
        if (target + manualAdjust > MAX_VELOCITY) {
            this.target = MAX_VELOCITY;
        } else {
        this.target = target + manualAdjust; }
    }

    public void setManualAdjust(double adjustment) {
        this.manualAdjust = manualAdjust + adjustment;
    }

    // Zeroes out manualAdjust, just in case it gets out of control
    public void zeroManualAdjust() {
        this.manualAdjust = 0;
    }

    public void off() {
        mode = Mode.OFF;
    }

    public void on() {
        mode = Mode.VELOCITY;
    }

    public void toggle() {
        mode = mode == Mode.OFF ? Mode.VELOCITY : Mode.OFF;
    }

    public double getVelocity() {
        return flywheelMotor.getVelocity();
    } // ticks/sec of motor

    public double getTarget() {
        return target;
    }

    public double getManualAdjust() {
        return manualAdjust;
    }

    public boolean atTarget() {
        return Math.abs( getVelocity() - target) <= velocityTolerance;
    }

    private void setPIDFCoefficients(DcMotorEx motor, PIDFCoefficients coefficients) {
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                coefficients.p, coefficients.i, coefficients.d, coefficients.f * 12 / batteryVoltageSensor.getVoltage()
        ));
    }

    public Command periodic() {
        return infinite(() -> {
//            double voltage = batteryVoltageSensor.getVoltage();
//            double voltageScale = (voltage > 0) ? (12.0 / voltage) : 1.0;

            switch (mode) {
                case OFF:
                    flywheelMotor.setPower(0);
                    return;
                case VELOCITY:

                    setPIDFCoefficients(flywheelMotor, MOTOR_VELO_PID);
                    flywheelMotor.setVelocity(target);

                    /// Original BangBang Flywheel Method
//                    double velocity = flywheelMotor.getVelocity();
//                    double power = (kP * (target - velocity) + kV * target + kS * Math.signum(target)) * voltageScale;
////                    double power = kP * (target - velocity) + kV * target + kS * Math.signum(target);
//                    flywheelMotor.setPower(power);
                    break;
            }

            context.telemetry.addData("Flywheel/velocity", getVelocity());
            context.telemetry.addData("Flywheel/target", target);
            context.telemetry.addData("Flywheel/manualAdjust", manualAdjust);
//            context.telemetry.addData("Flywheel/voltage", voltage);

        });
    }

    enum Mode {
        OFF,
        VELOCITY
    }
}
