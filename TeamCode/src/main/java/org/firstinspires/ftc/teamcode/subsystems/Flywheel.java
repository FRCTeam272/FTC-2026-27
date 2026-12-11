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

//    public static PIDFCoefficients MOTOR_VELO_PID = new PIDFCoefficients(40, 0, 0, 16.6); //tuned 12/11/26

    // Original BangBang Flywheel Method, didn't regain speed very well
//    public static double kP = 0.0072; //NOT R^2!!! Tune incrementally per instructions in SysldTuner
//    public static double kV = 0.0004;
//    public static double kS = 0.2948;

    public static double pkS = 0.04, pkV = 0.0003937, pkP = 0.003; //p stands for pollen (from the code I copied it from)
    private final DcMotorEx flywheelMotor;
    private VoltageSensor batteryVoltageSensor;
    private double lastUpdatedVoltage = 0;
    private final Context context;
    private Mode mode = Mode.OFF;
    private double target = 0; //was 1500, put at 0 once there is a shooting controller
    private double manualAdjust = 0;
    private final double MAX_VELOCITY = 2000; // max allowed target velocity
    public static int velocityTolerance = 30;
    public static double VOLTAGE_THRESHOLD = 0.25; // Re-sync PIDF if battery voltage drops/rises by 0.25V
    public static double powerThreshold = 140;
    private long atSpeedSince = -1;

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

        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); //was WITH for PIDF method
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        batteryVoltageSensor = context.hardwareMap.voltageSensor.iterator().next();
//        setPIDFCoefficients(flywheelMotor, MOTOR_VELO_PID);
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

//    public boolean atTarget() {
//        return Math.abs( getVelocity() - target) <= velocityTolerance;
//    }

    public boolean atTarget() {
        if (mode == Mode.OFF || target <= 0) {
            return false;
        }
        double settleMs = 20;
        return atSpeedSince >= 0 && System.nanoTime() - atSpeedSince >= (long) (settleMs * 1e6);
    }

//    private void setPIDFCoefficients(DcMotorEx motor, PIDFCoefficients coefficients) {
//        double currentVoltage = batteryVoltageSensor.getVoltage();
//        if (currentVoltage > 0) {
//            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
//                    coefficients.p, coefficients.i, coefficients.d, coefficients.f * 12.0 / currentVoltage
//            ));
//            lastUpdatedVoltage = currentVoltage;
//        }
//    }

    /// Bang-Bang + Feedforward/P
    /// To minimize recovery time between shots in FTC, a hybrid Bang-Bang + Feedforward/PID controller
    /// is widely considered the best software method, paired with voltage compensation and proper mechanical inertia.
    public void updateFeedforward() {
        double pollenError = getTarget() - getVelocity();
        double pollenTargetVelocity = getTarget();
        if (target > 0 && Math.abs(pollenError) <= velocityTolerance) {
            if (atSpeedSince < 0) {
                atSpeedSince = System.nanoTime();
            }
        } else {
            atSpeedSince = -1;
        }

        double pollenPower;
        if(Math.abs(pollenError) > powerThreshold)
        {
            pollenPower = pollenTargetVelocity > flywheelMotor.getVelocity() ? 1 : 0;
        } else {
            double currentVoltage = batteryVoltageSensor.getVoltage();
            double voltageScale = (currentVoltage > 0) ? (12.0 / currentVoltage) : 1.0;

            double feedforward = ((pkV * pollenTargetVelocity) + (pkS * Math.signum(pollenTargetVelocity))) * voltageScale;
            double feedback = pkP * pollenError;

            pollenPower = feedforward + feedback;
        }

        pollenPower = Math.max(-1.0, Math.min(1.0, pollenPower));
        flywheelMotor.setPower(pollenPower);
    }

//    private void updatePIDFIfVoltageChanged() {
//        double currentVoltage = batteryVoltageSensor.getVoltage();
//        if (lastUpdatedVoltage == 0 || Math.abs(currentVoltage - lastUpdatedVoltage) >= VOLTAGE_THRESHOLD) {
//            setPIDFCoefficients(flywheelMotor, MOTOR_VELO_PID);
//        }
//    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case OFF:
                    //flywheelMotor.setVelocity(0);
                    flywheelMotor.setPower(0);
                    break;
                case VELOCITY:
                    //updatePIDFIfVoltageChanged();
                    //flywheelMotor.setVelocity(target);

                    updateFeedforward();
                    break;
            }

            context.telemetry.addData("Flywheel/velocity", getVelocity());
            context.telemetry.addData("Flywheel/target", target);
            context.telemetry.addData("Flywheel/manualAdjust", manualAdjust);
            context.telemetry.addData("Flywheel/voltage", batteryVoltageSensor.getVoltage());
        });
    }

    enum Mode {
        OFF,
        VELOCITY
    }
}
