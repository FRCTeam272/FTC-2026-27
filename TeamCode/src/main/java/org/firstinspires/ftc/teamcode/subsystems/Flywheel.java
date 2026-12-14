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
import org.firstinspires.ftc.teamcode.util.RobotConstants;

@Config
public final class Flywheel {

//    public static PIDFCoefficients MOTOR_VELO_PID = new PIDFCoefficients(40, 0, 0, 16.6); //tuned 12/11/26

    // Original BangBang Flywheel Method, didn't regain speed very well
//    public static double kP = 0.0072; //NOT R^2!!! Tune incrementally per instructions in SysldTuner
//    public static double kV = 0.0004;
//    public static double kS = 0.2464;

    public static double pkS = 0.2464, pkV = 0.0004, pkP = 0.009;//p stands for pollen (from the code I copied it from)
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
    public static double powerThreshold = 10;
    private long atSpeedSince = -1;

    ///Shot Detector Variables
    private double baselineVelocity = 0;
    private boolean shotInProgress = false;
    private int shotCount = 0;
    private long shotStartTime = 0;
    private double totalRecoveryTimeMs = 0;
    private int recoveryCount = 0;
    private double lastRecoveryTimeMs = 0;
    private double averageRecoveryTimeMs = 0;
    private boolean hasInitiallySpooledUp = false;
    private boolean shotDetectedThisLoop = false;

    public boolean wasShotFiredThisLoop() {
        return shotDetectedThisLoop;
    }

    // Tuning constants (in ticks per second)
    private static final double DROP_THRESHOLD = 150.0; // Velocity drop needed to trigger a shot
    private static final double RECOVERY_THRESHOLD = 50.0; // How close to baseline to reset
    private static final double ALPHA = 0.05; // Smoothing factor (lower = slower baseline adaptation)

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
        hasInitiallySpooledUp = false;
        shotInProgress = false;
    }

    public void on() {
        mode = Mode.VELOCITY;
        hasInitiallySpooledUp = false;
        shotInProgress = false;
    }

    public void toggle() {
        if (mode == Mode.OFF) {
            on();
        } else {
            off();
        }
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
        if (mode == Mode.OFF || target <= 0) {
            return false;
        }
        double settleMs = 20;
        return atSpeedSince >= 0 && System.nanoTime() - atSpeedSince >= (long) (settleMs * 1e6);
    }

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

    /**
     * Call this once per loop cycle while the flywheel is spinning.
     * @return true on the exact loop cycle a shot is detected.
     */
    public boolean shotDetector() {
        if (!hasInitiallySpooledUp) {
            if (atTarget()) {
                hasInitiallySpooledUp = true;
            } else {
                return false;
            }
        }

        double currentVelocity = getVelocity();

        // Initialize baseline on first run
        if (baselineVelocity == 0 && currentVelocity > 100) {
            baselineVelocity = currentVelocity;
        }

        // Only update the baseline when a shot isn't actively dragging the wheel down
        if (!shotInProgress) {
            baselineVelocity = (ALPHA * currentVelocity) + ((1.0 - ALPHA) * baselineVelocity);
        }

        double drop = baselineVelocity - currentVelocity;
        boolean shotDetectedThisLoop = false;

        // Detect the sudden dip in RPM, logs the system time
        if (!shotInProgress && drop > DROP_THRESHOLD) {
            shotInProgress = true;
            shotStartTime = System.nanoTime();
            shotDetectedThisLoop = true;
        }
        // Reset once the flywheel recovers so we don't double-count the same ball
        // Update recovery time metrics
        else if (shotInProgress && drop < RECOVERY_THRESHOLD) {
            shotInProgress = false;
            long recoveryDurationNs = System.nanoTime() - shotStartTime;
            lastRecoveryTimeMs = recoveryDurationNs / 1e6;
            totalRecoveryTimeMs += lastRecoveryTimeMs;
            recoveryCount++;
            averageRecoveryTimeMs = totalRecoveryTimeMs / recoveryCount;
        }

        return shotDetectedThisLoop;
    }


    public Command periodic() {
        return infinite(() -> {
            shotDetectedThisLoop = false;
            switch (mode) {
                case OFF:
                    //flywheelMotor.setVelocity(0);
                    flywheelMotor.setPower(0);
                    break;
                case VELOCITY:
                    updateFeedforward();

                    // Checks for a shot every loop cycle, updates shotCount if a shot is detected
                    if(shotDetector()) {
                        RobotConstants.ballsLaunched++;
                        shotDetectedThisLoop = true;
                        context.telemetry.addLine("Shot Fired");
                    }

                    break;
            }

            context.telemetry.addData("Flywheel/velocity", getVelocity());
            context.telemetry.addData("Flywheel/target", target);
            context.telemetry.addData("Flywheel/manualAdjust", manualAdjust);
            context.telemetry.addData("Flywheel/voltage", batteryVoltageSensor.getVoltage());
            context.telemetry.addData("Flywheel/lastRecoveryMs", lastRecoveryTimeMs);
            context.telemetry.addData("Flywheel/avgRecoveryMs", averageRecoveryTimeMs);
        });
    }

    enum Mode {
        OFF,
        VELOCITY
    }
}
