package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.RobotConstants;

import java.util.concurrent.atomic.AtomicInteger;

public final class Intake {
    public static boolean logCurrent = false;
    public static double inwardPower = 0.75;
    public static double offPower = 0;
    public static double reversePower = -0.75;
    public static double shortReverseTimeMs = 2000; // was 150

    public static double blockPosition = 0.45;
    public static double unblockPosition = 0.7;


    // ================== MOTORS ================== \\
    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;

    // ================== SERVOS ================== \\
    private final Servo blocker;
    private final Context context;
    private Mode mode = Mode.OFF;

    // Possession and Color Variables for each auto intake round. Starts true for preload. Resets and reads during intake!

    public Intake(Context context) {
        this.context = context;

        // ================== MOTORS ================== \\
        intakeMotor = context.motor("intake");
        transferMotor = context.motor("transfer");

        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ================== SERVOS ================== \\
        blocker = context.hardwareMap.get(Servo.class, "blocker");

    }

    public Mode getMode() {
        return mode;
    }

    public Command launchTransferOnly() {
        return instant(() -> mode = Mode.LAUNCH_TRANSFER_ONLY).requiring(intakeMotor, transferMotor, blocker);
    }

    public Command launchFullIntake() {
        return instant(() -> mode = Mode.LAUNCH_FULLINTAKE).requiring(intakeMotor, transferMotor, blocker);
    }

    public Command intake() {
        return instant(() -> mode = Mode.INTAKE).requiring(intakeMotor, transferMotor, blocker);
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(intakeMotor, transferMotor, blocker);
    }

    public Command reverse() {
        return instant(() -> mode = Mode.REVERSE).requiring(intakeMotor, transferMotor, blocker);
    }

    public Command shortReverse() {
        return reverse().then(waitMs(shortReverseTimeMs)).then(intake()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public Command launch4ByTime() {
        return launchTransferOnly().then(waitMs(2000)).then(off()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public Command launch1ByTime() {
        return launchTransferOnly().then(waitMs(500)).then(off()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    // Best Launch Method, can set custom number of balls to launch, or wait until custom time runs out
    // Uncomment once ball sensor is reliable

//    public Command launchBalls(int count, double timeMs) {
//        CommandBuilder shootSequence;
//        if (count <= 0) {
//            shootSequence = sequential(
//                    launch(),
//                    waitMs(timeMs),
//                    off()
//            );
//        } else {
//            AtomicInteger targetCount = new AtomicInteger(0);
//            shootSequence = sequential(
//                    instant(() -> targetCount.set(Math.max(0, RobotConstants.ballCount() - count))),
//                    launch(),
//                    race(
//                            waitUntil(() -> RobotConstants.ballCount() <= targetCount.get()),
//                            waitMs(timeMs)
//                    ),
//                    off()
//            );
//        }
//
//        return shootSequence.setConflictBehavior(ConflictBehavior.OVERRIDE);
//    }

    // Time based ball launcher for use until ball sensor is working
    public Command launchBalls(int count, double timeMs) {
        CommandBuilder shootSequence;

            shootSequence = sequential(
                    launchTransferOnly(),
                    waitMs(timeMs),
                    off()
            );

        return shootSequence.setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    // Use after Ball Sensor is working

//    public Command intakeBalls(int count, double timeMs) {
//        CommandBuilder intakeSequence;
//        if (count <= 0) {
//            intakeSequence = sequential(
//                    intake(),
//                    waitMs(timeMs),
//                    off()
//            );
//        } else {
//            intakeSequence = sequential(
//                    intake(),
//                    race(
//                            waitUntil(() -> RobotConstants.ballCount() >= count),
//                            waitMs(timeMs)
//                    ),
//                    off()
//            );
//        }
//
//        return intakeSequence.setConflictBehavior(ConflictBehavior.OVERRIDE);
//    }

    // Use before BallSensor is reliable
    public Command intakeBalls(int count, double timeMs) {
        CommandBuilder intakeSequence;
                    intakeSequence = sequential(
                    intake(),
                    waitMs(timeMs),
                    off()
            );

        return intakeSequence.setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public void teleopIntakeBallCheck() {
        if (mode == Mode.INTAKE && RobotConstants.ballCount() >= 4) off();
    }

    public Command toggleLaunch() { // if mode is not Launch, run launch. Else, run off. For Feed and Launch OpMode
        return conditional(() -> mode != Mode.LAUNCH_FULLINTAKE, launchFullIntake(), off());
    }

    public Command toggleIntake() { // if mode is not Intake, run intake. Else, run off.
        return conditional(() -> mode != Mode.INTAKE, intake(), off());
    }

    public Command toggleReverse() { // if mode is not Reverse, run reverse. Else, run off.
        return conditional(() -> mode != Mode.REVERSE, reverse(), off());
    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case LAUNCH_TRANSFER_ONLY:
                    blocker.setPosition(unblockPosition);
                    transferMotor.setPower(inwardPower);
                    intakeMotor.setPower(offPower);
                    break;
                case LAUNCH_FULLINTAKE:
                    blocker.setPosition(unblockPosition);
                    transferMotor.setPower(inwardPower);
                    intakeMotor.setPower(inwardPower);
                    break;
                case OFF:
                    blocker.setPosition(blockPosition);
                    intakeMotor.setPower(offPower);
                    transferMotor.setPower(offPower);
                    break;
                case REVERSE:
                    blocker.setPosition(blockPosition);
                    intakeMotor.setPower(reversePower);
                    transferMotor.setPower(reversePower);
                    break;
                case INTAKE:
                    blocker.setPosition(blockPosition);
                    intakeMotor.setPower(inwardPower);
                    transferMotor.setPower(inwardPower);
                    break;
            }

            if (logCurrent)
                context.telemetry.addData("Intake/current", getCurrent());
            context.telemetry.addData("Intake/velocity", intakeMotor.getVelocity());
        });
    }

    public double getCurrent() {
        return intakeMotor.getCurrent(CurrentUnit.AMPS);
    }

    public enum Mode {
        LAUNCH_TRANSFER_ONLY,
        LAUNCH_FULLINTAKE,
        INTAKE,
        OFF,
        REVERSE
    }
}
