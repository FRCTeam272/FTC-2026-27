package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.isAuto;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RumblePatterns;

public class BallSensor {
    private final Context context;
    private DigitalChannel intakeSensor;
    private DigitalChannel launcherSensor;

    private BallState intakeState = BallState.WAITING_FOR_BALL;
    private BallState launcherState = BallState.WAITING_FOR_BALL;

    public BallSensor(Context context) {
        this.context = context;

        // ================== SENSORS ================== \\
        intakeSensor = context.hardwareMap.get(DigitalChannel.class, "intakeSensor");
        launcherSensor = context.hardwareMap.get(DigitalChannel.class, "launcherSensor");

        intakeSensor.setMode(DigitalChannel.Mode.INPUT);
        launcherSensor.setMode(DigitalChannel.Mode.INPUT);
    }



    public Command periodic (Intake.Mode intakeMode) {
        return infinite(() -> {
            boolean intakePressed = !intakeSensor.getState();
            boolean launcherPressed = !launcherSensor.getState();

            switch (intakeState) {
                case WAITING_FOR_BALL:
                    if(intakePressed) {
                        intakeState = BallState.BALL_DETECTED;
                    }
                    break;
                case BALL_DETECTED:
                    if (intakeMode == Intake.Mode.REVERSE) {
                        RobotConstants.ballsLoaded--;
                    } else RobotConstants.ballsLoaded++;
                    if(!isAuto)
                        RumblePatterns.playIntakeSuccess(gamepad1);
                    intakeState = BallState.BALL_PASSING;
                    break;
                case BALL_PASSING:
                    if (!intakePressed) {
                        intakeState = BallState.WAITING_FOR_BALL;
                    }
                    break;
            }

            switch (launcherState) {
                case WAITING_FOR_BALL:
                    if(launcherPressed) {
                        launcherState = BallState.BALL_DETECTED;
                    }
                    break;
                case BALL_DETECTED:
                    RobotConstants.ballsLaunched++;
                    launcherState = BallState.BALL_PASSING;
                    break;
                case BALL_PASSING:
                    if (!launcherPressed) {
                        launcherState = BallState.WAITING_FOR_BALL;
                    }
                    break;
            }

            context.telemetry.addData("BallSensor/ Intake Pressed", intakePressed);
            context.telemetry.addData("BallSensor/ Launcher Pressed",launcherPressed);
            context.telemetry.addData("BallSensor/ Intake Count", RobotConstants.ballsLoaded);
            context.telemetry.addData("BallSensor/ Launch Count", RobotConstants.ballsLaunched);
            context.telemetry.addData("BallSensor/ Current Ball Count", RobotConstants.ballCount());
        });
    }


    private enum BallState {
        WAITING_FOR_BALL, // Sensor is unpressed, waiting for contact
        BALL_DETECTED,    // Ball just hit the sensor (trigger action here)
        BALL_PASSING      // Ball is currently rolling over the sensor

    }
}
