package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.Context;

public class FlowerWedge {
    public static double upPosition = 0.4;
    public static double downPosition = 0.6;

    private final Servo wedgeServo;
    private final Context context;
    private Mode mode = Mode.UP;

    public FlowerWedge(Context context) {
        this.context = context;
        wedgeServo = context.hardwareMap.get(Servo.class, "flowerWedge");
    }

    public void down() {
        mode = Mode.DOWN;
    }

    public void up() {
        mode = Mode.UP;
    }

    public void toggle() {
        mode = mode == Mode.UP ? Mode.DOWN : Mode.UP;
    }

    public Command periodic() {
        return infinite(() -> {
            switch (mode) {
                case UP:
                    wedgeServo.setPosition(upPosition);
                    break;
                case DOWN:
                    wedgeServo.setPosition(downPosition);
                    break;
            }

            context.telemetry.addData("FlowerWedge/mode", mode);
        });
    }

    enum Mode {
        UP,
        DOWN
    }
}
