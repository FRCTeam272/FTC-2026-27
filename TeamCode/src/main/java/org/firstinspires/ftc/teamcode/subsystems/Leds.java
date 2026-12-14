package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.RobotConstants;

public class Leds {
    RevBlinkinLedDriver blinkin;
    private final Context context;
    Alliance alliance;
    private Mode mode = Mode.OFF;

    public Leds(Context context) {
        this.context = context;
        blinkin = context.hardwareMap.get(RevBlinkinLedDriver.class, "blinkin");

    }

    public void setAllianceColors() {
        mode = Mode.TEAM_COLORS;
        if (RobotConstants.currentAlliance == Alliance.RED) {
            blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BREATH_RED);
        } else {
            blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BREATH_BLUE);
        }
    }

    public Command allianceToggle() {
        return instant(() -> alliance = (alliance == Alliance.RED) ? Alliance.BLUE : Alliance.RED);
    }

    public Command setMode(Mode mode) {
        return instant(() -> this.mode = mode).requiring(blinkin);
    }

    public Mode getMode() {
        return mode;
    }

    public Command teamColors() {
        return instant(() -> mode = Mode.TEAM_COLORS).requiring(blinkin);
    }

    public Command hiveDetected() {
        return instant(() -> mode = Mode.HIVE_DETECTED).requiring(blinkin);
    }

    public Command endgame() {
        return instant(() -> mode = Mode.ENDGAME).requiring(blinkin);
    }
    public Command notShootableZone() {
        return instant(() -> mode = Mode.NOT_SHOOTABLE_ZONE).requiring(blinkin);
    }


    public Command shotFired() {
        return instant(() -> mode = Mode.SHOT_FIRED).requiring(blinkin);
    }


    public Command signalEndgame() {
        return endgame().then(waitMs(3000)).then(teamColors()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public Command signalHiveDetected() {
        return hiveDetected().then(waitMs(1000)).then(teamColors()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public Command signalNotShootableZone() {
        return notShootableZone().then(waitMs(500)).then(teamColors()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

    public Command signalShotFired() {
        return shotFired().then(waitMs(125)).then(teamColors()).setConflictBehavior(ConflictBehavior.OVERRIDE);
    }

     public Command periodic(Intake.Mode intakeMode) {
            return infinite(() -> {
                switch (mode) {
                    case OFF:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BLACK);
                        break;
                    case TEAM_COLORS:
                        if (RobotConstants.currentAlliance == Alliance.RED) {
                            blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BREATH_RED);
                        } else {
                            blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BREATH_BLUE);
                        }
                        break;
                    case INTAKING:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BEATS_PER_MINUTE_FOREST_PALETTE);
                        break;
                    case REVERSING:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.BEATS_PER_MINUTE_OCEAN_PALETTE);
                        break;
                    case LAUNCHING:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.RAINBOW_RAINBOW_PALETTE);
                        break;
                    case HIVE_DETECTED:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.CP1_2_TWINKLES);
                        break;
                    case ENDGAME:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.STROBE_GOLD);
                        break;
                    case NOT_SHOOTABLE_ZONE:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.STROBE_RED);
                        break;
                    case READY_TO_LAUNCH:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.CP1_2_TWINKLES);
                        break;
                    case SHOT_FIRED:
                        blinkin.setPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);
                        break;
                }

                if (mode != Mode.ENDGAME && mode != Mode.NOT_SHOOTABLE_ZONE && mode != Mode.HIVE_DETECTED && mode!=Mode.SHOT_FIRED) {

                    if (intakeMode == Intake.Mode.LAUNCH_TRANSFER_ONLY || intakeMode == Intake.Mode.LAUNCH_FULLINTAKE) {
                        setMode(Mode.LAUNCHING);
                    } else if (RobotConstants.readyToLaunch) {
                        setMode(Mode.READY_TO_LAUNCH);
                    } else if (intakeMode == Intake.Mode.INTAKE) {
                        setMode(Mode.INTAKING);
                    } else if (intakeMode == Intake.Mode.REVERSE) {
                        setMode(Mode.REVERSING);
                    } else setMode(Mode.TEAM_COLORS);
                }

            context.telemetry.addData("Leds/mode", mode);
        });
    }

    public enum Mode {
        OFF, TEAM_COLORS, INTAKING, REVERSING, LAUNCHING, SHOT_FIRED, HIVE_DETECTED, ENDGAME, NOT_SHOOTABLE_ZONE, READY_TO_LAUNCH
    }
}