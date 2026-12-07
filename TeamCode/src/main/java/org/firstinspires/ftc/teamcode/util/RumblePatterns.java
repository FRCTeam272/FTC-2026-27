package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

public final class RumblePatterns {

    // Pre-built effects (constructed once to avoid object allocation inside loops)
    public static final Gamepad.RumbleEffect INTAKE_SUCCESS = new Gamepad.RumbleEffect.Builder()
            .addStep(0.0, 0.8, 120) // Crisp right-hand tap
            .build();

    public static final Gamepad.RumbleEffect TARGET_REACHED = new Gamepad.RumbleEffect.Builder()
            .addStep(0.7, 0.0, 300) // Medium low-frequency left buzz
            .build();

    public static final Gamepad.RumbleEffect MECHANISM_READY = new Gamepad.RumbleEffect.Builder()
            .addStep(0.0, 0.4, 100) // Light ramp-up tap
            .addStep(0.0, 0.0, 100) // Pause
            .addStep(1.0, 1.0, 200) // Full-intensity confirmation
            .build();

    public static final Gamepad.RumbleEffect JAM_WARNING = new Gamepad.RumbleEffect.Builder()
            .addStep(1.0, 1.0, 150) // Sharp buzz 1
            .addStep(0.0, 0.0, 100) // Short gap
            .addStep(1.0, 1.0, 150) // Sharp buzz 2
            .build();

    private RumblePatterns() {
        // Prevent instantiation
    }

    public static void playIntakeSuccess(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.runRumbleEffect(INTAKE_SUCCESS);
        }
    }

    public static void playTargetReached(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.runRumbleEffect(TARGET_REACHED);
        }
    }

    public static void playMechanismReady(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.runRumbleEffect(MECHANISM_READY);
        }
    }

    public static void playJamWarning(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.runRumbleEffect(JAM_WARNING);
        }
    }

    public static void playEndgameWarning(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.rumbleBlips(6);
        }
    }

    public static void stop(Gamepad gamepad) {
        if (gamepad != null) {
            gamepad.stopRumble();
        }
    }
}
