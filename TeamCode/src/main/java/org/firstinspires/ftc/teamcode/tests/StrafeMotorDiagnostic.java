package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Utility
public class StrafeMotorDiagnostic extends LinearOpMode {

    // Threshold: flag any motor running more than 8% slower than the fastest motor
    private static final double LAG_THRESHOLD_PERCENT = 8.0;

    @Override
    public void runOpMode() {
        // 1. Update these names to match your Robot Controller hardware configuration
        DcMotorEx frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx backRight  = hardwareMap.get(DcMotorEx.class, "backRight");

        // 2. Match the exact motor directions from your Pedro Pathing DrivetrainConfig
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Run open-loop (RUN_WITHOUT_ENCODER still reads encoder ticks/velocity)
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("1. Prop robot up so wheels spin freely in the air.");
        telemetry.addLine("2. Press PLAY to run a 3-second left strafe test.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Command pure left strafe at 80% power
        double testPower = 0.8;
        frontLeft.setPower(-testPower);
        backLeft.setPower(testPower);
        frontRight.setPower(testPower);
        backRight.setPower(-testPower);

        ElapsedTime timer = new ElapsedTime();

        // Let motors spin up for 1 second before sampling
        while (opModeIsActive() && timer.seconds() < 1.0) {
            telemetry.addLine("Spinning up motors...");
            telemetry.update();
        }

        // Sample average velocities over the next 2 seconds
        double sumFL = 0, sumFR = 0, sumBL = 0, sumBR = 0;
        int samples = 0;

        while (opModeIsActive() && timer.seconds() < 3.0) {
            double vFL = Math.abs(frontLeft.getVelocity());
            double vFR = Math.abs(frontRight.getVelocity());
            double vBL = Math.abs(backLeft.getVelocity());
            double vBR = Math.abs(backRight.getVelocity());

            sumFL += vFL;
            sumFR += vFR;
            sumBL += vBL;
            sumBR += vBR;
            samples++;

            telemetry.addLine("Sampling velocities (ticks/sec)...");
            telemetry.addData("Front Left ", "%.1f", vFL);
            telemetry.addData("Front Right", "%.1f", vFR);
            telemetry.addData("Back Left  ", "%.1f", vBL);
            telemetry.addData("Back Right ", "%.1f", vBR);
            telemetry.update();
        }

        // Stop all motors
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        if (samples == 0) return;

        // Calculate averages
        double avgFL = sumFL / samples;
        double avgFR = sumFR / samples;
        double avgBL = sumBL / samples;
        double avgBR = sumBR / samples;

        double maxVel = Math.max(Math.max(avgFL, avgFR), Math.max(avgBL, avgBR));

        // Display final results and diagnosis until STOP is pressed
        while (opModeIsActive()) {
            telemetry.addLine("=== AVERAGE VELOCITY (ticks/sec) ===");
            telemetry.addData("Front Left ", "%.1f (%.1f%% behind max)", avgFL, pctDiff(avgFL, maxVel));
            telemetry.addData("Front Right", "%.1f (%.1f%% behind max)", avgFR, pctDiff(avgFR, maxVel));
            telemetry.addData("Back Left  ", "%.1f (%.1f%% behind max)", avgBL, pctDiff(avgBL, maxVel));
            telemetry.addData("Back Right ", "%.1f (%.1f%% behind max)", avgBR, pctDiff(avgBR, maxVel));
            telemetry.addLine("");
            telemetry.addLine("=== DIAGNOSIS ===");

            boolean issueFound = false;
            if (pctDiff(avgFL, maxVel) > LAG_THRESHOLD_PERCENT) {
                telemetry.addLine("FLAG: Front Left is significantly slower!");
                issueFound = true;
            }
            if (pctDiff(avgFR, maxVel) > LAG_THRESHOLD_PERCENT) {
                telemetry.addLine("FLAG: Front Right is significantly slower!");
                issueFound = true;
            }
            if (pctDiff(avgBL, maxVel) > LAG_THRESHOLD_PERCENT) {
                telemetry.addLine("FLAG: Back Left is significantly slower!");
                issueFound = true;
            }
            if (pctDiff(avgBR, maxVel) > LAG_THRESHOLD_PERCENT) {
                telemetry.addLine("FLAG: Back Right is significantly slower!");
                issueFound = true;
            }

            if (!issueFound) {
                telemetry.addLine("ALL MOTORS HEALTHY (within " + LAG_THRESHOLD_PERCENT + "%).");
                telemetry.addLine("Curving is likely due to center-of-gravity imbalance,");
                telemetry.addLine("roller friction, or localizer pod offset—not a bad motor.");
            }

            telemetry.update();
        }
    }

    private double pctDiff(double val, double max) {
        if (max == 0) return 0;
        return ((max - val) / max) * 100.0;
    }
}
