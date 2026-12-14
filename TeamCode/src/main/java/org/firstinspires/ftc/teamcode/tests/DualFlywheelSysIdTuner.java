package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.ArrayList;
import java.util.List;

@Config
@Utility
public class DualFlywheelSysIdTuner extends OpMode {
    public static double START_POWER = 0.1;
    public static double END_POWER = 1.0;
    public static double POWER_STEP = 0.1;

    public static double SETTLE_TIME_SECONDS = 3.0;
    public static int SAMPLES_PER_STEP = 10;
    public static double SAMPLE_INTERVAL_SECONDS = 0.05;

    private final List<Double> velocities = new ArrayList<>();
    private final List<Double> powers = new ArrayList<>();

    private DcMotorEx motor1;
    private DcMotorEx motor2;

    private double currentPower;
    private long stepStartTime;
    private long lastSampleTime;

    private double velocitySum;
    private int sampleCount;

    private int stepSamples;
    private boolean settling;
    private boolean finished;

    private static double[] linearRegression(
            List<Double> xValues,
            List<Double> yValues
    ) {
        int n = xValues.size();

        double meanX = 0;
        double meanY = 0;

        for (int i = 0; i < n; i++) {
            meanX += xValues.get(i);
            meanY += yValues.get(i);
        }

        meanX /= n;
        meanY /= n;

        double numerator = 0;
        double denominator = 0;

        for (int i = 0; i < n; i++) {
            double dx = xValues.get(i) - meanX;
            double dy = yValues.get(i) - meanY;

            numerator += dx * dy;
            denominator += dx * dx;
        }

        if (denominator == 0) {
            return new double[]{
                    Double.NaN, Double.NaN, Double.NaN
            };
        }

        double kV = numerator / denominator;
        double kS = meanY - kV * meanX;

        double residualSum = 0;
        double totalSum = 0;

        for (int i = 0; i < n; i++) {
            double predicted = kS + kV * xValues.get(i);
            double residual = yValues.get(i) - predicted;

            residualSum += residual * residual;

            double deviation = yValues.get(i) - meanY;
            totalSum += deviation * deviation;
        }

        double rSquared = totalSum == 0
                ? Double.NaN
                : 1.0 - residualSum / totalSum;

        return new double[]{kS, kV, rSquared};
    }

    @Override
    public void init() {
        motor1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        motor2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Adjust direction if motors are mounted facing opposite directions on the linkage
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        currentPower = START_POWER;
        settling = true;
        finished = false;

        telemetry.addLine("Status Ready - Dual Flywheel Tuner");
        telemetry.addData("Start Power", START_POWER);
        telemetry.addData("End Power", END_POWER);
        telemetry.addData("Power Step", POWER_STEP);
        telemetry.addData("Settle Time (s)", SETTLE_TIME_SECONDS);
        telemetry.addData("Samples Per Step", SAMPLES_PER_STEP);
    }

    @Override
    public void start() {
        beginStep();
    }

    @Override
    public void loop() {
        if (finished) {
            motor1.setPower(0);
            motor2.setPower(0);
            return;
        }

        long now = System.nanoTime();

        motor1.setPower(currentPower);
        motor2.setPower(currentPower);

        double avgVelocity = (motor1.getVelocity() + motor2.getVelocity()) / 2.0;

        telemetry.addLine("Status Running");
        telemetry.addData("Power", currentPower);
        telemetry.addData("Motor 1 Velocity", motor1.getVelocity());
        telemetry.addData("Motor 2 Velocity", motor2.getVelocity());
        telemetry.addData("Average Velocity", avgVelocity);

        if (settling) {
            double elapsed = (now - stepStartTime) / 1e9;

            telemetry.addData("Status", "Settling");
            telemetry.addData("Elapsed (s)", elapsed);

            if (elapsed >= SETTLE_TIME_SECONDS) {
                settling = false;
                velocitySum = 0;
                sampleCount = 0;
                stepSamples = 0;
                lastSampleTime = now;
            }

            return;
        }

        double sampleInterval = SAMPLE_INTERVAL_SECONDS * 1e9;

        if (now - lastSampleTime >= sampleInterval) {
            lastSampleTime = now;

            velocitySum += avgVelocity;
            sampleCount++;
            stepSamples++;

            telemetry.addData("Sample Avg Velocity", avgVelocity);
            telemetry.addData("Sample Count", stepSamples);
        }

        if (stepSamples >= SAMPLES_PER_STEP) {
            recordStep();

            currentPower += POWER_STEP;

            if (currentPower > END_POWER + 1e-9) {
                finish();
            } else {
                beginStep();
            }
        }
    }

    private void beginStep() {
        settling = true;
        stepStartTime = System.nanoTime();
        velocitySum = 0;
        sampleCount = 0;
        stepSamples = 0;

        motor1.setPower(currentPower);
        motor2.setPower(currentPower);

        telemetry.addData("Status", "New Step");
        telemetry.addData("Step Power", currentPower);
    }

    private void recordStep() {
        if (sampleCount == 0) {
            return;
        }

        double avgVelocity = velocitySum / sampleCount;

        velocities.add(avgVelocity);
        powers.add(currentPower);

        telemetry.addData("Recorded Avg Velocity", avgVelocity);
        telemetry.addData("Recorded Power", currentPower);
        telemetry.addData("Data Points", velocities.size());

        double[] fit = linearRegression(velocities, powers);

        telemetry.addData("kS Estimate", fit[0]);
        telemetry.addData("kV Estimate", fit[1]);
        telemetry.addData("R^2", fit[2]);
    }

    private void finish() {
        finished = true;
        motor1.setPower(0);
        motor2.setPower(0);

        if (velocities.size() >= 2) {
            double[] fit = linearRegression(velocities, powers);

            telemetry.addData("Status", "Complete");
            telemetry.addData("Final kS", fit[0]);
            telemetry.addData("Final kV", fit[1]);
            telemetry.addData("Final R^2", fit[2]);
            telemetry.addData("Total Data Points", velocities.size());
        } else {
            telemetry.addData("Status", "Insufficient Data");
        }
    }

    @Override
    public void stop() {
        if (motor1 != null) {
            motor1.setPower(0);
        }
        if (motor2 != null) {
            motor2.setPower(0);
        }
    }
}
