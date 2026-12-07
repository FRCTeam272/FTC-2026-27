package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Utility
public class PinpointAutoOffsetTuner extends LinearOpMode {

    // Update these names to match your Robot Controller configuration
    private static final String PINPOINT_NAME = "pinpoint";
    private static final String FL_NAME = "frontLeft";
    private static final String FR_NAME = "frontRight";
    private static final String BL_NAME = "backLeft";
    private static final String BR_NAME = "backRight";

    // Set encoder directions so forward = +X and strafe left = +Y
    private static final GoBildaPinpointDriver.EncoderDirection X_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection Y_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // Spin settings
    private static final double TURN_POWER = 0.25;
    private static final double TARGET_ROTATIONS = 3.0; // 3 full spins (1080 deg) averages out wheel slip

    @Override
    public void runOpMode() throws InterruptedException {
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        DcMotor fl = hardwareMap.get(DcMotor.class, FL_NAME);
        DcMotor fr = hardwareMap.get(DcMotor.class, FR_NAME);
        DcMotor bl = hardwareMap.get(DcMotor.class, BL_NAME);
        DcMotor br = hardwareMap.get(DcMotor.class, BR_NAME);

        // Adjust motor reversals to match your drivetrain
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        // Configure Pinpoint for goBILDA Swingarm Pods (48mm wheel, 2000 CPR -> 13.26291192 ticks/mm)
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pinpoint.setEncoderDirections(X_DIRECTION, Y_DIRECTION);
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);

        telemetry.addLine("Keep robot completely still while IMU calibrates...");
        telemetry.update();

        pinpoint.resetPosAndIMU();
        sleep(500);

        telemetry.addLine("Ready! Press PLAY to spin 3 times counterclockwise.");
        telemetry.addLine("Ensure encoder directions (+X forward, +Y left) are already verified.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        // Read starting unwrapped heading and raw encoder positions
        pinpoint.update();
        double startHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
        double targetDeltaRad = TARGET_ROTATIONS * 2.0 * Math.PI;

        double cumulativeHeadingRad = 0.0;
        double lastHeadingRad = startHeadingRad;

        // Spin counterclockwise (+heading) slowly to prevent pod lifting or slipping
        setTurnPower(fl, fr, bl, br, TURN_POWER);

        while (opModeIsActive() && Math.abs(cumulativeHeadingRad) < targetDeltaRad) {
            pinpoint.update();

            double currentHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
            double stepDelta = normalizeAngle(currentHeadingRad - lastHeadingRad);
            cumulativeHeadingRad += stepDelta;
            lastHeadingRad = currentHeadingRad;

            double currentXmm = pinpoint.getPosX(DistanceUnit.MM);
            double currentYmm = pinpoint.getPosY(DistanceUnit.MM);

            telemetry.addData("Progress", "%.1f / %.1f rotations",
                    cumulativeHeadingRad / (2.0 * Math.PI), TARGET_ROTATIONS);
            telemetry.addData("Live Est. X Offset (mm)", "%.2f", -currentXmm / cumulativeHeadingRad);
            telemetry.addData("Live Est. Y Offset (mm)", "%.2f", currentYmm / cumulativeHeadingRad);
            telemetry.update();
        }

        // Stop motors and let chassis settle for 500ms
        setTurnPower(fl, fr, bl, br, 0.0);
        sleep(500);

        // Final reading after settling
        pinpoint.update();
        double finalHeadingRad = pinpoint.getHeading(AngleUnit.RADIANS);
        cumulativeHeadingRad += normalizeAngle(finalHeadingRad - lastHeadingRad);

        // Because offsets were set to (0, 0), posX and posY equal raw arc travel in mm
        double arcXmm = pinpoint.getPosX(DistanceUnit.MM);
        double arcYmm = pinpoint.getPosY(DistanceUnit.MM);

        double xOffsetMm = -arcXmm / cumulativeHeadingRad;
        double yOffsetMm = arcYmm / cumulativeHeadingRad;

        double xOffsetIn = xOffsetMm / 25.4;
        double yOffsetIn = yOffsetMm / 25.4;

        // Display final results until user stops the OpMode
        while (opModeIsActive()) {
            telemetry.addLine("=== TUNING COMPLETE ===");
            telemetry.addData("Total Angle (deg)", "%.2f", Math.toDegrees(cumulativeHeadingRad));
            telemetry.addLine();
            telemetry.addData("xOffset (mm)", "%.3f", xOffsetMm);
            telemetry.addData("yOffset (mm)", "%.3f", yOffsetMm);
            telemetry.addLine();
            telemetry.addData("xOffset (inches)", "%.4f", xOffsetIn);
            telemetry.addData("yOffset (inches)", "%.4f", yOffsetIn);
            telemetry.addLine();
            telemetry.addLine("Copy into your robot initialization:");
            telemetry.addLine(String.format("pinpoint.setOffsets(%.3f, %.3f, DistanceUnit.MM);",
                    xOffsetMm, yOffsetMm));
            telemetry.update();
        }
    }

    private void setTurnPower(DcMotor fl, DcMotor fr, DcMotor bl, DcMotor br, double ccwPower) {
        fl.setPower(-ccwPower);
        bl.setPower(-ccwPower);
        fr.setPower(ccwPower);
        br.setPower(ccwPower);
    }

    private double normalizeAngle(double angleRad) {
        while (angleRad > Math.PI) angleRad -= 2.0 * Math.PI;
        while (angleRad < -Math.PI) angleRad += 2.0 * Math.PI;
        return angleRad;
    }
}
