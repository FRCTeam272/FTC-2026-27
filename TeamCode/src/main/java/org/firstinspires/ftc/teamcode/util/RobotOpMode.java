package org.firstinspires.ftc.teamcode.util;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.FlowerWedge;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
//import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

import java.util.List;

public abstract class RobotOpMode extends OpMode {

    protected Drivetrain drivetrain;
    //protected Turret turret;
    protected Flywheel flywheel;
    protected Intake intake;
    protected FlowerWedge flowerWedge;
    protected BallSensor ballSensor;
    protected Leds leds;
    protected Vision vision;
    protected Context context;

    private List<LynxModule> hubs;
    private final ElapsedTime loopTimer = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);

    @Override
    public void init() {
        Scheduler.reset();
        context = new Context(this);

        drivetrain = new Drivetrain(context);
        drivetrain.recalibratePinpoint(); //recalibrates pinpoint, but only if isAuto=true
        // run this while robot is perfectly still, before other motors or servos are initialized

        //turret = new Turret(context);
        flywheel = new Flywheel(context);
        intake = new Intake(context);
        flowerWedge = new FlowerWedge(context);
        ballSensor = new BallSensor(context);
        leds = new Leds(context);
        vision = new Vision(context);

        schedule(
                drivetrain.periodic(),
                //turret.periodic(),
                flywheel.periodic(),
                intake.periodic(),
                flowerWedge.periodic(),
                ballSensor.periodic(intake.getMode()),
                leds.periodic(intake.getMode()),
                vision.periodic()
        );

        hubs = hardwareMap.getAll(LynxModule.class);

        hubs.forEach(hub -> hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL));
    }

    @Override
    public void init_loop() {
        context.telemetry.addData("Robot/loop time", loopTimer.milliseconds());
        loopTimer.reset();
        context.telemetry.addData("Robot/alliance", RobotConstants.currentAlliance);

        telemetry.addData("Press X", "for BLUE Alliance");
        telemetry.addData("Press B", "for RED Alliance");
        if (gamepad1.x || gamepad2.x) { RobotConstants.currentAlliance = Alliance.BLUE; }
        if (gamepad1.b || gamepad2.b) { RobotConstants.currentAlliance = Alliance.RED; }

        leds.setAllianceColors();

        drivetrain.getPinpointStatus(); //prints pinpoint status

        Scheduler.execute();
        context.telemetry.update();
    }

    protected final void wrapLoop(Runnable runnable) {
        context.telemetry.addData("Robot/loop time", loopTimer.milliseconds());
        loopTimer.reset();
        hubs.forEach(LynxModule::clearBulkCache);
        drivetrain.update(); //updates follower
        context.telemetry.addData("Robot/alliance", RobotConstants.currentAlliance);

        runnable.run(); // does everything in wraploop - all the controller commands

        Scheduler.execute();
        context.telemetry.update();
    }

    @Override
    public void stop() {
        RobotConstants.currentPose = drivetrain.follower.pose(); //saves current position in file
    }
}
