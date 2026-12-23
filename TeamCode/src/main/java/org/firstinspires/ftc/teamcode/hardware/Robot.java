package org.firstinspires.ftc.teamcode.hardware;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants.*;
import org.firstinspires.ftc.teamcode.hardware.pedro.Constants;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Intake;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Leds;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lib.interfaces.Updateable;
import org.firstinspires.ftc.teamcode.lib.telemetry.IndicatorLight;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;

import java.util.function.Supplier;

@Configurable
public class Robot implements Updateable {
    public final Follower follower;
    public final RobotTelemetry telemetry;
    private Gamepad driver;
    private Gamepad operator;

    /// SUBSYSTEMS
    private final Intake intake;
    private final Ramp ramp;
    private final Leds leds;
    private final Shooter shooter;
    private final Turret turret;

    private Alliance alliance = Alliance.RED;
    private Cell closestCell = null;

    private boolean shooting = false;
    private static double targetRpm = 1300;
    private double distToTargetCell = 0;

    /// BATTERY
    private final VoltageSensor voltageSensor;
    public static double lowVoltageThreshold = 11.5;

    /// CONSTRUCTORS
    public Robot(@NonNull HardwareMap hardwareMap, Telemetry t){
        this(hardwareMap, t, OpModeStorage.autoEndPose);
    }

    public Robot(@NonNull HardwareMap hardwareMap, Telemetry t, Pose startingPose) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        telemetry = new RobotTelemetry(t);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        if(startingPose != null){
            follower.setPose(startingPose);
            alliance = determineAllianceFromPose(startingPose);
        }

        intake = new Intake(hardwareMap);
        ramp = new Ramp(hardwareMap);
        leds = new Leds(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        setupTelemetry();
    }

    public void setGamepads(Gamepad driver, Gamepad operator) {
        this.driver = driver;
        this.operator = operator;
    }

    /// MOVEMENT
    public void driveFieldCentric(double forward, double strafe, double rotate){
        if(follower == null) return;
        DrivePowers powers = ManualDrive.fieldCentric(
                forward, strafe, rotate,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);
    }

    public void driveRobotCentric(double forward, double strafe, double rotate){
        if(follower == null) return;
        ManualDrive.driveOrHold(follower, forward, strafe, rotate);
    }

    public void driveManual(double forward, double strafe, double rotate){
        if(follower == null) return;
        follower.manual(forward, strafe, rotate);
    }

//    public void faceTarget() {
//        if (follower == null) return;
//        Pose current = follower.pose();
//        follower.hold(new Pose(current.x(), current.y(), calculateTargetHeading()));
//    }

    /// SHOOTING
    public void toggleShootWithoutTracking(){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithoutTracking().schedule();
        }
    }

    public void toggleShootWithoutTracking(double ms){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithoutTracking(ms).schedule();
        }
    }

    public void toggleShoot(){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithTracking().schedule();
        }
    }

    public void toggleShoot(Pose trackPose){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithTracking(trackPose).schedule();
        }
    }

    /// INTAKE
    public void toggleIntake(){
        intake.toggleIntaking().schedule();
    }

    public void toggleReversing(){
        intake.toggleOuttake().schedule();
    }

    public void toggleRamp(){
        ramp.toggleRamp().schedule();
    }

    /// TURRET TRACKING
    public void trackFieldPose(Supplier<Pose> target){
        turret.trackFieldPose(target, follower::pose, follower::velocity).schedule();
    }

    public void trackCell(){
        turret.trackFieldPose(() -> getClosestCell().pose, follower::pose, follower::velocity).schedule();;
    }

    /// COMMANDS
    private Command shootSequenceWithoutTracking(){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                sequential(
                        shooter.waitUntilReady(),
                        intake.feed()
                )
        ).until(() -> !shooting);
    }

    public Command shootSequenceWithoutTracking(double ms) {
        return sequential(
                instant(() -> shooting = true),
                race(shootSequenceWithoutTracking(), waitMs(ms)),
                instant(() -> shooting = false)
        );
    }

    private Command shootSequenceWithTracking(){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                turret.trackFieldPose(() -> getClosestCell().pose, follower::pose, follower::velocity),
                sequential(
                        shooter.waitUntilReady(),
                        turret.waitUntilReady(),
                        intake.feed()
                )

        ).until(() -> !shooting);
    }

    private Command shootSequenceWithTracking(Pose trackPose){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                turret.trackFieldPose(() -> trackPose, follower::pose, follower::velocity),
                sequential(
                        shooter.waitUntilReady(),
                        turret.waitUntilReady(),
                        intake.feed()
                )

        ).until(() -> !shooting);
    }

    /// HELPERS
    private Cell getClosestCell(){
        Pose currentPose = follower.pose();

        double distToLeft = currentPose.distance(Cell.LEFT.pose);
        double distToRight = currentPose.distance(Cell.RIGHT.pose);

        distToTargetCell = Math.min(distToLeft, distToRight);

        closestCell = (distToLeft < distToRight) ? Cell.LEFT : Cell.RIGHT;
        return closestCell;
    }

    private double calculateTargetRpm(){
        Pose target = getClosestCell().pose;
        double distance = follower.pose().distance(target);

        return getRpmForDistance(distance);
    }

    private double getRpmForDistance(double distance){
        // Placeholder
        return targetRpm;
    }

    private Alliance determineAllianceFromPose(@NonNull Pose startingPose){
        return (startingPose.x() >= 0 && startingPose.x() <= 72)
                ? Alliance.RED
                : Alliance.BLUE;
    }

    private double calculateTargetHeading() {
        Cell targetCell = getClosestCell();
        Pose current = follower.pose();
        return Math.atan2(
                targetCell.pose.y() - current.y(),
                targetCell.pose.x() - current.x()
        );
    }

    @Override
    public void update() {
        if(follower != null) follower.update();
        intake.update();
        shooter.update();
        turret.update();

        getClosestCell();
        updateLeds();
        updateRumble();

        telemetry.update();
    }

    /// TELEMETRY
    private void setupTelemetry(){
        telemetry.add("Robot", "X", () -> follower.pose().x());
        telemetry.add("Robot", "Y", () -> follower.pose().y());
        telemetry.add("Robot", "Heading", () -> Math.toDegrees(follower.pose().heading()));
        telemetry.add("Robot", "Follower Mode", follower::mode);
        telemetry.addSeparator("Robot");
        telemetry.add("Robot", "Turret angle", turret::getCurrentAngle);
        telemetry.add("Robot", "Is at target angle", () -> turret.isAtTargetAngle(2.0));
        telemetry.addSeparator("Robot");
        telemetry.add("Robot", "Shooter velocity", shooter::getCurrentVelocity);
        telemetry.add("Robot", "Is at target velocity", () -> shooter.isAtTargetVelocity(50));
        telemetry.addSeparator("Robot");
        telemetry.add("Robot", "Closest cell", () -> closestCell);
        telemetry.add("Robot", "Dist to target cell", () -> distToTargetCell);

        intake.setupTelemetry(telemetry);
        ramp.setupTelemetry(telemetry);
        shooter.setupTelemetry(telemetry);
        turret.setupTelemetry(telemetry);

        telemetry.addAlert("LOW BATTERY", 1.0,
                () -> voltageSensor.getVoltage() < lowVoltageThreshold);
    }

    public void nextTelemetryPage(){
        telemetry.nextPage();
    }

    public void previousTelemetryPage(){
        telemetry.previousPage();
    }

    private void updateLeds(){
        if(!shooting){
            leds.shootLed.off();
        } else if(shooter.isAtTargetVelocity() && turret.isAtTargetAngle()){
            leds.shootLed.setColor(IndicatorLight.Color.GREEN);
        } else {
            leds.shootLed.setColor(IndicatorLight.Color.YELLOW);
        }

        if(intake.isStorageFull()){
            leds.intakeLed.setColor(IndicatorLight.Color.BLUE);
        } else {
            leds.intakeLed.off();
        }

        leds.update();
    }

    private boolean wasReady = false;
    private boolean wasFull = false;
    private void updateRumble(){
        if(driver == null && operator == null) return;

        boolean ready = shooter.isAtTargetVelocity() && turret.isAtTargetAngle() && shooting;
        boolean full = intake.isStorageFull();

        if(ready && !wasReady) driver.rumbleBlips(2);
        if(full && !wasFull) driver.rumbleBlips(1);

        wasReady = ready;
        wasFull = full;
    }

    /// GETTERS AND SETTERS
    public void setAlliance(Alliance alliance){
        this.alliance = alliance;
    }
    public Alliance getAlliance() {
        return alliance;
    }

}
