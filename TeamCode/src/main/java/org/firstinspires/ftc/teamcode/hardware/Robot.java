package org.firstinspires.ftc.teamcode.hardware;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Constants.*;
import org.firstinspires.ftc.teamcode.hardware.pedro.Constants;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Intake;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lib.interfaces.Updateable;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

@Configurable
public class Robot implements Updateable {
    public final Follower follower;

    /// SUBSYSTEMS
    public final Intake intake;
    private final Shooter shooter;
    private final Turret turret;

    public Alliance alliance = Alliance.RED;
    public Cell closestCell  = null;

    private boolean shooting = false;
    public static double targetRpm = 1600;
    public Robot(@NonNull HardwareMap hardwareMap){
        this(hardwareMap, OpModeStorage.autoEndPose);
    }

    public Robot(@NonNull HardwareMap hardwareMap, Pose startingPose) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);

        if(startingPose != null){
            follower.setPose(startingPose);
            alliance = determineAllianceFromPose(startingPose);
        }

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
    }

    /// MOVEMENT
    public void driveFieldCentric(double forward, double strafe, double rotate){
        if(follower == null) return;
        double offset = (alliance == Alliance.RED) ? Math.PI : 0; // pick whichever side is flipped
        DrivePowers powers = ManualDrive.fieldCentric(
                forward, strafe, rotate,
                follower.pose().heading() + offset
        );
        ManualDrive.driveOrHold(follower, powers);
    }

    public void driveRobotCentric(double forward, double strafe, double rotate){
        if(follower == null) return;
        DrivePowers powers = new DrivePowers(forward, strafe, rotate);
        ManualDrive.driveOrHold(follower, powers);
    }

    public void faceTarget() {
        if (follower == null) return;
        Pose current = follower.pose();
        follower.hold(new Pose(current.x(), current.y(), calculateTargetHeading()));
    }

    /// SHOOTING
    public void toggleShootWithoutTracking(){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithoutTracking().schedule();
        }
    }

    public void toggleShoot(){
        shooting = !shooting;
        if(shooting){
            shootSequenceWithTracking().schedule();
        }
    }

    public void toggleGoofyShoot(){
        shooting = !shooting;
        if(shooting){
            goofyShootSequnce().schedule();
        }
        else{

            shooter.halt();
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

    public void toggleFeed(){
        intake.toggleFeed().schedule();
    }

    public void toggleReversing(){
        intake.toggleOuttake().schedule();
    }

    /// TURRET TRACKING
    public void rotateTurret(double angle){
        turret.goToAngle(angle).schedule();
    }

    public void rotateTurret(Supplier<Double> angleSupplier){
        turret.goToAngle(angleSupplier).schedule();
    }

    public void trackFieldPose(Supplier<Pose> target){
        turret.trackFieldPose(target, follower::pose).schedule();
    }

    public void spinShooter(Supplier<Double> targetVelocitySupplier){
        shooter.spin(targetVelocitySupplier).schedule();
    }

    /// COMMANDS
    public Command goofyShootSequnce(){
        return parallel(
                intake.toggleBlocker(),
                shooter.spin(this::calculateTargetRpm)
        )
                .setEnd(interrupted -> intake.toggleBlocker())
                .until(() -> !shooting);
    }
    public Command shootSequenceWithoutTracking(){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                sequential(
                        shooter.waitUntilReady(),
                        intake.feed()
                )
        ).until(() -> !shooting);
    }

    public Command autoShoot(double ms) {
        return sequential(
                instant(() -> shooting = true),
                race(shootSequenceWithoutTracking(), waitMs(ms)),
                instant(() -> shooting = false)
        );
    }

    public Command shootSequenceWithTracking(){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                turret.trackFieldPose(() -> getClosestCell().pose, follower::pose),
                sequential(
                        shooter.waitUntilReady(),
                        turret.waitUntilReady(),
                        intake.feed()
                )

        ).until(() -> !shooting);
    }

    public Command shootSequenceWithTracking(Pose trackPose){
        return parallel(
                shooter.spin(this::calculateTargetRpm),
                turret.trackFieldPose(() -> trackPose, follower::pose),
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

        Cell audienceCell = (alliance == Alliance.RED)
                ? Cell.RED_AUDIENCE
                : Cell.BLUE_AUDIENCE;

        Cell scoringCell = (alliance == Alliance.RED)
                ? Cell.RED_SCORING
                : Cell.BLUE_SCORING;

        double distToAudience = currentPose.distance(audienceCell.pose);
        double distToScoring = currentPose.distance(scoringCell.pose);

        return (distToAudience < distToScoring) ? audienceCell : scoringCell;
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
        if(follower!= null) turret.update(Math.toDegrees(follower.velocity().omega));
        closestCell = getClosestCell();
    }

    public void debug(Telemetry t){
        t.addData("X:", follower.pose().x());
        t.addData("Y:", follower.pose().y());
        t.addData("Heading:", Math.toDegrees(follower.pose().heading()));
        t.addLine("--------------------------------------------------");
        t.addData("Turret Angle:", turret.getCurrentAngle());
        t.addData("Is at traget angle", turret.isAtTargetAngle(5.0));
        t.addLine("--------------------------------------------------");
        t.addData("Shooter velocity", shooter.getCurrentVelocity());
        t.addData("Is at target velocity", shooter.isAtTargetVelocity(50));
        t.addLine("--------------------------------------------------");
        t.addData("Alliance:", alliance);
        t.addData("Closest Cell:", closestCell);
        t.addData("Distance to cell", follower.pose().distance(closestCell.pose));
        shooter.debug(t);
    }

    public void setAlliance(Alliance alliance){
        this.alliance = alliance;
    }
    public Alliance getAlliance() {
        return alliance;
    }
}
