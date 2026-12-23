package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.subsystems.Intake;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.hardware.subsystems.Turret;
import org.firstinspires.ftc.teamcode.lib.control.Controller;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;
import org.firstinspires.ftc.teamcode.lib.telemetry.Selector;

@Configurable
@TeleOp
public class SubsystemsTuning extends OpMode {
    enum Subsystem {
        INTAKE,
        SHOOTER,
        RAMP,
        TURRET,
        TURRET_POWER
    }

    Subsystem s = null;

    Controller controller;

    ///INTAKE
    Intake intake;

    /// SHOOTER
    Shooter shooter;
    public static double target = 2000;

    /// RAMP
    Ramp ramp;

    /// TURRET
    Turret turret;
    public static double targetAngle = 0;


    /// TELEMETRY
    RobotTelemetry t;
    Selector<Subsystem> subsystem;

    @Override
    public void init() {
        t = new RobotTelemetry(telemetry);
        subsystem = t.addSelector("Subsystem", Subsystem.values());
        controller = new Controller(gamepad1);
        Scheduler.reset();

        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        ramp = new Ramp(hardwareMap);
        turret = new Turret(hardwareMap);
    }

    @Override
    public void init_loop() {
        t.updateInit(gamepad1);
    }

    @Override
    public void start() {
        s = subsystem.get();
        switch (s){
            case INTAKE:
                intake.setupTelemetry(t);
                break;
            case SHOOTER:
                shooter.setupTelemetry(t);
                break;
            case RAMP:
                ramp.setupTelemetry(t);
            case TURRET:
            case TURRET_POWER:
                turret.setupTelemetry(t);
                break;
        }
    }

    @Override
    public void loop() {
        controller.update();

        switch (s){
            case INTAKE:
                if(controller.cross.isPressed()) intake.stop().schedule();
                if(controller.square.isPressed()) intake.intake().schedule();
                if(controller.circle.isPressed()) intake.outtake().schedule();
                if(controller.triangle.isPressed()) intake.feed().schedule();

                if(controller.dpadUp.isPressed()) intake.intakeWithoutSensor().schedule();
                if(controller.dpadDown.isPressed()) intake.stop().schedule();
                break;
            case SHOOTER:
                if(controller.circle.isPressed()) shooter.stop().schedule();
                if(controller.cross.isPressed()) shooter.spin(() -> target).schedule();

                if(controller.dpadRight.isPressed()) target = 500;
                if(controller.dpadUp.isPressed()) target = 1000;
                if(controller.dpadLeft.isPressed()) target = 1500;
                if(controller.dpadDown.isPressed()) target = 2000;
                break;
            case RAMP:
                if(controller.dpadUp.isPressed()) ramp.raiseRamp().schedule();
                if(controller.dpadDown.isPressed()) ramp.lowerRamp().schedule();

                if(controller.cross.isPressed()) ramp.toggleRamp().schedule();
            case TURRET_POWER:
                if(controller.dpadRight.isPressed()) turret.setServoPower(0.5);
                if(controller.dpadUp.isPressed()) turret.setServoPower(0.0);
                if(controller.dpadLeft.isPressed()) turret.setServoPower(-0.5);
                if(controller.dpadDown.isPressed()) turret.setServoPower(1.0);
                break;
            case TURRET:
                if(controller.triangle.isPressed()) turret.goToAngle(targetAngle).schedule();
                if(controller.cross.isPressed()) turret.goToAngle(0).schedule();
                turret.update();
                break;
        }

        Scheduler.execute();
        t.update();
    }
}
