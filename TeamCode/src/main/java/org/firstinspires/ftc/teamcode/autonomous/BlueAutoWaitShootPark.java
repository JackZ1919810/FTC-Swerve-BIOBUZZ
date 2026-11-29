package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.commands.FollowPath;
import org.firstinspires.ftc.teamcode.commands.IntakeFollowPower;
import org.firstinspires.ftc.teamcode.commands.ShooterBlockerFollow;
import org.firstinspires.ftc.teamcode.commands.ShooterSetRPM;
import org.firstinspires.ftc.teamcode.commands.TurretSetPosition;
import org.firstinspires.ftc.teamcode.constants.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.constants.FieldConstants;
import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Rotation2d;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Starts next to the FLOWER beside the blue parking zone (FieldConstants.BlueParkStart...), waits,
 * shoots the preload from where it starts, then drives to the same park spot as the blue shoot-first autos.
 * Blue = RedAutoWaitShootPark turned 180 deg about the field center. Turret angle and RPM stay the same
 */
@Autonomous(name = "Blue Wait-Shoot-Park")
public class BlueAutoWaitShootPark extends NextFTCOpMode {

    private SwerveDrivetrain drive;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private FlowerIntakeSubsystem flower;
    private double waitTime = 10.0;       // s after START before shooting
    private double shootingTime = 2.5;
    // Aimed at the blue CELL at (17, 13) from the park start. Worked out for the PLACEHOLDER start
    // (64.25, 40, 0): 54.4 in away, -150.3 deg field direction. Redo both when the start is measured
    private double shootRPM = 4100;       // ShooterTable at 54.4 in
    private double shootTurretDeg = -150.3;

    @Override
    public void onInit() {
        drive = new SwerveDrivetrain(hardwareMap);
        drive.initialize();
        drive.setPose(FieldConstants.parkStartPose(false));   // the robot is in the field frame from here on

        // The turret sends nothing during INIT: it keeps reading where it was pointed by hand
        turret = new TurretSubsystem(hardwareMap);
        turret.initialize();

        // Nothing moves during INIT: the intake and shooter sit at 0, the blocker and flower get no signal
        intake = new IntakeSubsystem(hardwareMap);
        intake.initialize();
        shooter = new ShooterSubsystem(hardwareMap);
        shooter.initialize();
        flower = new FlowerIntakeSubsystem(hardwareMap);
        flower.initialize();

        addComponents(new SubsystemComponent(drive, turret, intake, shooter, flower), BulkReadComponent.INSTANCE);
    }

    @Override
    public void onWaitForStart() {
        telemetry.addData("Turret zero", TurretSubsystem.getZeroStatus());
        telemetry.addData("Center / trim", "%.4f / %.4f", TurretSubsystem.centerPos(), TurretSubsystem.rightTrim());
        telemetry.addData("Reach", "%.0f to %.0f deg  %s", TurretSubsystem.minDeg(), TurretSubsystem.maxDeg(),
                TurretSubsystem.reachesEveryDirection() ? "OK" : "SHORT: some directions unreachable");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {

        // Known state from START, same as TeleOp: blocker closed (balls can't reach the flywheel), flower closed
        shooter.setServoPos(false);
        flower.setOpen(false);

        new SequentialGroup(

            // Aim first, so the turret has the whole wait to get there
            turretSetPos(shootTurretDeg),
            new Delay(waitTime),

            shoot(shootingTime, shootRPM),

            new FollowPath(drive, DrivetrainConstants.PATH_SLOW,
                    Pose2d.fromInches(44, 60, Rotation2d.fromDegrees(0))
            )

        ).schedule();
    }

    @Override
    public void onStop() {
        PoseStorage.save(drive.getPose(), false);   // TeleOp continues from here
    }

    // ----- Actions used in the sequence above -----

    /**
     * Shooter on, shoot for `seconds`, shooter off. Waits for the flywheel to reach speed first
     * (at most AutoSpinUpTimeout, then feeds anyway). Feeding is what TeleOp's R1 + Triangle do:
     * blocker open and the intake at the slow feed power, scaled by battery voltage.
     */
    private Command shoot(double seconds, double RPM) {
        return new SequentialGroup(
                new ShooterSetRPM(shooter, RPM),
                new WaitUntil(() -> shooter.atSpeed()).endAfter(SubsystemConstants.AutoSpinUpTimeout),
                new ParallelGroup(
                        new ShooterBlockerFollow(shooter, () -> true),   // closes the blocker when it ends
                        new IntakeFollowPower(intake,
                                () -> SubsystemConstants.SlowIntakePower * shooter.getVoltageScale())   // stops the intake when it ends
                ).endAfter(seconds),
                new ShooterSetRPM(shooter, 0.0)
        );
    }

    /** Turret to `deg` (degrees from the robot's front, closest reachable way), finishes immediately. */
    private Command turretSetPos(double deg){
        return new TurretSetPosition(turret, deg);
    }
}
