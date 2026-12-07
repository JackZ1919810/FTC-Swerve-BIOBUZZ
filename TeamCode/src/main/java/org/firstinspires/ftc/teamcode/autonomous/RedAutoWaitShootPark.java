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

/** Park start (FieldConstants.RedParkStart...), wait, shoot the preload in place, park. */
@Autonomous(name = "Red Wait-Shoot-Park")
public class RedAutoWaitShootPark extends NextFTCOpMode {

    private SwerveDrivetrain drive;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private FlowerIntakeSubsystem flower;
    private double waitTime = 10.0;       // s before shooting
    private double shootingTime = 2.5;
    // red rear CELL from the PLACEHOLDER park start: 54.4 in, 29.7 deg field direction. Redo when measured
    private double shootRPM = 4100;       // table at 54.4 in
    private double shootTurretDeg = -150.3;

    @Override
    public void onInit() {
        drive = new SwerveDrivetrain(hardwareMap);
        drive.initialize();
        drive.setPose(FieldConstants.parkStartPose(true));

        // turret silent during INIT (hand-set zero)
        turret = new TurretSubsystem(hardwareMap);
        turret.initialize();

        // nothing moves during INIT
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

        // known state: blocker + flower closed
        shooter.setServoPos(false);
        flower.setOpen(false);

        new SequentialGroup(

            // aim first: whole wait to get there
            turretSetPos(shootTurretDeg),
            new Delay(waitTime),

            shoot(shootingTime, shootRPM),

            new FollowPath(drive, DrivetrainConstants.PATH_SLOW,
                    Pose2d.fromInches(-44, -60, Rotation2d.fromDegrees(180))
            )

        ).schedule();
    }

    @Override
    public void onStop() {
        PoseStorage.save(drive.getPose(), true);   // for TeleOp
    }

    // ----- actions -----

    /** Spin up (max AutoSpinUpTimeout), feed `seconds` (blocker open + slow feed), stop. */
    private Command shoot(double seconds, double RPM) {
        return new SequentialGroup(
                new ShooterSetRPM(shooter, RPM),
                new WaitUntil(() -> shooter.atSpeed()).endAfter(SubsystemConstants.AutoSpinUpTimeout),
                new ParallelGroup(
                        new ShooterBlockerFollow(shooter, () -> true),   // closes on end
                        new IntakeFollowPower(intake,
                                () -> SubsystemConstants.SlowIntakePower * shooter.getVoltageScale())   // stops on end
                ).endAfter(seconds),
                new ShooterSetRPM(shooter, 0.0)
        );
    }

    /** Turret to `deg` from the robot's front; instant. */
    private Command turretSetPos(double deg){
        return new TurretSetPosition(turret, deg);
    }
}
