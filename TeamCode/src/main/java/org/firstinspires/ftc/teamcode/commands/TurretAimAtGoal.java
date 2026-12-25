package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.constants.FieldConstants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.util.CellPicker;
import org.firstinspires.ftc.teamcode.util.FieldMath;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.Translation2d;

import java.util.function.BooleanSupplier;

import dev.nextftc.core.commands.Command;

/** Aims the turret at our CELL on the robot's side of the HIVE, every loop (OTOS pose). */
public class TurretAimAtGoal extends Command {
    private final TurretSubsystem turret;
    private final SwerveDrivetrain drivetrain;
    private final BooleanSupplier aimEnabled;
    private final BooleanSupplier redAlliance;
    private final CellPicker cellPicker;

    private String status = "OFF";
    private String target = "-";
    private double distanceIn = Double.NaN;
    private double aimDeg = Double.NaN;
    private double approachDeg = Double.NaN;

    public TurretAimAtGoal(TurretSubsystem turret, SwerveDrivetrain drivetrain,
                           BooleanSupplier aimEnabled, BooleanSupplier redAlliance,
                           CellPicker cellPicker) {
        this.turret = turret;
        this.drivetrain = drivetrain;
        this.aimEnabled = aimEnabled;
        this.redAlliance = redAlliance;
        this.cellPicker = cellPicker;
        addRequirements(turret);   // not the drivetrain: pose read only
    }

    @Override
    public void update() {
        // 1. aim off: center
        if (!aimEnabled.getAsBoolean()) {
            status = "OFF";
            turret.center();
            return;
        }

        // 2. no pose: center
        if (!drivetrain.isPoseKnown()) {
            status = "NO POSE: push the robot into a corner on our wall, press Square or Circle";
            turret.center();
            return;
        }

        // 3. pivot (field frame, m)
        Pose2d robot = drivetrain.getPose();
        Translation2d pivot = FieldMath.turretPivot(robot,
                FieldConstants.TurretPivotForwardIn * Pose2d.METERS_PER_INCH,
                FieldConstants.TurretPivotLeftIn * Pose2d.METERS_PER_INCH);

        // 4. target: the CELL on our side of the HIVE
        boolean red = redAlliance.getAsBoolean();
        boolean audienceCell = cellPicker.pickAudience(pivot);
        Translation2d goal = FieldConstants.cell(red, audienceCell);
        target = (red ? "RED " : "BLUE ") + (audienceCell ? "AUDIENCE CELL" : "REAR CELL");

        // 5. distance
        distanceIn = pivot.getDistance(goal) / Pose2d.METERS_PER_INCH;

        // 6. too close: angle too sensitive, keep the last target
        if (distanceIn < FieldConstants.MinAimDistanceIn) {
            status = "TOO CLOSE";
            return;
        }

        // 7. field direction - heading + trim
        aimDeg = FieldMath.turretAngleToGoalDeg(robot, pivot, goal) + FieldConstants.AimTrimDeg;
        turret.setTargetDirection(aimDeg);

        // 8. approach: 0 = straight in, 180 = behind the CELL
        approachDeg = FieldMath.approachAngleDeg(goal, FieldConstants.cellFacingDeg(audienceCell), pivot);
        status = approachDeg <= FieldConstants.MaxApproachDeg ? "AIMING"
                : "BAD ANGLE: drive further to the " + (audienceCell ? "AUDIENCE" : "REAR") + " side";
    }

    @Override
    public boolean isDone() {
        return false;
    }

    public String getStatus() {
        return status;
    }

    /** e.g. "RED AUDIENCE CELL". */
    public String getTarget() {
        return target;
    }

    /** Aiming and in front of the opening. */
    public boolean canScore() {
        return status.equals("AIMING");
    }

    /** Pivot-to-CELL floor distance (in). */
    public double getDistanceIn() {
        return distanceIn;
    }

    /** Last aim angle, deg from the robot's front. */
    public double getAimDeg() {
        return aimDeg;
    }

    /** Deg between the shot and the opening's facing. */
    public double getApproachDeg() {
        return approachDeg;
    }
}
