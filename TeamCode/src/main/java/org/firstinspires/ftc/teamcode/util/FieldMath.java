package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Field geometry for aiming (m, rad). */
public final class FieldMath {
    private FieldMath() {}

    /** Inches in, meters out. */
    public static Translation2d inches(double xIn, double yIn) {
        return new Translation2d(xIn * Pose2d.METERS_PER_INCH, yIn * Pose2d.METERS_PER_INCH);
    }

    /** Start-relative pose (x forward, y left) -> field frame. */
    public static Pose2d fromStart(Pose2d start, Pose2d relative) {
        Translation2d offset = new Translation2d(relative.x, relative.y).rotateBy(start.heading);
        return new Pose2d(start.x + offset.getX(), start.y + offset.getY(),
                start.heading.plus(relative.heading));
    }

    /** Pivot field position; forward / left offsets in m. */
    public static Translation2d turretPivot(Pose2d robot, double forwardM, double leftM) {
        Translation2d offset = new Translation2d(forwardM, leftM).rotateBy(robot.heading);
        return new Translation2d(robot.x, robot.y).plus(offset);
    }

    /** Deg CCW from +X. */
    public static double fieldAngleDeg(Translation2d from, Translation2d to) {
        return Math.toDegrees(Math.atan2(to.getY() - from.getY(), to.getX() - from.getX()));
    }

    /** Turret angle to the goal, deg from the robot's front (CCW +). */
    public static double turretAngleToGoalDeg(Pose2d robot, Translation2d pivot, Translation2d goal) {
        return TurretSubsystem.normalizeDeg(fieldAngleDeg(pivot, goal) - robot.heading.getDegrees());
    }

    /** 0 = in front of the opening, 90 = beside, 180 = behind. */
    public static double approachAngleDeg(Translation2d opening, double facingDeg, Translation2d shooter) {
        return Math.abs(TurretSubsystem.normalizeDeg(fieldAngleDeg(opening, shooter) - facingDeg));
    }
}
