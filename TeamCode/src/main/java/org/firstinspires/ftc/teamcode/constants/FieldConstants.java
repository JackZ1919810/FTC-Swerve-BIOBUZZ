package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.FieldMath;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.Rotation2d;
import org.firstinspires.ftc.teamcode.util.Translation2d;

/*
 * BIOBUZZ field frame, inches. Origin = field center
 *   +X = toward the audience, +Y = away from the red wall
 *   heading = deg CCW from +X
 * Blue poses = red turned 180 deg about the center. Robot 12.5 x 12.5 in.
 */
@Config
public class FieldConstants {
    // HIVE (manual 9.6): CELL at each end along X; audience CELL opens +X, rear CELL -X
    public static double CellXIn = 17;            // opening center |X| (estimate, MEASURE)
    public static double HiveYIn = 13;            // HIVE center line |Y|
    public static double CellOpeningZIn = 58.3;   // opening height (for a hood later)
    public static double MaxApproachDeg = 60;     // beyond this = bad angle into the opening
    public static double CellSwitchIn = 6;        // aim switches CELL this far past the middle (X = 0); keep < CellXIn

    // Auto start (robot center), G304. Red: audience wall, in line with the HIVE, facing the red wall
    public static double RedStartXIn = 65.75;
    public static double RedStartYIn = -12.5;
    public static double RedStartHeadingDeg = -90;
    public static double BlueStartXIn = -65.75;
    public static double BlueStartYIn = 12.5;
    public static double BlueStartHeadingDeg = 90;

    // Wait-shoot-park auto start: rear wall, by the FLOWER next to parking. PLACEHOLDER, MEASURE.
    // Its auto's turret angle / RPM depend on this
    public static double RedParkStartXIn = -64.25;
    public static double RedParkStartYIn = -40;
    public static double RedParkStartHeadingDeg = 180;
    public static double BlueParkStartXIn = 64.25;
    public static double BlueParkStartYIn = 40;
    public static double BlueParkStartHeadingDeg = 0;

    // TeleOp reset, Square: parking-zone corner. Red: rear / red-wall corner, facing the audience
    public static double RedStartXInTele = -65.75;
    public static double RedStartYInTele = -65.75;
    public static double RedStartHeadingDegTele = 0;
    public static double BlueStartXInTele = 65.75;
    public static double BlueStartYInTele = 65.75;
    public static double BlueStartHeadingDegTele = 180;

    // TeleOp reset, Circle: other corner on our wall. Red: audience / red-wall corner, facing the rear wall
    public static double RedStartXInTeleCircle = 65.75;
    public static double RedStartYInTeleCircle = -65.75;
    public static double RedStartHeadingDegTeleCircle = 180;
    public static double BlueStartXInTeleCircle = -65.75;
    public static double BlueStartYInTeleCircle = 65.75;
    public static double BlueStartHeadingDegTeleCircle = 0;

    // Offsets from the robot center: forward / left positive. MEASURE
    public static double OtosForwardIn = 0;
    public static double OtosLeftIn = 0;
    public static double TurretPivotForwardIn = 0;
    public static double TurretPivotLeftIn = 0;

    public static double AimTrimDeg = 0;          // + = aim further CCW
    public static double MinAimDistanceIn = 12;   // closer: keep the last target

    // TeleOp "forward" per driver
    public static double RedDriverForwardDeg = 90;
    public static double BlueDriverForwardDeg = -90;

    /** CELL opening center. */
    public static Translation2d cell(boolean red, boolean audienceCell) {
        return FieldMath.inches(audienceCell ? CellXIn : -CellXIn, red ? -HiveYIn : HiveYIn);
    }

    /** Direction a CELL opening faces: 0 (audience) or 180 (rear). */
    public static double cellFacingDeg(boolean audienceCell) {
        return audienceCell ? 0 : 180;
    }

    public static Pose2d startPose(boolean red) {
        return red ? Pose2d.fromInches(RedStartXIn, RedStartYIn, Rotation2d.fromDegrees(RedStartHeadingDeg))
                   : Pose2d.fromInches(BlueStartXIn, BlueStartYIn, Rotation2d.fromDegrees(BlueStartHeadingDeg));
    }

    public static Pose2d parkStartPose(boolean red) {
        return red ? Pose2d.fromInches(RedParkStartXIn, RedParkStartYIn, Rotation2d.fromDegrees(RedParkStartHeadingDeg))
                   : Pose2d.fromInches(BlueParkStartXIn, BlueParkStartYIn, Rotation2d.fromDegrees(BlueParkStartHeadingDeg));
    }

    /** Square reset spot. */
    public static Pose2d teleResetPose(boolean red) {
        return red ? Pose2d.fromInches(RedStartXInTele, RedStartYInTele, Rotation2d.fromDegrees(RedStartHeadingDegTele))
                   : Pose2d.fromInches(BlueStartXInTele, BlueStartYInTele, Rotation2d.fromDegrees(BlueStartHeadingDegTele));
    }

    /** Circle reset spot. */
    public static Pose2d teleResetPoseCircle(boolean red) {
        return red ? Pose2d.fromInches(RedStartXInTeleCircle, RedStartYInTeleCircle,
                             Rotation2d.fromDegrees(RedStartHeadingDegTeleCircle))
                   : Pose2d.fromInches(BlueStartXInTeleCircle, BlueStartYInTeleCircle,
                             Rotation2d.fromDegrees(BlueStartHeadingDegTeleCircle));
    }

    public static Rotation2d driverForward(boolean red) {
        return Rotation2d.fromDegrees(red ? RedDriverForwardDeg : BlueDriverForwardDeg);
    }
}
