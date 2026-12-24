package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.util.InterpolationTable;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.subsystems.Subsystem;

/** Theseus-style hood: one servo sets the launch angle, no blocking. Silent until the first setHoodDeg. */
public class HoodSubsystem implements Subsystem {
    private final HardwareMap hardwareMap;
    private Command defaultCommand = new NullCommand();
    private ServoImplEx servo;
    private boolean isInitialized = false;

    private double targetDeg = Double.NaN;     // asked for, NaN = no command yet
    private double sentDeg = Double.NaN;       // sent to the servo
    private double lastPos = Double.NaN;

    public HoodSubsystem(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }

    @Override
    public Command getDefaultCommand() {
        return defaultCommand;
    }

    public void setDefaultCommand(Command defaultCommand) {
        this.defaultCommand = defaultCommand;
    }

    @Override
    public void initialize() {
        servo = hardwareMap.get(ServoImplEx.class, HoodConstants.HoodServoName);
        servo.setPwmRange(SubsystemConstants.AxonPWMRange);
        servo.setDirection(Servo.Direction.FORWARD);   // direction is in hoodToServoPos

        targetDeg = Double.NaN;
        sentDeg = Double.NaN;
        lastPos = Double.NaN;

        isInitialized = true;
    }

    /** Sends on change only; picks up Dashboard edits live. */
    @Override
    public void periodic() {
        if (!isInitialized || Double.isNaN(targetDeg)) return;

        if (Double.isNaN(sentDeg) || Math.abs(targetDeg - sentDeg) >= HoodConstants.HoodStepDeg) {
            sentDeg = targetDeg;
        }
        double pos = hoodToServoPos(sentDeg);
        if (pos != lastPos) {
            servo.setPosition(pos);
            lastPos = pos;
        }
    }

    // ----- for commands -----

    /** Hood angle, clipped to its travel. NaN (no distance) = HoodDefaultLaunchDeg. */
    public void setHoodDeg(double hoodDeg) {
        if (Double.isNaN(hoodDeg)) hoodDeg = launchToHoodDeg(HoodConstants.HoodDefaultLaunchDeg);
        targetDeg = Range.clip(hoodDeg, 0.0, HoodConstants.HoodMaxDeg);
    }

    /** Hood angle sent, deg; NaN before the first command. */
    public double getHoodDeg() {
        return sentDeg;
    }

    /** Servo position sent; NaN before the first command. */
    public double getServoPos() {
        return lastPos;
    }

    // ----- math -----

    /** Table: distance (in) -> hood deg. NaN if there is no distance or the table is invalid. */
    public static double tableHoodDeg(double distanceIn) {
        return launchToHoodDeg(InterpolationTable.interpolate(
                HoodConstants.HoodTableDistIn, HoodConstants.HoodTableLaunchDeg, distanceIn));
    }

    /** Table: distance (in) -> RPM. NaN if there is no distance or the table is invalid. */
    public static double tableRPM(double distanceIn) {
        return InterpolationTable.interpolate(
                HoodConstants.HoodTableDistIn, HoodConstants.HoodTableRPM, distanceIn);
    }

    /** Hood down by 1 deg = launch 1 deg flatter. */
    public static double launchToHoodDeg(double launchDeg) {
        return HoodConstants.HoodUpLaunchDeg - launchDeg;
    }

    /** Hood deg -> servo deg (gears) -> 0..1. */
    public static double hoodToServoPos(double hoodDeg) {
        double travel = hoodDeg * HoodConstants.HoodGearRatio / HoodConstants.HoodServoRangeDeg;
        return Range.clip(HoodConstants.HoodUpPos + (HoodConstants.HoodReversed ? -travel : travel), 0.0, 1.0);
    }
}
