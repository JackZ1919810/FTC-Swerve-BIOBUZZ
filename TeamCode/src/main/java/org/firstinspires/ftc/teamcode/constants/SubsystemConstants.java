package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.PwmControl;

@Config
public class SubsystemConstants {
    // Intake
    public static double IntakePower = 1.0;
    public static double OuttakePower = -0.6;
    public static double SlowIntakePower = 1.0;      // shooter feed, right motor, voltage-scaled
    public static double SlowIntakeLeftPower = 1.0;  // shooter feed, left motor, voltage-scaled

    // Turret
    public static final PwmControl.PwmRange AxonPWMRange =
            new PwmControl.PwmRange(500, 2500);
    public static double TurretGearRatio = 1.0;         // turret deg per servo deg (1:1)
    public static double TurretServoRangeDeg = 355;     // Axon travel, pos 0 -> 1; = range set in the Axon programmer
    public static double TurretCenterPos = 0.500;       // left servo pos, turret forward (TurretServoReadOpMode)
    public static double TurretMinDeg = -172.5;         // soft limits; Axon travel is +-177.5 at center 0.5
    public static double TurretMaxDeg = 172.5;
    public static double TurretRightTrim = 0.0;         // right pos = left pos + trim (TurretServoReadOpMode)

    // Turret feedback (telemetry + calibration): angle = V / Vmax * 360. Calibrate in TurretServoReadOpMode
    public static double TurretLeftFeedbackCenterDeg = 178;    // feedback angle at pos 0.5
    public static double TurretRightFeedbackCenterDeg = 178;
    public static boolean TurretLeftFeedbackReversed = true;   // reading drops toward pos 1
    public static boolean TurretRightFeedbackReversed = true;
    public static double TurretStickDeadband = 0.05;
    public static double TurretWrapTestDegPerSec = 450;        // wrap test, full stick

    // Shooter
    public static double ShooterTicksPerRev = 28;   // 1:1 motor, not the SDK motor type
    public static double ShooterMaxRPM = 6000;
    public static double defaultRPM = 4600;
    public static double AutoSpinUpTimeout = 1.5;   // s, auto feeds anyway after this
    public static double RPMTolerance = 80;
    public static double ShooterRPMFilter = 0.3;     // 0..1, lower = smoother, 1 = off
    public static double ShooterMismatchRPM = 150;   // max L/R encoder difference
    public static boolean ShooterLeftMotor = false;  // "shooterL" installed (read at INIT)
    public static double RPMStep = 50;               // per d-pad press
    public static double MinRPM = 1000;              // d-pad minimum

    // Shooter control: bang-bang + feedforward. Volts are divided by the battery (VoltageCompensation)
    public static boolean ShooterBangBang = true;    // false = hub velocity PIDF below (read at INIT)
    public static double ShooterBangBangRPM = 40;    // full power when this far below target (~1 velocity step)
    public static double ShooterKS = 0.3788;            // V, static friction. Start guess: tune
    public static double ShooterKV = 0.00197;         // V per RPM. Start guess (F = 11 ~ 0.0021): tune
    public static double ShooterKP = 0.010;          // V per RPM of error; 0.025 oscillates on the light wheel
    public static double ShooterKI = 0.0;            // V per RPM*s; only if it sits off target
    public static double ShooterBrakeRPM = 300;      // reverse when this far above target (target dropped)
    public static double ShooterMaxReverse = 0.3;    // reverse power cap; -1 pulls ~17 A per motor

    // RPM table: pivot-to-CELL distance (in, ascending) -> RPM
    public static boolean ShooterUseTable = true;   // false = d-pad RPM
    public static double[] ShooterTableDistIn = {27.75, 31, 37.25, 43.5, 49.75, 54.33, 60.60, 68.41};
    public static double[] ShooterTableRPM    = {4600, 4600, 4600, 4600, 4850, 4950, 5200, 5800};

    // Blocker servo
    public static double BlockerOpenPos = 0.65;
    public static double BlockerClosedPos = 0.5;

    // Flower servo
    public static double FlowerOpenPos = 0.8;
    public static double FlowerClosedPos = 0.4;

    // Hub velocity PIDF (ShooterBangBang = false), as tuned at TunedBatteryVolts. Start: F = 32767 / max tps, P = 0.1F, I = 0.1P
    public static boolean VoltageCompensation = true;   // kS/kV/kP/kI or PIDF + feed x TunedBatteryVolts / battery
    public static double TunedBatteryVolts = 13.54;      // battery V when tuned; keep fixed
    public static double RightShooterVelP = 0.11;
    public static double RightShooterVelI = 0.075;
    public static double RightShooterVelD = 0.0;
    public static double RightShooterVelF = 11.0;
    public static double LeftShooterVelP = 2;
    public static double LeftShooterVelI = 0.1;
    public static double LeftShooterVelD = 0.0;
    public static double LeftShooterVelF = 13.8;
}
