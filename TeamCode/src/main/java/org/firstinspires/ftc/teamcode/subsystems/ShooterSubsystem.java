package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.Arrays;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.subsystems.Subsystem;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;

/*
 * Shooter. ShooterBangBang (read at INIT) picks the controller:
 *   true:  RUN_WITHOUT_ENCODER + setPower. Full power when ShooterBangBangRPM or more below target;
 *          else kS + kV * target + kP * error (+ kI), in volts / battery. Capped reverse when
 *          ShooterBrakeRPM or more above target (target dropped).
 *   false: hub velocity PID (RUN_USING_ENCODER + setVelocity), per-motor PIDF x TunedBatteryVolts / battery.
 * ShooterLeftMotor = false: right motor only.
 */
public class ShooterSubsystem implements Subsystem {

    private final HardwareMap hardwareMap;
    private Command defaultCommand = new NullCommand();
    private DcMotorEx motorRight, motorLeft;   // motorLeft null when off
    private ServoImplEx blocker;
    private boolean isInitialized = false;
    private boolean hasLeft = false;   // fixed at INIT

    private double targetRPM = 0.0;
    private double lastTarget = Double.NaN;    // last sent

    // Bang-bang + feedforward (ShooterBangBang)
    private static final double POWER_STEP = 0.005;   // skip smaller power changes: each write is a hub command
    private static final double MAX_DT = 0.1;         // s, I-term step cap
    private boolean bangBang = false;                 // fixed at INIT
    private double lastPower = Double.NaN;            // last setPower sent, NaN = resend
    private double outputPower = 0.0;                 // this loop, -1..1
    private boolean fullPower = false;                // bang-bang on this loop
    private double integral = 0.0;                    // RPM * s
    private long lastControlNs = 0;

    // last PIDF sent, {P, I, D, F}, NaN = not sent
    private final double[] sentLeft = new double[4];
    private final double[] sentRight = new double[4];

    // smoothed RPM, NaN = no reading yet
    private double leftRPM = Double.NaN;
    private double rightRPM = Double.NaN;
    private boolean encoderMismatch = false;

    // Blocker: silent until the first setServoPos
    private boolean blockerCommanded = false;
    private boolean blockerOpen = false;
    private double lastBlockerPos = Double.NaN;
    private static final PwmControl.PwmRange AxonPWMRange = SubsystemConstants.AxonPWMRange;

    // Battery: read every 0.1 s (each read is a hub command), smoothed
    private static final long BATTERY_READ_PERIOD_NS = 100_000_000L;
    private static final double BATTERY_FILTER = 0.3;                  // 0..1, lower = smoother
    private static final double MIN_SCALE = 0.7, MAX_SCALE = 1.5;      // bad-reading guard
    private static final double PIDF_SCALE_STEP = 0.01;                // resend PIDF per 1% change
    private VoltageSensor battery;
    private double batteryVolts = Double.NaN;
    private long lastBatteryReadNs = 0;
    private double pidfScale = 1.0;            // scale of the last PIDF sent

    public ShooterSubsystem(HardwareMap hardwareMap) {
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
        hasLeft = SubsystemConstants.ShooterLeftMotor;
        motorLeft = hasLeft ? hardwareMap.get(DcMotorEx.class, "shooterL") : null;
        motorRight = hardwareMap.get(DcMotorEx.class, "shooterR");
        blocker = hardwareMap.get(ServoImplEx.class, "blocker");

        blocker.setPwmRange(AxonPWMRange);

        // bang-bang: raw power (setPower in RUN_USING_ENCODER is a velocity request to the hub PID).
        // hub PID: setVelocity needs each motor's own encoder. getVelocity works in both.
        // FLOAT: braking would fight the bang-bang
        bangBang = SubsystemConstants.ShooterBangBang;
        DcMotor.RunMode mode = bangBang ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
        motorRight.setMode(mode);
        motorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorRight.setDirection(DcMotorSimple.Direction.FORWARD);   // + velocity = shooting direction
        if (hasLeft) {
            motorLeft.setMode(mode);
            motorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motorLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        }
        blocker.setDirection(Servo.Direction.FORWARD);

        battery = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            battery = sensor;
            break;
        }

        targetRPM = 0.0;
        lastTarget = Double.NaN;
        leftRPM = Double.NaN;
        rightRPM = Double.NaN;
        encoderMismatch = false;
        blockerCommanded = false;
        blockerOpen = false;
        lastBlockerPos = Double.NaN;
        resetBangBang();

        // first reading now, so the INIT PIDF is already scaled
        batteryVolts = Double.NaN;
        lastBatteryReadNs = 0;
        updateBattery();
        pidfScale = getVoltageScale();

        // always send at INIT (hub PID only)
        Arrays.fill(sentLeft, Double.NaN);
        Arrays.fill(sentRight, Double.NaN);
        if (!bangBang) applyVelocityPIDF();

        isInitialized = true;
    }

    @Override
    public void periodic() {
        if (!isInitialized) return;

        updateBattery();
        if (!bangBang) applyVelocityPIDF();   // Dashboard + battery changes

        updateMeasuredRPM();   // also while stopped (coast-down)

        updateBlocker();       // before the early return below

        if (targetRPM == 0){
            if (lastTarget != 0){
                // disable = coast. Not setPower(0): brakes in RUN_USING_ENCODER and may be skipped by the SDK
                if (hasLeft) motorLeft.setMotorDisable();
                motorRight.setMotorDisable();
                lastTarget = 0;
            }
            resetBangBang();
            return;
        }

        if (bangBang) {
            runBangBang();
            return;
        }

        // setVelocity takes ticks/s
        if (targetRPM != lastTarget) {
            double tps = rpmToTps(targetRPM);
            if (hasLeft) motorLeft.setVelocity(tps);
            motorRight.setVelocity(tps);
            lastTarget = targetRPM;
        }
    }

    // ----- bang-bang + feedforward -----

    /** Full power far below target; kS + kV * target + kP * error (+ kI) near it; capped reverse far above. */
    private void runBangBang() {
        long now = System.nanoTime();
        double dt = lastControlNs == 0 ? 0.0 : Math.min((now - lastControlNs) / 1e9, MAX_DT);
        lastControlNs = now;

        if (!(lastTarget > 0)) {
            // first loop after off (0 or NaN): disabled motors stay off until re-enabled
            if (hasLeft) motorLeft.setMotorEnable();
            motorRight.setMotorEnable();
            lastPower = Double.NaN;
        }
        lastTarget = targetRPM;

        double error = targetRPM - getRPM();
        double power;
        if (error >= SubsystemConstants.ShooterBangBangRPM) {
            power = 1.0;                                     // I frozen
        } else if (error <= -SubsystemConstants.ShooterBrakeRPM) {
            power = -SubsystemConstants.ShooterMaxReverse;   // I frozen
        } else {
            double volts = SubsystemConstants.ShooterKS
                    + SubsystemConstants.ShooterKV * targetRPM
                    + SubsystemConstants.ShooterKP * error
                    + SubsystemConstants.ShooterKI * integral;
            // volts -> power: / battery (or / TunedBatteryVolts when compensation is off)
            power = volts * getVoltageScale() / SubsystemConstants.TunedBatteryVolts;
            if (power > 0.0 && power < 1.0) integral += error * dt;   // anti-windup: not while saturated
        }

        power = Range.clip(power, -SubsystemConstants.ShooterMaxReverse, 1.0);
        outputPower = power;
        fullPower = power >= 1.0;
        setShooterPower(power);
    }

    /** Sends on a real change only. */
    private void setShooterPower(double power) {
        if (!Double.isNaN(lastPower) && Math.abs(power - lastPower) < POWER_STEP) return;
        if (hasLeft) motorLeft.setPower(power);
        motorRight.setPower(power);
        lastPower = power;
    }

    private void resetBangBang() {
        lastPower = Double.NaN;
        outputPower = 0.0;
        fullPower = false;
        integral = 0.0;
        lastControlNs = 0;
    }

    /** Low-pass RPM: smoothed += ShooterRPMFilter * (raw - smoothed); then L/R compare. */
    private void updateMeasuredRPM() {
        double a = Range.clip(SubsystemConstants.ShooterRPMFilter, 0.01, 1.0);   // 0 would freeze it
        double rawRight = tpsToRpm(motorRight.getVelocity());
        rightRPM = Double.isNaN(rightRPM) ? rawRight : rightRPM + a * (rawRight - rightRPM);
        if (!hasLeft) {
            encoderMismatch = false;
            return;
        }
        double rawLeft = tpsToRpm(motorLeft.getVelocity());
        leftRPM = Double.isNaN(leftRPM) ? rawLeft : leftRPM + a * (rawLeft - leftRPM);
        encoderMismatch = Math.abs(leftRPM - rightRPM) > SubsystemConstants.ShooterMismatchRPM;
    }

    /** Sends on change only; picks up Dashboard edits live. */
    private void updateBlocker() {
        if (!blockerCommanded) return;
        double pos = blockerOpen ? SubsystemConstants.BlockerOpenPos : SubsystemConstants.BlockerClosedPos;
        if (pos != lastBlockerPos) {
            blocker.setPosition(pos);
            lastBlockerPos = pos;
        }
    }

    /** Throttled, smoothed; bad readings ignored. */
    private void updateBattery() {
        if (battery == null) return;
        long now = System.nanoTime();
        if (!Double.isNaN(batteryVolts) && now - lastBatteryReadNs < BATTERY_READ_PERIOD_NS) return;
        lastBatteryReadNs = now;

        double volts = battery.getVoltage();
        if (!(volts > 1.0)) return;
        batteryVolts = Double.isNaN(batteryVolts) ? volts : batteryVolts + BATTERY_FILTER * (volts - batteryVolts);
    }

    /** PIDF x voltage scale (1% steps), sent on change. Old hub firmware: "not supported" error. */
    private void applyVelocityPIDF() {
        double scale = getVoltageScale();
        if (Math.abs(scale - pidfScale) >= PIDF_SCALE_STEP || !SubsystemConstants.VoltageCompensation) {
            pidfScale = scale;
        }
        double s = pidfScale;
        if (hasLeft) {
            sendPIDFIfChanged(motorLeft, sentLeft,
                    SubsystemConstants.LeftShooterVelP * s, SubsystemConstants.LeftShooterVelI * s,
                    SubsystemConstants.LeftShooterVelD * s, SubsystemConstants.LeftShooterVelF * s);
        }
        sendPIDFIfChanged(motorRight, sentRight,
                SubsystemConstants.RightShooterVelP * s, SubsystemConstants.RightShooterVelI * s,
                SubsystemConstants.RightShooterVelD * s, SubsystemConstants.RightShooterVelF * s);
    }

    private static void sendPIDFIfChanged(DcMotorEx motor, double[] sent,
                                          double p, double i, double d, double f) {
        if (p == sent[0] && i == sent[1] && d == sent[2] && f == sent[3]) return;

        motor.setVelocityPIDFCoefficients(p, i, d, f);
        sent[0] = p;
        sent[1] = i;
        sent[2] = d;
        sent[3] = f;
    }

    // ----- for commands (RPM) -----

    /** Blocker: true = open. */
    public void setServoPos(boolean open){
        blockerOpen = open;
        blockerCommanded = true;
    }

    public boolean isBlockerOpen() {
        return blockerCommanded && blockerOpen;
    }

    public void setTargetRPM(double rpm) {
        targetRPM = Range.clip(rpm, 0.0, getMaxRPM());
    }

    public void stop() {
        setTargetRPM(0.0);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getMaxRPM() {
        return SubsystemConstants.ShooterMaxRPM;
    }

    /** Bang-bang + feedforward (else hub PID). Fixed at INIT. */
    public boolean isBangBang() {
        return bangBang;
    }

    /** Power sent this loop, -1..1 (bang-bang only). */
    public double getOutputPower() {
        return outputPower;
    }

    /** Full power this loop: far below target. */
    public boolean isFullPower() {
        return fullPower;
    }

    /** Right only, average of both, or on mismatch the one closer to target. */
    public double getRPM() {
        if (!hasLeft) return getRightRPM();
        double left = getLeftRPM();
        double right = getRightRPM();
        if (encoderMismatch && targetRPM > 0) {
            return Math.abs(left - targetRPM) < Math.abs(right - targetRPM) ? left : right;
        }
        return (left + right) / 2.0;
    }

    /** Smoothed; 0 before the first loop or when off. */
    public double getLeftRPM() {
        return Double.isNaN(leftRPM) ? 0.0 : leftRPM;
    }

    public boolean hasLeftMotor() {
        return hasLeft;
    }

    /** Smoothed; 0 before the first loop. */
    public double getRightRPM() {
        return Double.isNaN(rightRPM) ? 0.0 : rightRPM;
    }

    /** L/R differ by more than ShooterMismatchRPM. */
    public boolean hasEncoderMismatch() {
        return encoderMismatch;
    }

    /** Every motor within tolerance and no mismatch. */
    public boolean atSpeed() {
        return targetRPM > 0
                && !encoderMismatch
                && (!hasLeft || Math.abs(getLeftRPM() - targetRPM) < SubsystemConstants.RPMTolerance)
                && Math.abs(getRightRPM() - targetRPM) < SubsystemConstants.RPMTolerance;
    }

    // ----- battery -----

    /** Smoothed, cached (no hub read). 0 = no reading. */
    public double getBatteryVoltage() {
        return Double.isNaN(batteryVolts) ? 0.0 : batteryVolts;
    }

    /** TunedBatteryVolts / battery, clipped; 1 when off or no reading. Used for PIDF + TeleOp feed. */
    public double getVoltageScale() {
        if (!SubsystemConstants.VoltageCompensation || Double.isNaN(batteryVolts)) return 1.0;
        return Range.clip(SubsystemConstants.TunedBatteryVolts / batteryVolts, MIN_SCALE, MAX_SCALE);
    }

    // ----- units: real 1:1 ticks/rev, not motor.getMotorType() -----

    private double rpmToTps(double rpm) {
        return rpm * SubsystemConstants.ShooterTicksPerRev / 60.0;
    }

    private double tpsToRpm(double tps) {
        return tps * 60.0 / SubsystemConstants.ShooterTicksPerRev;
    }
}
