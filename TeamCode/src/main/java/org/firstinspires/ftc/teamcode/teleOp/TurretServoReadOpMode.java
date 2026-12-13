package org.firstinspires.ftc.teamcode.teleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/*
 * Turret servo positions (setPosition scale) from the feedback wires; never signals the servos
 * (a signaled Axon resists until power-cycled).
 *   pos = 0.5 + wrap(angle - center) / TurretServoRangeDeg
 * Calibrate: servo at 0.5, power-cycle, press X (left) / B (right), copy the center to SubsystemConstants.
 * Then point the turret straight forward by hand and copy TurretCenterPos / TurretRightTrim.
 */
@TeleOp(name = "Turret Servo Read (No Power)")
public class TurretServoReadOpMode extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        AnalogInput encoderTurretLeft = hardwareMap.get(AnalogInput.class, "turretEncoderL");
        AnalogInput encoderTurretRight = hardwareMap.get(AnalogInput.class, "turretEncoderR");

        // bulk reads, AUTO mode
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        telemetry.addLine("Reading only: no signal is sent to the turret servos");
        telemetry.addLine("Turn the servos by hand and watch the positions");
        telemetry.addLine("X: left servo is at 0.5 now   B: right servo is at 0.5 now");
        telemetry.update();

        waitForStart();

        boolean lastX = false;
        boolean lastB = false;

        while (opModeIsActive()) {
            // one read per loop, used everywhere below
            double leftVolts = encoderTurretLeft.getVoltage();
            double rightVolts = encoderTurretRight.getVoltage();
            double leftAngle = feedbackDeg(leftVolts, encoderTurretLeft.getMaxVoltage());
            double rightAngle = feedbackDeg(rightVolts, encoderTurretRight.getMaxVoltage());

            // X / B: that servo is at 0.5 now
            if (gamepad1.x && !lastX) SubsystemConstants.TurretLeftFeedbackCenterDeg = leftAngle;
            if (gamepad1.b && !lastB) SubsystemConstants.TurretRightFeedbackCenterDeg = rightAngle;
            lastX = gamepad1.x;
            lastB = gamepad1.b;

            double leftPos = servoPos(leftAngle,
                    SubsystemConstants.TurretLeftFeedbackCenterDeg, SubsystemConstants.TurretLeftFeedbackReversed);
            double rightPos = servoPos(rightAngle,
                    SubsystemConstants.TurretRightFeedbackCenterDeg, SubsystemConstants.TurretRightFeedbackReversed);

            telemetry.addLine("--- Servo position (0 to 1) ---");
            telemetry.addData("Left", "%.4f", leftPos);
            telemetry.addData("Right", "%.4f", rightPos);

            telemetry.addLine();
            telemetry.addLine("--- Turret straight forward? Copy to SubsystemConstants ---");
            telemetry.addData("TurretCenterPos", "%.4f", leftPos);
            telemetry.addData("TurretRightTrim", "%.4f", rightPos - leftPos);

            telemetry.addLine();
            telemetry.addLine("--- Servo feedback ---");
            telemetry.addData("Left feedback", "%.1f deg (%.2fV)   center %.1f", leftAngle, leftVolts,
                    SubsystemConstants.TurretLeftFeedbackCenterDeg);
            telemetry.addData("Right feedback", "%.1f deg (%.2fV)   center %.1f", rightAngle, rightVolts,
                    SubsystemConstants.TurretRightFeedbackCenterDeg);
            telemetry.addLine("X: left servo is at 0.5 now   B: right servo is at 0.5 now");
            telemetry.update();
        }
    }

    /** Shaft angle, 0..360. */
    private static double feedbackDeg(double volts, double maxVolts) {
        return volts / maxVolts * 360.0;
    }

    /** Servo pos from the angle; outside 0..1 = past the travel. */
    private static double servoPos(double angle, double centerDeg, boolean reversed) {
        double fromCenter = TurretSubsystem.normalizeDeg(angle - centerDeg);
        if (reversed) fromCenter = -fromCenter;
        return 0.5 + fromCenter / SubsystemConstants.TurretServoRangeDeg;
    }
}
