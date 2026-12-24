package org.firstinspires.ftc.teamcode.teleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commands.IntakeFollowPower;
import org.firstinspires.ftc.teamcode.commands.ShooterFollowRPM;
import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystems.HoodSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import dev.nextftc.core.commands.utility.LambdaCommand;
import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/*
 * Test for the Theseus-style shooter (no blocking): the hood follows the distance table all the time, fire = feed.
 * @Disabled until the hood is on the robot: it moves the "blocker" servo port with placeholder positions.
 * Tunes the table: type SampleDistanceIn in Dashboard, trim until it scores, write down launch deg + RPM.
 *
 * Gamepad 1:
 *   L2 (hold)            spin up
 *   R2 (hold)            fire (spins up too)
 *   D-pad up / down      RPM trim
 *   D-pad right / left   hood trim, right = flatter
 */
@TeleOp(name = "Hood sample")
@Disabled
public class HoodSample extends NextFTCOpMode {
    private static final double TRIGGER_THRESHOLD = 0.5;

    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private HoodSubsystem hood;

    private double rpmTrim = 0.0;
    private double hoodTrimDeg = 0.0;
    private boolean feeding = false;

    @Override
    public void onInit() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        hood = new HoodSubsystem(hardwareMap);

        shooter.initialize();
        intake.initialize();
        hood.initialize();

        addComponents(
                new SubsystemComponent(shooter, intake, hood),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE);
    }

    @Override
    public void onStartButtonPressed() {
        shooter.setDefaultCommand(new ShooterFollowRPM(shooter,
                () -> spinHeld() || fireHeld() ? targetRPM() : 0.0));

        // always aimed, so it is already there when you fire
        hood.setDefaultCommand(new LambdaCommand()
                .setUpdate(() -> hood.setHoodDeg(hoodDeg()))
                .setIsDone(() -> false)
                .requires(hood));

        intake.setDefaultCommand(new IntakeFollowPower(intake,
                () -> feeding ? SubsystemConstants.SlowIntakeLeftPower * shooter.getVoltageScale() : 0.0,
                () -> feeding ? SubsystemConstants.SlowIntakePower * shooter.getVoltageScale() : 0.0));

        Gamepads.gamepad1().dpadUp().whenBecomesTrue(() -> rpmTrim += SubsystemConstants.RPMStep);
        Gamepads.gamepad1().dpadDown().whenBecomesTrue(() -> rpmTrim -= SubsystemConstants.RPMStep);
        Gamepads.gamepad1().dpadRight().whenBecomesTrue(() -> hoodTrimDeg += HoodConstants.HoodTrimStep);
        Gamepads.gamepad1().dpadLeft().whenBecomesTrue(() -> hoodTrimDeg -= HoodConstants.HoodTrimStep);
    }

    @Override
    public void onUpdate() {
        // Start at speed, then keep going: each ball slows the wheel a little,
        // and stopping there would break up the volley
        feeding = fireHeld() && (feeding || shooter.atSpeed());

        telemetry.addData("State", feeding ? "FEEDING" : fireHeld() ? "WAITING FOR SPEED" : spinHeld() ? "SPIN UP" : "IDLE");
        telemetry.addData("RPM", "%.0f / %.0f  %s", shooter.getRPM(), shooter.getTargetRPM(),
                shooter.atSpeed() ? "at speed" : "");
        telemetry.addData("Distance", "%.1f in", HoodConstants.SampleDistanceIn);
        telemetry.addData("Table row", "launch %.1f deg, %.0f RPM", HoodConstants.HoodUpLaunchDeg - hoodDeg(), targetRPM());
        telemetry.addData("Trim", "hood %+.1f deg, %+.0f RPM", hoodTrimDeg, rpmTrim);
        telemetry.addData("Hood", "%.1f deg, servo %.3f", hood.getHoodDeg(), hood.getServoPos());
        telemetry.update();
    }

    /** Table + trim. In TeleOp, use shotDistanceIn() instead of SampleDistanceIn. */
    private double hoodDeg() {
        double deg = HoodSubsystem.tableHoodDeg(HoodConstants.SampleDistanceIn) + hoodTrimDeg;
        return Range.clip(deg, 0.0, HoodConstants.HoodMaxDeg);   // so telemetry shows what the hood really does
    }

    /** Table + trim. */
    private double targetRPM() {
        return HoodSubsystem.tableRPM(HoodConstants.SampleDistanceIn) + rpmTrim;
    }

    private boolean spinHeld() {
        return gamepad1.left_trigger > TRIGGER_THRESHOLD;
    }

    private boolean fireHeld() {
        return gamepad1.right_trigger > TRIGGER_THRESHOLD;
    }
}
