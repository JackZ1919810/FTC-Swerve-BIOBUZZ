package org.firstinspires.ftc.teamcode.teleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.util.Range;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

import org.firstinspires.ftc.teamcode.commands.FlowerToggle;
import org.firstinspires.ftc.teamcode.commands.IntakeFollowPower;
import org.firstinspires.ftc.teamcode.commands.ShooterBlockerFollow;
import org.firstinspires.ftc.teamcode.commands.ShooterFollowRPM;
import org.firstinspires.ftc.teamcode.commands.SwerveDriveCommand;
import org.firstinspires.ftc.teamcode.commands.TurretAimAtGoal;
import org.firstinspires.ftc.teamcode.constants.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.constants.FieldConstants;
import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.util.FieldMath;
import org.firstinspires.ftc.teamcode.util.InterpolationTable;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.util.Translation2d;
import org.firstinspires.ftc.teamcode.util.UpCell;

/*
 * Controls (PS names, SDK in brackets)
 *
 * Gamepad 1, driver:
 *   Left stick          drive
 *   Right stick         turn
 *   R2 (hold)           X-lock
 *   Square [X]          field reset: parking-zone corner
 *   Circle [B]          field reset: other corner on our wall
 *   Cross [A]           flower toggle
 *   Triangle [Y]        forward = current facing (pose kept)
 *   Share [BACK]        field centric toggle
 *
 * Gamepad 2, operator:
 *   L2 (hold)           shooter; rumbles once per spin-up
 *   L1 (hold)           outtake, both motors (wins)
 *   R2 (hold)           full intake, left motor (wins over R1)
 *   R1 (hold)           shooter feed, both motors (left at SlowIntakeLeftPower)
 *   Triangle [Y] (hold) blocker open
 *   Square [X]          turret aim / center toggle
 *   D-pad left / right  upward CELL side (INIT too; again after every TIP)
 *   D-pad up / down     RPM step (table on: trim)
 *
 * RPM: table by CELL distance when ShooterUseTable and a distance exists, else d-pad
 */

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp")
public class TeleOp extends NextFTCOpMode {
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final int READY_RUMBLE_MS = 400;

    private SwerveDrivetrain drivetrain;
    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private TurretSubsystem turret;
    private FlowerIntakeSubsystem flower;
    private TurretAimAtGoal aimCommand;

    private boolean aimOn = false;         // false = centered
    private boolean redAlliance = true;    // from the last Auto
    private UpCell upCell = UpCell.UNKNOWN; // driver-set

    private boolean fieldCentric = true;
    private double selectedRPM = SubsystemConstants.defaultRPM;   // d-pad, table off
    private double tableTrimRPM = 0.0;                            // d-pad, table on
    private boolean readyRumbleArmed = true;
    private long lastTelemetryNs = 0;

    @Override
    public void onInit() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        drivetrain = new SwerveDrivetrain(hardwareMap);

        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);

        // addComponents() in onInit is too late for NextFTC to call initialize()

        drivetrain.initialize();
        intake.initialize();
        shooter.initialize();

        turret = new TurretSubsystem(hardwareMap);
        turret.initialize();

        flower = new FlowerIntakeSubsystem(hardwareMap);
        flower.initialize();

        // pose from Auto (initialize() reset the OTOS)
        redAlliance = PoseStorage.isRed();
        if (PoseStorage.hasPose()) {
            drivetrain.setPose(PoseStorage.take());
            drivetrain.setDriverForward(FieldConstants.driverForward(redAlliance));
        }

        addComponents(
                new SubsystemComponent(drivetrain, intake, shooter, turret, flower),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );

        // CELL pick works in INIT (variable only)
        Gamepads.gamepad2().dpadRight().whenBecomesTrue(() -> upCell = UpCell.onDriversSide(redAlliance, true));
        Gamepads.gamepad2().dpadLeft().whenBecomesTrue(() -> upCell = UpCell.onDriversSide(redAlliance, false));
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void onWaitForStart() {
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Upward CELL", upCell == UpCell.UNKNOWN ? "NOT SET: D-pad toward it" : upCell.name());
        telemetry.addData("Center / trim", "%.4f / %.4f", TurretSubsystem.centerPos(), TurretSubsystem.rightTrim());
        telemetry.addData("Reach", TurretSubsystem.reachStatus());
        telemetry.addData("OTOS I2C", drivetrain.getOtosBusSpeed());
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        // set at START: NextFTC runs them during INIT too

        drivetrain.setDefaultCommand(new SwerveDriveCommand(
                drivetrain,
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                () -> fieldCentric,
                () -> xLockHeld()
        ));

        intake.setDefaultCommand(new IntakeFollowPower(intake, () -> leftIntakePower(), () -> rightIntakePower()));

        shooter.setDefaultCommand(new ShooterFollowRPM(shooter,
                () -> shootHeld() ? shooterRPM() : 0.0));

        // scheduled, not default: no shooter requirement
        new ShooterBlockerFollow(shooter, () -> gateHeld()).schedule();

        aimCommand = new TurretAimAtGoal(turret, drivetrain, () -> aimOn, () -> redAlliance,
                () -> upCell);
        turret.setDefaultCommand(aimCommand);

        flower.setOpen(false);   // known state (silent during INIT)

        Gamepads.gamepad1().a().whenBecomesTrue(new FlowerToggle(flower));
        Gamepads.gamepad2().dpadUp().whenBecomesTrue(() -> changeRPM(+SubsystemConstants.RPMStep));
        Gamepads.gamepad2().dpadDown().whenBecomesTrue(() -> changeRPM(-SubsystemConstants.RPMStep));
        Gamepads.gamepad1().y().whenBecomesTrue(() -> drivetrain.resetDriverForward());
        Gamepads.gamepad2().x().whenBecomesTrue(() -> aimOn = !aimOn);
        Gamepads.gamepad1().x().whenBecomesTrue(() -> fieldReset(FieldConstants.teleResetPose(redAlliance)));
        Gamepads.gamepad1().b().whenBecomesTrue(() -> fieldReset(FieldConstants.teleResetPoseCircle(redAlliance)));
        Gamepads.gamepad1().back().whenBecomesTrue(() -> fieldCentric = !fieldCentric);
    }

    @Override
    public void onUpdate() {
        updateReadyRumble();

        // ~30 formatted lines to the DS and Dashboard is slow on the hub, and the DS only shows them
        // every 250 ms anyway: build them every TELEMETRY_PERIOD_MS, not every loop
        long now = System.nanoTime();
        if (now - lastTelemetryNs < DrivetrainConstants.TELEMETRY_PERIOD_MS * 1e6) return;
        lastTelemetryNs = now;

        double loopMs = drivetrain.getLoopMs();
        telemetry.addData("Loop", "%.1f ms  (%.0f Hz)", loopMs, 1000.0 / loopMs);
        Pose2d pose = drivetrain.getPose();
        telemetry.addData("X", "%.2f in", pose.getXInches());
        telemetry.addData("Y", "%.2f in", pose.getYInches());
        telemetry.addData("Heading", "%.2f deg", pose.getHeading().getDegrees());
        telemetry.addData("Drive Mode", (fieldCentric ? "Field Centric" : "Robot Centric")
                + (xLockHeld() ? "  [X-LOCK]" : ""));

        telemetry.addLine();
        telemetry.addLine("--- Turret aim ---");
        telemetry.addData("Turret", aimOn ? "AIM ENABLED" : "CENTERED + DISABLED (gamepad 2 Square to aim)");
        telemetry.addData("Aim", aimCommand == null ? "OFF" : aimCommand.getStatus());
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Target", aimCommand == null ? "-" : aimCommand.getTarget());
        telemetry.addData("Approach", "%.0f deg (max %.0f)",
                aimCommand == null ? Double.NaN : aimCommand.getApproachDeg(), FieldConstants.MaxApproachDeg);
        telemetry.addData("Shot distance", "%.1f in  (for the RPM table)", shotDistanceIn());
        telemetry.addData("Aim angle", "%.1f deg", aimCommand == null ? Double.NaN : aimCommand.getAimDeg());
        telemetry.addData("Turret target", "%.1f deg", turret.getTargetDeg());

        telemetry.addLine();
        telemetry.addLine("--- Shooter ---");
        telemetry.addData("State", shootHeld() ? "SHOOTING" : "IDLE");
        telemetry.addData("RPM source", rpmSource());
        telemetry.addData("Selected RPM", "%.0f  (max %.0f)", selectedRPM, shooter.getMaxRPM());
        telemetry.addData("Target RPM", "%.0f", shooter.getTargetRPM());
        telemetry.addData("Actual RPM", "%.0f", shooter.getRPM());
        if (shooter.isBangBang()) {
            telemetry.addData("Shooter power", "%.2f%s", shooter.getOutputPower(), shooter.isFullPower() ? "  FULL (bang-bang)" : "");
        }
        if (shooter.hasLeftMotor()) {   // two-motor only
            telemetry.addData("Actual Left RPM", "%.0f", shooter.getLeftRPM());
            telemetry.addData("Actual Right RPM", "%.0f", shooter.getRightRPM());
            telemetry.addData("Encoders", shooter.hasEncoderMismatch() ? "MISMATCH: check cables / directions" : "OK");
        }
        telemetry.addData("Battery (V)", "%.2f", shooter.getBatteryVoltage());
        telemetry.addData("Voltage scale", "x%.3f  (tuned at %.1f V%s)", shooter.getVoltageScale(),
                SubsystemConstants.TunedBatteryVolts, SubsystemConstants.VoltageCompensation ? "" : ", OFF");
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.addData("Blocker", shooter.isBlockerOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Feeding", feedHeld());

        telemetry.addLine();
        telemetry.addLine("--- Intake / Indexer ---");
        telemetry.addData("Intake power", "L %.2f  R %.2f", intake.getLeftPower(), intake.getRightPower());
        telemetry.addData("Flower", flower.isOpen() ? "OPEN" : "CLOSED");

        telemetry.update();
    }

    /** Square / Circle: robot is at `pose`. */
    private void fieldReset(Pose2d pose) {
        drivetrain.setPose(pose);
        drivetrain.setDriverForward(FieldConstants.driverForward(redAlliance));   // old forward was in the old frame
    }

    // ----- buttons -----

    private boolean xLockHeld() {
        return gamepad1.right_trigger > TRIGGER_THRESHOLD;
    }

    private boolean intakeHeld() {
        return gamepad2.right_trigger > TRIGGER_THRESHOLD;
    }

    private boolean outtakeHeld() {
        return gamepad2.left_bumper;
    }

    private boolean feedHeld() {
        return gamepad2.right_bumper;
    }

    /** Left motor. Outtake > intake > feed. */
    private double leftIntakePower() {
        if (outtakeHeld()) return SubsystemConstants.OuttakePower;
        if (intakeHeld()) return SubsystemConstants.IntakePower;
        if (feedHeld()) return SubsystemConstants.SlowIntakeLeftPower * shooter.getVoltageScale();   // voltage-scaled
        return 0.0;
    }

    /** Right motor. Same priority; off for R2 (left-only intake). */
    private double rightIntakePower() {
        if (outtakeHeld()) return SubsystemConstants.OuttakePower;
        if (intakeHeld()) return 0.0;
        if (feedHeld()) return SubsystemConstants.SlowIntakePower * shooter.getVoltageScale();   // voltage-scaled
        return 0.0;
    }

    private boolean shootHeld() {
        return gamepad2.left_trigger > TRIGGER_THRESHOLD;
    }

    private boolean gateHeld(){
        return gamepad2.y;
    }

    /** Rumble once per spin-up; re-armed when the shooter stops. PS4/PS5 only. */
    private void updateReadyRumble() {
        if (shooter.getTargetRPM() == 0) {
            readyRumbleArmed = true;
            return;
        }
        if (readyRumbleArmed && shooter.atSpeed()) {
            gamepad2.rumble(1.0, 1.0, READY_RUMBLE_MS);
            readyRumbleArmed = false;
        }
    }

    /** Table on: trim. Off: selected RPM. */
    private void changeRPM(double delta) {
        if (SubsystemConstants.ShooterUseTable) {
            tableTrimRPM += delta;   // shooter clips the total
            return;
        }
        double min = SubsystemConstants.MinRPM;
        double max = Math.max(min, shooter.getMaxRPM());   // Range.clip needs min <= max
        selectedRPM = Range.clip(selectedRPM + delta, min, max);
    }

    // ----- RPM table -----

    /** Pivot-to-CELL floor distance (in); NaN without a pose or CELL. */
    private double shotDistanceIn() {
        if (!drivetrain.isPoseKnown() || upCell == UpCell.UNKNOWN) return Double.NaN;
        Translation2d pivot = FieldMath.turretPivot(drivetrain.getPose(),
                FieldConstants.TurretPivotForwardIn * Pose2d.METERS_PER_INCH,
                FieldConstants.TurretPivotLeftIn * Pose2d.METERS_PER_INCH);
        Translation2d cell = FieldConstants.cell(redAlliance, upCell == UpCell.AUDIENCE);
        return pivot.getDistance(cell) / Pose2d.METERS_PER_INCH;
    }

    /** NaN if off, invalid or no distance. */
    private double tableRPM() {
        if (!SubsystemConstants.ShooterUseTable) return Double.NaN;
        return InterpolationTable.interpolate(
                SubsystemConstants.ShooterTableDistIn, SubsystemConstants.ShooterTableRPM, shotDistanceIn());
    }

    /** Table + trim, else d-pad RPM. */
    private double shooterRPM() {
        double table = tableRPM();
        return Double.isNaN(table) ? selectedRPM : table + tableTrimRPM;
    }

    private String rpmSource() {
        if (!SubsystemConstants.ShooterUseTable) return "D-PAD";
        if (!InterpolationTable.isValid(SubsystemConstants.ShooterTableDistIn, SubsystemConstants.ShooterTableRPM)) {
            return "D-PAD (table has a typo: distances must go up, same count as RPMs)";
        }
        if (Double.isNaN(shotDistanceIn())) return "D-PAD (table on, but no distance: need pose + CELL)";
        return String.format("TABLE %.0f  (trim %+.0f)", tableRPM(), tableTrimRPM);
    }
}
