package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/** Shooter feed: left SlowIntakeLeftPower, right SlowIntakePower, both x voltage scale. Never ends; stops on end. */
public class IntakeFeed extends Command {
    private final IntakeSubsystem intake;
    private final DoubleSupplier voltageScale;

    public IntakeFeed(IntakeSubsystem intake, DoubleSupplier voltageScale) {
        this.intake = intake;
        this.voltageScale = voltageScale;
        addRequirements(intake);
    }

    @Override
    public void update() {
        double scale = voltageScale.getAsDouble();
        intake.setPowers(SubsystemConstants.SlowIntakeLeftPower * scale, SubsystemConstants.SlowIntakePower * scale);
    }

    @Override
    public boolean isDone() {
        return false;
    }

    @Override
    public void stop(boolean interrupted) {
        intake.stop();
    }
}
