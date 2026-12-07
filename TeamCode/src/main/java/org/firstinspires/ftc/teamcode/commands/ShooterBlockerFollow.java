package org.firstinspires.ftc.teamcode.commands;

import java.util.function.BooleanSupplier;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * Blocker open while the supplier is true. Never ends; use schedule().
 * No requirement on purpose: runs beside ShooterFollowRPM.
 */
public class ShooterBlockerFollow extends Command {
    private final ShooterSubsystem shooter;
    private final BooleanSupplier open;

    public ShooterBlockerFollow(ShooterSubsystem shooter, BooleanSupplier open) {
        this.shooter = shooter;
        this.open = open;
    }

    @Override
    public void update() {
        shooter.setServoPos(open.getAsBoolean());
    }

    @Override
    public boolean isDone() {
        return false;
    }

    @Override
    public void stop(boolean interrupted) {
        shooter.setServoPos(false);
    }
}
