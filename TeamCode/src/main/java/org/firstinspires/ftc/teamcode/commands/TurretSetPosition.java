package org.firstinspires.ftc.teamcode.commands;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import dev.nextftc.core.commands.Command;

/**
 * Turret to a direction (deg from the robot's front), closest reachable way. Instant, for Auto.
 * Doesn't wait for arrival; in the blind spot it goes to the limit on its side.
 */
public class TurretSetPosition extends Command {
    private final TurretSubsystem turret;
    private final double directionDeg;

    public TurretSetPosition(TurretSubsystem turret, double directionDeg) {
        this.turret = turret;
        this.directionDeg = directionDeg;
        addRequirements(turret);
    }

    @Override
    public void start() {
        turret.setTargetDirection(directionDeg);
    }

    @Override
    public boolean isDone() {
        return true;
    }

    // no stop(): holds until the next command
}
