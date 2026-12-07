package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;
import dev.nextftc.core.components.SubsystemComponent;
import org.firstinspires.ftc.teamcode.swerve.SwerveDrivetrain;
import org.firstinspires.ftc.teamcode.commands.PIDToPosition;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.Rotation2d;

@Autonomous(name = "Forward 12 Inch Auto")
@Disabled
public class ForwardAuto extends NextFTCOpMode {
    private SwerveDrivetrain drivetrain;

    @Override
    public void onInit() {
        drivetrain = new SwerveDrivetrain(hardwareMap);
        drivetrain.initialize();
        
        addComponents(new SubsystemComponent(drivetrain), BulkReadComponent.INSTANCE);
        
        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        // 12 in forward (+X)
        double targetX = 12.0 * 0.0254; 
        Pose2d targetPose = new Pose2d(targetX, 0, new Rotation2d(0));

        new PIDToPosition(drivetrain, targetPose).schedule();
    }

    @Override
    public void onUpdate() {
        telemetry.addData("x pos", drivetrain.getPose().x);
    }
}
