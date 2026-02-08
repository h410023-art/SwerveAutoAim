package frc.robot.commands;

import java.lang.module.ModuleDescriptor.Requires;
import java.net.Authenticator.RequestorType;

import javax.lang.model.element.ModuleElement.RequiresDirective;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Limelight;
import frc.robot.LimelightHelpers;
import frc.robot.RobotContainer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;

public class AutoAimCommand extends Command {
   private final Limelight limelight;
   private final CommandSwerveDrivetrain drivetrain;
   private  Command autoCommand;

   public AutoAimCommand(Limelight limelight, CommandSwerveDrivetrain drivetrain){
    this.limelight = limelight;//存放limelight的子系统
    this.drivetrain = drivetrain;//存放drivetrain的子系统
    addRequirements(drivetrain);//添加drivetrain的子系统
   }

   @Override
   public void initialize(){
    Pose2d botPose = LimelightHelpers.getBotPose2d("limelight");//得知機器人位置

    if(botPose != null){
        autoCommand = AutoBuilder.pathfindToPose(
            botPose,
            new PathConstraints(3.0, 2.0, Math.PI, Math.PI)
        );
        autoCommand.schedule();//使機器運行到目標位置
     }
   }
   
   @Override
   public boolean isFinished(){
    return autoCommand == null || autoCommand.isFinished();//結束AutoAimCommand
   }
}