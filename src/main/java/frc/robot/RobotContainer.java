package frc.robot;

import static edu.wpi.first.units.Units.*;

import java.io.ObjectInputStream.GetField;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.mechanisms.swerve.LegacySwerveRequest.SwerveDriveBrake;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.commands.AutoAimCommand;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Limelight;
import frc.robot.generated.TunerConstants;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;

public class RobotContainer {
    private final Limelight limelight = new Limelight();//建立Limelight
    private final XboxController xbox = new XboxController(0);

    private double MaxSpeed = 0.3 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); //設定馬達最大速度
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); //設定旋轉最大速度

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()//建立場地坐標系
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) //設置搖桿死區
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);//OpenloopVoltage控制馬達 
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();//鎖住馬達
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();//讓輪子指向特定方向

    private final SendableChooser<Command>autoChooser;//選擇自動模式

    private final Telemetry logger = new Telemetry(MaxSpeed);//記錄底盤狀態

    private final CommandXboxController joystick = new CommandXboxController(0);
    
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();//建立底盤傳動Subsystem

    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser("Auto1");
        autoChooser.addOption(("RedMid"), AutoBuilder.buildAuto("Auto1"));

        SmartDashboard.putData("Auto Mode",autoChooser);

        configureBindings();//設定按鈕綁定

        FollowPathCommand.warmupCommand().schedule();//排程
    }

    

    private void configureBindings() {//綁定搖桿與Command
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) 
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) 
            )
        );

        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );//當機器人Disable時，馬達進入Idle狀態

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));//按下A鍵煞車
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));//按下B鍵，四輪子指向搖桿方向
        //測試底盤性能
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));//LeftBumper，重設場地座標

        drivetrain.registerTelemetry(logger::telemeterize);//持續記錄底盤狀態
        new JoystickButton(xbox,XboxController.Button.kX.value)
            .onTrue(new AutoAimCommand(limelight, drivetrain));//按下X鍵，啟動自瞄
    }

    public CommandSwerveDrivetrain getSwerve() {//提供底盤Subsystem
        return drivetrain;
    }

    public Command getAutonomousCommand() {//自主模式
       return autoChooser.getSelected();
    }
}
