package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.Robot;
import frc.robot.LimelightHelpers.IMUData;
import frc.robot.LimelightHelpers.RawTarget;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.lang.reflect.Field;
import java.time.OffsetDateTime;

import javax.sql.rowset.spi.XmlReader;
import javax.xml.xpath.XPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.NetworkTable;

import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.math.geometry.Translation2d;

public class Limelight extends SubsystemBase {

    NetworkTable table = NetworkTableInstance.getDefault().getTable("limelight");//設定LimeLight的子系统

    private boolean tags = true;//判別是否偵測到AprilTag
    private double aprilTagID;

    private Field2d field = new Field2d();//宣告場地圖

    public Limelight() {
        SmartDashboard.putData("Field",field);
    }

    public double getaprilTagID() {
        aprilTagID = LimelightHelpers.getFiducialID("limelight");//取得LimeLight的AprilTagID
        return aprilTagID;
    }
    public Pose2d getPose2d() {
        if (getaprilTagID() != -1) {//判斷是否偵測到AprilTag
            return LimelightHelpers.getBotPose2d_wpiBlue("limelight");
        }
        else {
            return new Pose2d();
        }
    }    
    
    public boolean isWithinDistance(Pose2d targetPose, double targetDistance){
        Pose2d robotPose = getPose2d();

        double dx = targetPose.getX()-robotPose.getX();//計算機器與目標的距離
        double dy = targetPose.getY()-robotPose.getY();
        double distance = Math.sqrt(dx*dx+dy*dy);

        return distance <= targetDistance;//偵測小於等於目標距離時，回傳true
    }     
    

    @Override
    public void periodic() {
        Pose2d botPose = getPose2d();

        SmartDashboard.putNumber("Robot x",botPose.getX());
        SmartDashboard.putNumber("Robot y",botPose.getY());//顯示機器人位置
        SmartDashboard.putNumber("Robot angle",botPose.getRotation().getDegrees());

        getaprilTagID();//處理AprilTagID
        if (aprilTagID>0) {//偵測Limelight的判別式
            tags = true;
        }else{
            tags = false;
        }

        Pose2d botPose2d = getPose2d();//取得機器人的位置

        SmartDashboard.putNumber("April Tag ID", aprilTagID);//顯示LimeLightID
        SmartDashboard.putBoolean("Detected", tags);//顯示是否偵測到AprilTag
        
        field.setRobotPose(botPose2d);//顯示機器人在地圖上的位置
    }
}
