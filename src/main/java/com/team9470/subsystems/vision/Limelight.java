package com.team9470.subsystems.vision;

import static edu.wpi.first.units.Units.Degrees;

import com.team9470.subsystems.swerve.Swerve;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Limelight extends SubsystemBase{
    boolean doRejectUpdate;
    public Pose2d pose = new Pose2d();
    boolean resetPose = false;
    public Limelight(){
        
    }

    @Override
    public void periodic(){
        doRejectUpdate = false;
    LimelightHelpers.PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue("limelight");
        SmartDashboard.putBoolean("Pose/resetPose", resetPose);
        if(mt1.tagCount == 1 && mt1.rawFiducials.length == 1)
        {
            if(mt1.rawFiducials[0].ambiguity > .7)
            {
            doRejectUpdate = true;
            }
            if(mt1.rawFiducials[0].distToCamera > 3)
            {
            doRejectUpdate = true;
            }
        }
        if(mt1.tagCount == 0)
        {
            doRejectUpdate = true;
        }

        if(!doRejectUpdate)
        {
            pose = mt1.pose;
        SmartDashboard.putNumber("Pose/x", mt1.pose.getX());
        SmartDashboard.putNumber("Pose/y", mt1.pose.getY());
        SmartDashboard.putNumber("Pose/Heading", mt1.pose.getRotation().getRadians());
        SmartDashboard.putNumber("Pose/time", mt1.timestampSeconds);
            Swerve.getInstance().setVisionMeasurementStdDevs(VecBuilder.fill(.5,.5,9999999));
            Swerve.getInstance().addVisionMeasurement(
                mt1.pose,
                mt1.timestampSeconds);
        if(resetPose){
            resetPose = false;
            Swerve.getInstance().resetPose(new Pose2d(new Translation2d(mt1.pose.getX(), mt1.pose.getY()),new Rotation2d(Degrees.of( mt1.pose.getRotation().getDegrees() +  90))));
        }
        }
    }
    public Pose2d getPose2d(){
        return pose;
    }
    public void resetPose(){
        resetPose = true;
    }
}
