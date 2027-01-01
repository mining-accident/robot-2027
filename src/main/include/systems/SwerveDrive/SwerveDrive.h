#pragma once

#include <frc/estimator/SwerveDrivePoseEstimator.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/controller/PIDController.h>

#include <units/velocity.h>
#include <units/acceleration.h>
#include <units/angular_velocity.h>
#include <units/angular_acceleration.h>

#include "Robot.h"
#include "Constants.h"
#include "systems/SMSubsytemBase.h"
#include "systems/SwerveDrive/SwerveDriveIO.h"
#include "frc/Timer.h"

// SwerveDrive states
enum SwerveDriveStates {IDLE, TELEOP, WHEEL_LOCK, DRIVE_TO_POSE, ORBIT_POSE, X_HOLD, X_HEAD_HOLD, Y_HOLD, Y_HEAD_HOLD, HEAD_HOLD, POSE_HOLD};

class SwerveDrive : public SMSubSystemBase <SwerveDriveStates> {
public:
    // Singleton pattern getInstance
    static SwerveDrive &GetInstance() {
        static SwerveDrive instance;
        return instance;
    }

    // Periodic functions
    void handleStateTransition(Robot::Mode mode, double t) override;
    void applyStates(Robot::Mode mode, double t) override;
    void logSubsystem(Robot::Mode mode, double t) override;

    // Velocity and acceleration limit setters
    void SetMaxVel(units::meters_per_second_t maxVel);
    void SetMaxAngVel(units::radians_per_second_t maxAngVel);
    void SetMaxAccel(units::meters_per_second_squared_t maxAccel);
    void SetMaxAngAccel(units::radians_per_second_squared_t maxAngAccel);

    // Robot CG setter
    void SetRobotCG(frc::Translation3d cgLocation);

    // Pose setters
    void SetStartPose(frc::Pose2d startPose);
    void SetEndPose(frc::Pose2d endPose);
    void SetNextPose(frc::Pose2d nextPose);
    void SetCenterPose(frc::Pose2d centerPose);
    void SetHoldPose(frc::Pose2d holdPose);

    // Drivetrain Requests
    void TeleopDriveRequest(double vx, double vy, double omega);
    void TeleopHoldXRequest(double vx, double vy, double omega, frc::Pose2d holdPose);
    void TeleopHoldYRequest(double vx, double vy, double omega, frc::Pose2d holdPose);
    void TeleopHoldHeadRequest(double vx, double vy, double omega, frc::Pose2d holdPose);

    void DriveToPoseRequest(
        frc::Pose2d startPose, 
        frc::Pose2d endPose, 
        frc::Pose2d nextPose, 
        units::meter_t distThreshold, 
        units::radian_t angleThreshold, 
        bool persistVelCommand);

    void OrbitPoseRequest(
        frc::Pose2d centerPose, 
        frc::Pose2d startPose, 
        frc::Pose2d endPose, 
        units::meter_t distThreshold, 
        units::radian_t angleThreshold, 
        bool persistVelCommand);

    frc::ChassisSpeeds DriveToPoseDesiredVel();
    frc::ChassisSpeeds OrbitPoseDesiredVel();
    bool AtPoseSetpoint(units::meter_t posTol = -1_m);
    bool AtHeadingSetpoint(units::radian_t rotTol = -1_rad);
    bool PathComplete();

    // Pose getters and setters
    frc::ChassisSpeeds GetVelocity2d();
    frc::Pose2d GetPose2d();
    void ResetPose(frc::Pose2d pose);
    void VisionUpdate(frc::Pose2d pose, units::second_t timestamp);

    // Utility functions
    double NormalizeAngle(double angle);

private:
    // Module positions
    frc::Translation2d m_fl = frc::Translation2d{Constants::kWheelBaseLength / 2, Constants::kWheelBaseWidth / 2};
    frc::Translation2d m_fr = frc::Translation2d{Constants::kWheelBaseLength / 2, -Constants::kWheelBaseWidth / 2};
    frc::Translation2d m_bl = frc::Translation2d{-Constants::kWheelBaseLength / 2, Constants::kWheelBaseWidth / 2};
    frc::Translation2d m_br = frc::Translation2d{-Constants::kWheelBaseLength / 2, -Constants::kWheelBaseWidth / 2};

    // Robot CG position
    frc::Translation3d m_robotCG = frc::Translation3d{0_m, 0_m, 0.3_m};

    // The kinematics class is what we use to convert between global velocities and wheel velocities.
    frc::SwerveDriveKinematics<4> m_kinematics;

    // IO
    SwerveDriveIO IO;

    // The pose estimator keeps track of the robot's position on the field.
    frc::SwerveDrivePoseEstimator<4> m_poseEstimator;

    // These are the target velocities that are set using DriveVelocity()
    // Vx is forward in % output, Vy is left in % output, and W is the rotational velocity in % output
    units::meters_per_second_t m_vx, m_vy;
    units::radians_per_second_t m_w;

    // Drivetrain velocity and acceleration Limits
    units::meters_per_second_t m_maxVel;
    units::meters_per_second_squared_t m_maxAccel;

    units::radians_per_second_t m_maxAngVel;
    units::radians_per_second_squared_t m_maxAngAccel;

    frc::ChassisSpeeds m_lastSpeeds;

    // translation and heading PID controllers
    frc::PIDController m_xController{Constants::kPathFollowingkP, Constants::kPathFollowingkI, Constants::kPathFollowingkD, Constants::kDt};
    frc::PIDController m_yController{Constants::kPathFollowingkP, Constants::kPathFollowingkI, Constants::kPathFollowingkD, Constants::kDt};
    frc::PIDController m_thetaController{Constants::kPathFollowingAnglekP, Constants::kPathFollowingAnglekI, Constants::kPathFollowingAnglekD, Constants::kDt};

    // P2P Path follower
    frc::Pose2d m_startPose;
    frc::Pose2d m_endPose;
    frc::Pose2d m_nextPose;
    frc::Pose2d m_centerPose;

    units::meter_t m_endPositionTol;
    units::radian_t m_endHeadingTol;

    bool m_persistVel;
    bool m_atPositionSetpoint;

    frc::Pose2d m_holdPose;
    frc::Timer holdHeadingTimer;
    //frc::Timer brakeTimer;

    // Singleton private constructor
    SwerveDrive();
};