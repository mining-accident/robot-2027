#pragma once

#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveDriveKinematics.h>

#include <Robot.h>
#include <Constants.h>

using namespace ctre::phoenix6;

class SwerveDriveIO {
public:
    // Constructor
    SwerveDriveIO(int gyroID, int flsteerID, int frsteerID, int blsteerID, int brsteerID, int fldriveID, int frdriveID, int bldriveID, int brdriveID, int flencID, int frencID, int blencID, int brencID);

    // Setters
    void SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states); // Default open loop control
    void SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states, bool closedLoop); // Optional closed loop control
    void SetCoast();
    void SetBrake();

    // Getters
    wpi::array<frc::SwerveModulePosition, 4> GetModulePositions();
    wpi::array<frc::SwerveModuleState ,4> GetModuleStates();
    frc::Rotation2d GetGyroRotation2d();

    // Logging
    wpi::array<bool, 4> ModulesConnected();
    wpi::array<units::ampere_t, 4> GetDriveCurrent();
    wpi::array<units::ampere_t, 4> GetSteerCurrent();
    wpi::array<units::fahrenheit_t, 4> GetDriveTemp();
    wpi::array<units::fahrenheit_t, 4> GetSteerTemp();

private:
    // The gyroscope keeps track of which direction the robot is facing.
    hardware::Pigeon2 m_gyro;

    // The steering motors turn the direction of the wheels on the swerve modules.
    hardware::TalonFX m_steeringMotors[4];
    hardware::TalonFX m_driveMotors[4];

    // These encoders keep track of the direction the swerve modules are pointing.
    hardware::CANcoder m_encoders[4];

    // Motor Configs
    configs::TalonFXConfiguration m_driveConfig{};
    configs::TalonFXConfiguration m_steerConfig{};
};