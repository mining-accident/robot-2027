#pragma once

#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/velocity.h>
#include <units/charge.h>

#include <frc/geometry/Transform3d.h>

// Fix for windows compiler issue
#include <numbers>
#ifndef M_PI
# define M_PI std::numbers::pi
#endif

class Constants {
public:
    // Global constants ------------------------------------------------------
    static constexpr int kLoopFrequency = 200; // Hz
    static constexpr units::second_t kDt = 1_s/kLoopFrequency; // Seconds

    // Drivetrain Constants ------------------------------------------------------
    // CAN IDs
    static constexpr int kPigeonCanId = 13;

    static constexpr int kFlSteeringMotorId = 6;
    static constexpr int kFrSteeringMotorId = 5;
    static constexpr int kBlSteeringMotorId = 7;
    static constexpr int kBrSteeringMotorId = 8;

    static constexpr int kFlDriveMotorId = 2;
    static constexpr int kFrDriveMotorId = 1;
    static constexpr int kBlDriveMotorId = 3;
    static constexpr int kBrDriveMotorId = 4;

    static constexpr int kFlEncoderId = 10;
    static constexpr int kFrEncoderId = 9;
    static constexpr int kBlEncoderId = 11;
    static constexpr int kBrEncoderId = 12;

    // Mechanical constants
    static constexpr units::meter_t kRobotWidth = 28.625_in;
    static constexpr units::meter_t kRobotLength = 40.0_in;
    static constexpr units::meter_t kBumperLength = 3.75_in;

    static constexpr units::meter_t kWheelBaseWidth = 26.75_in; //left to right
    static constexpr units::meter_t kWheelBaseLength = 15.75_in; //front to back

    static constexpr units::meter_t kWheelRadius = 3.875_in / 2;
    static constexpr double kDriveGearRatio = 1.0 / 6.75;
    static constexpr auto kDriveConFactor = 2 * M_PI * kWheelRadius * kDriveGearRatio / 1_tr; // motor turns to linear distance (m)
    static constexpr auto kDriveVelLimit = 100_tps * kDriveGearRatio * (2 * M_PI * kWheelRadius / 1_tr);

    // Steering motor constants
    static constexpr units::turn_t kEncoderOffsets[] = {-0.149658203125_tr, -0.23193359375_tr, -0.056640625_tr, -0.26904296875_tr}; // (fl, fr, bl, br)
    static constexpr double kSteeringMotorkS = 0.0;
    static constexpr double kSteeringMotorkV = 0.0;
    static constexpr double kSteeringMotorkP = 30.0;
    static constexpr double kSteeringMotorkI = 0.0;
    static constexpr double kSteeringMotorkD = 0.0;
    static constexpr units::ampere_t kSteeringCurrentLimitStator = 30_A; // Amps

    // Drive motor constants
    static constexpr double kDriveMotorkS = 0.0;
    static constexpr double kDriveMotorkV = 0.0;
    static constexpr double kDriveMotorkP = 0.0;
    static constexpr double kDriveMotorkI = 0.0;
    static constexpr double kDriveMotorkD = 0.0;
    static constexpr units::ampere_t kDriveCurrentLimitStator = 60_A; // Amps

    // Velocity and acceleration limits
    static constexpr auto kDriveMaxVel = 4.5_mps;
    static constexpr auto kDriveMaxAccel = 10_mps / 1_s;

    static constexpr auto kDriveMaxAngVel = 5_rad_per_s;
    static constexpr auto kDriveMaxAngAccel = 25_rad_per_s / 1_s;

    // Path following constants
    static constexpr double kPathFollowingkP = 6.0;
    static constexpr double kPathFollowingkI = 0.0;
    static constexpr double kPathFollowingkD = 0.0;

    static constexpr double kPathFollowingAnglekP = 3.0;
    static constexpr double kPathFollowingAnglekI = 0.0;
    static constexpr double kPathFollowingAnglekD = 0.0;

    static constexpr double kPathFollowingDefTol = 0.2;
    static constexpr double kPathFollowingDefAngTol = 3;
    static constexpr double kPathFollowingDefVelTol = 0.1;

    // Driver / Operator constants ------------------------------------------------------
    // Controller IDs
    static constexpr int kDriverControllerId = 0;
    static constexpr int kOperatorControllerId = 1;

    // Driver constants
    static constexpr double kSlowMode = 0.3;
    static constexpr double kMediumMode = 0.5;
    static constexpr double kDriveControlMultipler = 4.65; // meters per second
    static constexpr double kDriveAngularControlMultiplier = 5.0; // radians per second

    // Vision ------------------------------------------------------
    // Camera transforms
    static constexpr frc::Transform3d kLeftCameraTransform{frc::Translation3d{-6.229_in, 12.941_in, 26.747_in}, frc::Rotation3d{0_rad, 0_rad, -35_deg}};
    static constexpr frc::Transform3d kRightCameraTransform{frc::Translation3d{-6.229_in, 10.058_in, 26.747_in}, frc::Rotation3d{0_rad, 0_rad, 35_deg}};
    static constexpr frc::Transform3d kBackLeftCameraTransform{frc::Translation3d{-8.707_in, 13.228_in, 22.794_in}, frc::Rotation3d{0_rad, 0_rad, -145_deg}};
    static constexpr frc::Transform3d kBackRightCameraTransform{frc::Translation3d{-8.707_in, 9.772_in, 22.794_in}, frc::Rotation3d{0_rad, 0_rad, 145_deg}};

    // Example Subsystem1 ------------------------------------------------------
    // Use static constexpr <type> kExampleConstant = value; to define constants
    // Use C++ units library where ever possible to minimize conversion errors
    // Break up constants by subsystem and by function within subsystem (e.g., group canIDs together, PID gains together etc.)
};