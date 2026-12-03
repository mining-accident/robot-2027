#include "systems/SwerveDrive/SwerveDriveIO.h"

SwerveDriveIO::SwerveDriveIO() : 
    m_gyro{Constants::kPigeonCanId},
    m_steeringMotors{{Constants::kFlSteeringMotorId}, {Constants::kFrSteeringMotorId}, {Constants::kBlSteeringMotorId}, {Constants::kBrSteeringMotorId}},
    m_driveMotors{{Constants::kFlDriveMotorId}, {Constants::kFrDriveMotorId}, {Constants::kBlDriveMotorId}, {Constants::kBrDriveMotorId}},
    m_encoders{{Constants::kFlEncoderId}, {Constants::kFrEncoderId}, {Constants::kBlEncoderId}, {Constants::kBrEncoderId}}

{
    // Drive motor config
    m_driveConfig.CurrentLimits
        .WithStatorCurrentLimitEnable(true)
        .WithStatorCurrentLimit(Constants::kDriveCurrentLimitStator);

    m_driveConfig.Slot0
        .WithKP(Constants::kDriveMotorkP)
        .WithKI(Constants::kDriveMotorkI)
        .WithKD(Constants::kDriveMotorkD)
        .WithKS(Constants::kDriveMotorkS)
        .WithKV(Constants::kDriveMotorkV);

    // Steering motor config
    m_steerConfig.CurrentLimits
        .WithStatorCurrentLimitEnable(true)
        .WithStatorCurrentLimit(Constants::kSteeringCurrentLimitStator);

    m_steerConfig.Slot0
        .WithKP(Constants::kSteeringMotorkP)
        .WithKI(Constants::kSteeringMotorkI)
        .WithKD(Constants::kSteeringMotorkD)
        .WithKS(Constants::kSteeringMotorkS)
        .WithKV(Constants::kSteeringMotorkV);

    // Configure drivetrain hardware
    for (int i = 0; i < 4; i++) {
        bool inverted = true;

        if (i == 0 || i == 3) {
            inverted = false;
        };

        // Configure encoders
        m_encoders[i].GetConfigurator().Apply(configs::MagnetSensorConfigs{}
            .WithSensorDirection(signals::SensorDirectionValue::CounterClockwise_Positive)
            .WithMagnetOffset(Constants::kEncoderOffsets[i]));

        // Configure steering motors
        m_steeringMotors[i].GetConfigurator().Apply(configs::TalonFXConfiguration{}
            .WithSlot0(m_steerConfig.Slot0)
            .WithCurrentLimits(m_steerConfig.CurrentLimits)                                                                        
            .WithFeedback(configs::FeedbackConfigs{}.WithRemoteCANcoder(m_encoders[i]))                                                                        
            .WithMotorOutput(configs::MotorOutputConfigs{}.WithInverted(inverted)));

        // Set coast on steering motors
        m_steeringMotors[i].SetNeutralMode(signals::NeutralModeValue::Coast);

        // Configure Drive motors
        m_driveMotors[i].GetConfigurator().Apply(configs::TalonFXConfiguration{}
            .WithSlot0(m_driveConfig.Slot0)
            .WithCurrentLimits(m_driveConfig.CurrentLimits)                                                                    
            .WithMotorOutput(configs::MotorOutputConfigs{}.WithInverted(inverted)));
    }

    // Default to coast mode
    SetCoast();
};

// Set module states
void SwerveDriveIO::SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states) {
    // Iterate through modules
    for (int i = 0; i < 4; i++) {
        // Optimize module angle
        states[i].Optimize(m_encoders[i].GetPosition().GetValue());

        // Scale module speed based on angle
        states[i].CosineScale(m_encoders[i].GetPosition().GetValue());

        // Set outputs
        m_steeringMotors[i].SetControl(controls::PositionVoltage{states[i].angle.Radians()}.WithSlot(0));
        m_driveMotors[i].SetControl(controls::DutyCycleOut{states[i].speed / Constants::kDriveMaxVel});
    }
}

// Set module states
void SwerveDriveIO::SetModuleStates(wpi::array<frc::SwerveModuleState, 4> states, bool closedLoop) {
    // Iterate through modules
    for (int i = 0; i < 4; i++) {
        // Optimize module angle
        states[i].Optimize(m_encoders[i].GetPosition().GetValue());

        // Scale module speed based on angle
        states[i].CosineScale(m_encoders[i].GetPosition().GetValue());

        // Set outputs
        m_steeringMotors[i].SetControl(controls::PositionVoltage{states[i].angle.Radians()}.WithSlot(0));

        if (closedLoop) {
            // With closed loop control
            m_driveMotors[i].SetControl(controls::VelocityVoltage{states[i].speed / Constants::kDriveConFactor}.WithSlot(0));

        } else {
            // Wtih open loop control only
            m_driveMotors[i].SetControl(controls::DutyCycleOut{states[i].speed / Constants::kDriveMaxVel});
        }
    }
}

// Set coast mode on drive motors
void SwerveDriveIO::SetCoast() {
    for (int i = 0; i < 4; i++) {
        m_driveMotors[i].SetNeutralMode(signals::NeutralModeValue::Coast);
    }
}

// Set brake mode on drive motors
void SwerveDriveIO::SetBrake() {
    for (int i = 0; i < 4; i++) {
        m_driveMotors[i].SetNeutralMode(signals::NeutralModeValue::Brake);
    }
}

// Get module position
wpi::array<frc::SwerveModulePosition, 4> SwerveDriveIO::GetModulePositions() {
    wpi::array<frc::SwerveModulePosition, 4> modulePositions = {frc::SwerveModulePosition{}, frc::SwerveModulePosition{}, frc::SwerveModulePosition{}, frc::SwerveModulePosition{}};
    
    for (int i = 0; i < 4; i++) {
        modulePositions[i] = frc::SwerveModulePosition{
            m_driveMotors[i].GetPosition().GetValue() * Constants::kDriveConFactor, 
            frc::Rotation2d{m_encoders[i].GetPosition().GetValue()}
        };
    }

    return modulePositions;
}

// Get module state
wpi::array<frc::SwerveModuleState, 4> SwerveDriveIO::GetModuleStates() {
    wpi::array<frc::SwerveModuleState, 4> moduleStates = {frc::SwerveModuleState{}, frc::SwerveModuleState{}, frc::SwerveModuleState{}, frc::SwerveModuleState{}};

    for (int i = 0; i < 4; i++) {
        moduleStates[i] = frc::SwerveModuleState{
            m_driveMotors[i].GetVelocity().GetValue() * Constants::kDriveConFactor,
            frc::Rotation2d{m_encoders[i].GetPosition().GetValue()}
        };
    }

    return moduleStates;
}

// Get rotation2d from IMU
frc::Rotation2d SwerveDriveIO::GetGyroRotation2d() {
    return m_gyro.GetRotation2d();
}

wpi::array<bool, 4> SwerveDriveIO::ModulesConnected() {
    wpi::array<bool, 4> moduleStatus = {false, false, false, false};

    for (int i = 0; i < 4; i++) {
        moduleStatus[i] = m_driveMotors[i].IsConnected() && m_steeringMotors[i].IsConnected() && m_encoders[i].IsConnected();
    }

    return moduleStatus;
}

wpi::array<units::ampere_t, 4> SwerveDriveIO::GetDriveCurrent() {
    wpi::array<units::ampere_t, 4> driveCurrent = {0_A, 0_A, 0_A, 0_A};

    for (int i = 0; i < 4; i++) {
        driveCurrent[i] = m_driveMotors[i].GetSupplyCurrent().GetValue();
    }

    return driveCurrent;
}

wpi::array<units::ampere_t, 4> SwerveDriveIO::GetSteerCurrent() {
    wpi::array<units::ampere_t, 4> steeringCurrent = {0_A, 0_A, 0_A, 0_A};

    for (int i = 0; i < 4; i++) {
        steeringCurrent[i] = m_steeringMotors[i].GetSupplyCurrent().GetValue();
    }

    return steeringCurrent;
}

wpi::array<units::fahrenheit_t, 4> SwerveDriveIO::GetDriveTemp() {
    wpi::array<units::fahrenheit_t, 4> driveTemp = {0_degF, 0_degF, 0_degF, 0_degF};

    for (int i = 0; i < 4; i++) {
        driveTemp[i] = m_driveMotors[i].GetDeviceTemp().GetValue();
    }

    return driveTemp;
}

wpi::array<units::fahrenheit_t, 4> SwerveDriveIO::GetSteerTemp() {
    wpi::array<units::fahrenheit_t, 4> steeringTemp = {0_degF, 0_degF, 0_degF, 0_degF};

    for (int i = 0; i < 4; i++) {
        steeringTemp[i] = m_steeringMotors[i].GetDeviceTemp().GetValue();
    }

    return steeringTemp;
}