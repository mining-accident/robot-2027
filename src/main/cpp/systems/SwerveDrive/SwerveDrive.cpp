#include <systems/SwerveDrive/SwerveDrive.h>
#include <iostream>

// Constructor
SwerveDrive::SwerveDrive() : 
    m_kinematics{m_fl, m_fr, m_bl, m_br},
    IO{Constants::kPigeonCanId, 
        Constants::kFlSteeringMotorId, Constants::kFrSteeringMotorId, Constants::kBlSteeringMotorId, Constants::kBrSteeringMotorId, 
        Constants::kFlDriveMotorId, Constants::kFrDriveMotorId, Constants::kBlDriveMotorId, Constants::kBrDriveMotorId, 
        Constants::kFlEncoderId, Constants::kFrEncoderId, Constants::kBlEncoderId, Constants::kBrEncoderId},
    m_poseEstimator{m_kinematics, IO.GetGyroRotation2d(), IO.GetModulePositions(), frc::Pose2d{}},
    m_maxVel{Constants::kDriveMaxVel},
    m_maxAccel{Constants::kDriveMaxAccel},
    m_maxAngVel{Constants::kDriveMaxAngVel},
    m_maxAngAccel{Constants::kDriveMaxAngAccel}
{
    //TODO: finish constructor
}

// State transition handler
void SwerveDrive::handleStateTransition(Robot::Mode mode, double t) {
    // Start hold heading timer
    if (!holdHeadingTimer.IsRunning()) {
        holdHeadingTimer.Start();
    }

    double m_w_mag = std::abs(m_w.value());

    switch (m_currentState) {
        case SwerveDriveStates::TELEOP:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            //Internal transition
            if (m_w_mag <= 0.1 && holdHeadingTimer.Get() > 350_ms) {
                queueSystemState(SwerveDriveStates::HEAD_HOLD);

            } else if (m_w_mag > 0.1) {
                holdHeadingTimer.Reset();

            } else {
                m_holdPose = frc::Pose2d{GetPose2d()};
            }

            break;

        case SwerveDriveStates::WHEEL_LOCK:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
            }

            break;

        case SwerveDriveStates::DRIVE_TO_POSE:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transitions and guards
            if (AtPoseSetpoint() && AtHeadingSetpoint() && !m_persistVel) {
                // Queue pose hold if persist vel is false
                queueSystemState(SwerveDriveStates::POSE_HOLD);

            } else if (AtPoseSetpoint() && AtHeadingSetpoint() && m_persistVel) {
                // Queue idle if persist vel is true
                queueSystemState(SwerveDriveStates::IDLE);
            }

            break;

        case SwerveDriveStates::ORBIT_POSE:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transitions and guards
            if (AtPoseSetpoint() && AtHeadingSetpoint()) {
                // Queue IDLE if at setpoint
                queueSystemState(SwerveDriveStates::IDLE);
            }

            break;

        case SwerveDriveStates::POSE_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
            }

            break;

        case SwerveDriveStates::HEAD_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transition
            if (m_w_mag > 0.1 && m_desiredState == SwerveDriveStates::TELEOP) {
                holdHeadingTimer.Reset();
                queueSystemState(SwerveDriveStates::TELEOP);
            }

            break;

        case SwerveDriveStates::X_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transition
            
            if (m_w_mag <= 0.1 && holdHeadingTimer.Get() > 350_ms) {
                queueSystemState(SwerveDriveStates::X_HEAD_HOLD);

            } else if (m_w_mag > 0.1) {
                holdHeadingTimer.Reset();

            } else {
                m_holdPose = frc::Pose2d{GetPose2d()};
            }

            break;

        case SwerveDriveStates::X_HEAD_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transition
            if (m_w_mag > 0.1 && m_desiredState == SwerveDriveStates::X_HOLD) {
                holdHeadingTimer.Reset();
                queueSystemState(SwerveDriveStates::X_HOLD);
            }

            break;

        case SwerveDriveStates::Y_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transition
            if (m_w_mag <= 0.1 && holdHeadingTimer.Get() > 350_ms) {
                queueSystemState(SwerveDriveStates::Y_HEAD_HOLD);

            } else if (m_w_mag > 0.1) {
                holdHeadingTimer.Reset();

            } else {
                m_holdPose = frc::Pose2d{GetPose2d()};
            }

            break;

        case SwerveDriveStates::Y_HEAD_HOLD:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
                break;
            }

            // internal transition
            if (m_w_mag > 0.1 && m_desiredState == SwerveDriveStates::Y_HOLD) {
                holdHeadingTimer.Reset();
                queueSystemState(SwerveDriveStates::Y_HOLD);
            }

            break;

        case SwerveDriveStates::IDLE:
            // request transitions and guards
            if (m_newDesiredState) {
                queueSystemState(m_desiredState);
            }

            break;

        default:
            // Default to IDLE
            queueSystemState(SwerveDriveStates::IDLE);
            break;
    }

    std::cout << m_currentState << std::endl;
}

// Apply States
void SwerveDrive::applyStates(Robot::Mode mode, double t) {
    // Update the estimation of where the robot thinks it is on the field
    m_poseEstimator.Update(IO.GetGyroRotation2d(), IO.GetModulePositions());
    frc::ChassisSpeeds desiredSpeeds = frc::ChassisSpeeds{};

    desiredSpeeds = frc::ChassisSpeeds{m_vx, m_vy, m_w};
    //std::cout << "vx:" << desiredSpeeds.vx.value() << " vy:" << desiredSpeeds.vy.value() << " omega:" << desiredSpeeds.omega.value() << std::endl;

    double currentHeading = NormalizeAngle(GetPose2d().Rotation().Radians().value());
    double holdAngle = NormalizeAngle(m_holdPose.Rotation().Radians().value());

    // Teleop/ Auto behavior
    if (mode == Robot::kAuto || mode == Robot::kTeleop) {
        switch (m_currentState) {
            case SwerveDriveStates::TELEOP:
                // No change in desired speeds
                break;

            case SwerveDriveStates::WHEEL_LOCK:
                // TODO: add wheel lock logic
                break;

            case SwerveDriveStates::DRIVE_TO_POSE:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_thetaController.Reset();
                    m_xController.Reset();
                    m_yController.Reset();
                }

                // Calculate desired speeds
                desiredSpeeds = DriveToPoseDesiredVel();
                
                break;

            case SwerveDriveStates::ORBIT_POSE:
                // TODO: add orbit pose implementation

                break;

            case SwerveDriveStates::POSE_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_thetaController.Reset();
                    m_xController.Reset();
                    m_yController.Reset();
                }

                desiredSpeeds.vx = units::meters_per_second_t{m_xController.Calculate(GetPose2d().X().value(), m_holdPose.X().value())};
                desiredSpeeds.vy = units::meters_per_second_t{m_yController.Calculate(GetPose2d().Y().value(), m_holdPose.Y().value())};
                desiredSpeeds.omega = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, holdAngle)};  

                break;

            case SwerveDriveStates::HEAD_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_thetaController.Reset();
                }

                desiredSpeeds.omega = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, holdAngle)}; 

                break;

            case SwerveDriveStates::X_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_xController.Reset();
                }

                desiredSpeeds.vx = units::meters_per_second_t{m_xController.Calculate(GetPose2d().X().value(), m_holdPose.X().value())};

                break;

            case SwerveDriveStates::X_HEAD_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_thetaController.Reset();
                    m_xController.Reset();
                }

                desiredSpeeds.vx = units::meters_per_second_t{m_xController.Calculate(GetPose2d().X().value(), m_holdPose.X().value())};
                desiredSpeeds.omega = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, holdAngle)}; 

                break;

            case SwerveDriveStates::Y_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_yController.Reset();
                }

                desiredSpeeds.vy = units::meters_per_second_t{m_yController.Calculate(GetPose2d().Y().value(), m_holdPose.Y().value())};

                break;

            case SwerveDriveStates::Y_HEAD_HOLD:
                // entry behavior, reset controllers when first entering state
                if (m_firstStep) {
                    m_thetaController.Reset();
                    m_yController.Reset();
                }

                desiredSpeeds.vy = units::meters_per_second_t{m_yController.Calculate(GetPose2d().Y().value(), m_holdPose.Y().value())};
                desiredSpeeds.omega = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, holdAngle)}; 

                break;
        
            case SwerveDriveStates::IDLE:
                // IDLE, default to zero speed
                desiredSpeeds = frc::ChassisSpeeds{0_mps, 0_mps, 0_rad_per_s};

                break;
        }

        // Limit velocity and acceleration
        if (m_maxVel > 0_mps && m_maxAngVel > 0_rad_per_s) {
            units::meters_per_second_t desiredVel = units::meters_per_second_t{std::hypot(desiredSpeeds.vx.value(), desiredSpeeds.vy.value())};

            // Clamp linear velocity
            if (desiredVel > m_maxVel) {
                double scaleFactor = m_maxVel / desiredVel;
                desiredSpeeds = frc::ChassisSpeeds{desiredSpeeds.vx * scaleFactor, desiredSpeeds.vy * scaleFactor, desiredSpeeds.omega};
            }

            // Clamp angular velocity
            desiredSpeeds.omega = units::radians_per_second_t{std::clamp(desiredSpeeds.omega.value(), -m_maxAngVel.value(), m_maxAngVel.value())};
        }

        // Limit acceleration
        if (m_maxAccel > 0_mps_sq && m_maxAngAccel > 0_rad_per_s_sq) {
            units::meters_per_second_t xVelDiff = desiredSpeeds.vx - m_lastSpeeds.vx;
            units::meters_per_second_t yVelDiff = desiredSpeeds.vy - m_lastSpeeds.vy;

            // Find desired acceleration angle and magnitude
            units::meters_per_second_squared_t desiredAccel = units::meters_per_second_t{std::hypot(xVelDiff.value(), yVelDiff.value())} / Constants::kDt;
            double accelAngle = std::atan2(yVelDiff.value(), xVelDiff.value());
            double accelAngleRelative = accelAngle - GetPose2d().Rotation().Radians().value();

            // Angle dependent acceleration limit
            double majorAxis = 9.8 * Constants::kWheelBaseLength.value() / (2 * m_robotCG.Z().value()); // Major semi-axis, m/s^2
            double minorAxis = 9.8 * Constants::kWheelBaseWidth.value() / (2 * m_robotCG.Z().value()); // Minor semi-axis, m/s^2
            double xOffset = -9.8 * m_robotCG.X().value() / m_robotCG.Z().value(); // Robot cg x offset, m/s^2
            double yOffset = -9.8 * m_robotCG.Y().value() / m_robotCG.Z().value(); // Robot cg y offset, m/s^2

            double A = std::pow(minorAxis, 2) * xOffset * std::cos(accelAngleRelative) + std::pow(majorAxis, 2) * yOffset * std::sin(accelAngleRelative);
            double B = majorAxis * minorAxis * std::pow(std::pow(majorAxis * std::sin(accelAngleRelative), 2) + std::pow(minorAxis * std::cos(accelAngleRelative), 2) - std::pow(xOffset * std::sin(accelAngleRelative) - yOffset * std::cos(accelAngleRelative), 2), 0.5);
            double C = std::pow(minorAxis * std::cos(accelAngleRelative), 2) + std::pow(majorAxis * std::sin(accelAngleRelative), 2);

            units::meters_per_second_squared_t maxDesiredAccel = units::meters_per_second_squared_t{(A + B)/C};

            // Select minimum
            if (maxDesiredAccel > m_maxAccel) {
                maxDesiredAccel = m_maxAccel;
            }

            // Limit acceleration magnitude
            units::meters_per_second_squared_t obtainableAccel = units::meters_per_second_squared_t{std::clamp(desiredAccel.value(), 0.0, maxDesiredAccel.value())};

            // Limit angular acceleration
            units::radians_per_second_squared_t desiredAngAccel = (desiredSpeeds.omega - m_lastSpeeds.omega) / Constants::kDt;
            units::radians_per_second_squared_t obtainableAngAccel = units::radians_per_second_squared_t{std::clamp(desiredAngAccel.value(), -m_maxAngAccel.value(), m_maxAngAccel.value())};

            // calculate final desired speed
            xVelDiff = std::cos(accelAngle) * obtainableAccel * Constants::kDt;
            yVelDiff = std::sin(accelAngle) * obtainableAccel * Constants::kDt;
            units::radians_per_second_t omegaVelDiff = obtainableAngAccel * Constants::kDt;

            desiredSpeeds = frc::ChassisSpeeds{m_lastSpeeds.vx + xVelDiff, m_lastSpeeds.vy + yVelDiff, m_lastSpeeds.omega + omegaVelDiff};
        }

        // store last speed command
        m_lastSpeeds = desiredSpeeds;

        //std::cout << "vx:" << desiredSpeeds.vx.value() << " vy:" << desiredSpeeds.vy.value() << " omega:" << desiredSpeeds.omega.value() << std::endl;

        // Use the WPILib kinematics class to determine the individual wheel angles and velocities.
        auto states = m_kinematics.ToSwerveModuleStates(frc::ChassisSpeeds::FromFieldRelativeSpeeds(desiredSpeeds, GetPose2d().Rotation()));

        // Prevent velocities from clipping
        frc::SwerveDriveKinematics<4>::DesaturateWheelSpeeds(&states, Constants::kDriveVelLimit);

        // Set modules states
        IO.SetModuleStates(states);
    }
}

// Logging
void SwerveDrive::logSubsystem(Robot::Mode mode, double t) {
    // TODO: define system logging
}

// Teleop Drive requests
void SwerveDrive::TeleopDriveRequest(double vx, double vy, double omega) {
    setDesiredState(SwerveDriveStates::TELEOP);
    m_vx = vx * m_maxVel;
    m_vy = vy * m_maxVel;
    m_w = omega * m_maxAngVel;
}

void SwerveDrive::TeleopHoldXRequest(double vx, double vy, double omega, frc::Pose2d holdPose) {
    setDesiredState(SwerveDriveStates::X_HOLD);
    SetHoldPose(holdPose);
    m_vy = vy * m_maxVel;
    m_w = omega * m_maxAngVel;
}

void SwerveDrive::TeleopHoldYRequest(double vx, double vy, double omega, frc::Pose2d holdPose) {
    setDesiredState(SwerveDriveStates::Y_HOLD);
    SetHoldPose(holdPose);
    m_vx = vx * m_maxVel;
    m_w = omega * m_maxAngVel;
}

void SwerveDrive::TeleopHoldHeadRequest(double vx, double vy, double omega, frc::Pose2d holdPose) {
    setDesiredState(SwerveDriveStates::HEAD_HOLD);
    SetHoldPose(holdPose);
    m_vx = vx * m_maxVel;
    m_vy = vy * m_maxVel;
}

// //Drive to pose request
// void SwerveDrive::DriveToPoseRequest() {

// }

// void SwerveDrive::OrbitPoseRequest() {

// }

// Velocity and Acceleration setters
void SwerveDrive::SetMaxVel(units::meters_per_second_t maxVel) {
    m_maxVel = maxVel;
}

void SwerveDrive::SetMaxAngVel(units::radians_per_second_t maxAngVel) {
    m_maxAngVel = maxAngVel;
}

void SwerveDrive::SetMaxAccel(units::meters_per_second_squared_t maxAccel) {
    m_maxAccel = maxAccel;
}

void SwerveDrive::SetMaxAngAccel(units::radians_per_second_squared_t maxAngAccel) {
    m_maxAngAccel = maxAngAccel;
}

// Robot CG setter
void SwerveDrive::SetRobotCG(frc::Translation3d cgLoaction) {
    m_robotCG = cgLoaction;
}

// Pose setters
void SwerveDrive::SetStartPose(frc::Pose2d startPose) {
    m_startPose = startPose;
}

void SwerveDrive::SetEndPose(frc::Pose2d endPose) {
    m_endPose = endPose;
}

void SwerveDrive::SetNextPose(frc::Pose2d nextPose) {
    m_nextPose = nextPose;
}

void SwerveDrive::SetCenterPose(frc::Pose2d centerPose) {
    m_centerPose = centerPose;
}

void SwerveDrive::SetHoldPose(frc::Pose2d holdPose) {
    m_holdPose = holdPose;
}

// Calculate desired drive to pose velocities
frc::ChassisSpeeds SwerveDrive::DriveToPoseDesiredVel() {
    // Start to end (P21) and robot to end (P2R) vectors
    frc::Translation2d P21 = frc::Translation2d{m_endPose.X() - m_startPose.X(), m_endPose.Y() - m_startPose.Y()};
    frc::Translation2d P2R = frc::Translation2d{m_endPose.X() - GetPose2d().X(), m_endPose.Y() - GetPose2d().Y()};
    frc::Translation2d P32 = frc::Translation2d{m_nextPose.X() - m_endPose.X(), m_nextPose.Y() - m_endPose.Y()};

    // Normalize start and end angle to [-pi, pi)
    double startAngle = NormalizeAngle(m_startPose.Rotation().Radians().value());
    double endAngle = NormalizeAngle(m_endPose.Rotation().Radians().value());
    double currentHeading = NormalizeAngle(GetPose2d().Rotation().Radians().value());

    // Decelerate command
    bool decelCommand = false;

    units::meter_t decelThreshold = (m_maxVel * m_maxVel) / (2 * m_maxAccel);
    if (P21.Norm() < 2 * decelThreshold) {
        // Short path, max vel not reached
        decelThreshold = P21.Norm() / 2;
    }

    double lookAheadAngle = std::acos(P21.Dot(P32).value() / (P21.Norm().value() * P32.Norm().value()));
    if (lookAheadAngle >= M_PI / 2 && P32.Norm() > 0_m) {
        // If P21 and P32 are pointing in a similar direction (i.e., > 90 deg), apply angle based correction to reduce decelThreshold (e.g., if parallel set threshold to 0) 
        decelThreshold *= std::sin(lookAheadAngle);
    }

    if (P2R.Norm() <= decelThreshold) {
        decelCommand = true;
    }

    // Drivetrain velocity commands
    double robotAngle = std::copysign(std::acos(P21.Dot(P2R).value() / (P21.Norm().value() * P2R.Norm().value())), P21.Cross(P2R).value());
    units::meter_t errorNorm = P2R.Norm() * std::sin(robotAngle);
    units::meter_t errorTan = P2R.Norm() * std::cos(robotAngle);

    // Normal and tangent velocity commands, clamp tangent to prioritize normal (cross path) error
    units::meters_per_second_t normVelCommand = units::meters_per_second_t{m_xController.Calculate(0.0, errorNorm.value())};
    units::meters_per_second_t tanVelCommand = units::meters_per_second_t{std::clamp(m_yController.Calculate(0.0, errorTan.value()), -m_maxVel.value(), m_maxVel.value())};

    // Set tangent velocity command to maxVel for non persistVelCommand paths
    if (!decelCommand) {
        tanVelCommand = units::meters_per_second_t{std::copysign(m_maxVel.value(), tanVelCommand.value())};
    }

    // Project path velocity to field coordinate system
    double pathAngle = P21.Angle().Radians().value();
    units::meters_per_second_t xVelCommand = tanVelCommand * std::cos(pathAngle) + normVelCommand * std::cos(pathAngle + M_PI/2);
    units::meters_per_second_t yVelCommand = tanVelCommand * std::sin(pathAngle) + normVelCommand * std::sin(pathAngle + M_PI/2);

    // Goal heading as a function of path progress
    double goalHeading = endAngle - (endAngle - startAngle) * errorTan / P21.Norm();
  
    // Heading velocity command
    units::radians_per_second_t wCommand = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, goalHeading)};

    return frc::ChassisSpeeds{xVelCommand, yVelCommand, wCommand};
}

// Calculate orbit pose desired velocities
frc::ChassisSpeeds SwerveDrive::OrbitPoseDesiredVel() {
    // Center to start (P1C), robot (PRC), and end pose (P2C) vectors
    frc::Translation2d P1C = frc::Translation2d{m_startPose.X() - m_centerPose.X(), m_startPose.Y() - m_centerPose.Y()};
    frc::Translation2d P2C = frc::Translation2d{m_endPose.X() - m_centerPose.X(), m_endPose.Y() - m_centerPose.Y()};
    frc::Translation2d PRC = frc::Translation2d{GetPose2d().X() - m_centerPose.X(), GetPose2d().X() - m_centerPose.Y()};
    //frc::Translation2d P2R = frc::Translation2d{m_endPose.X() - GetPose2d().X(), m_endPose.Y() - GetPose2d().X()};

    // Normalize start and end angle to [-pi, pi)
    double startAngle = NormalizeAngle(m_startPose.Rotation().Radians().value());
    double endAngle = NormalizeAngle(m_endPose.Rotation().Radians().value());
    double currentHeading = NormalizeAngle(GetPose2d().Rotation().Radians().value());

    // Path angles and radius
    double robotAngle = std::acos(PRC.Dot(P1C).value() / (PRC.Norm().value() * P1C.Norm().value()));
    double robotEndAngle = std::acos(P2C.Dot(P1C).value() / (P2C.Norm().value() * P1C.Norm().value()));
    units::meter_t pathRadius = P1C.Norm();

    // Normal and tangent path errors
    units::meter_t robotArclength = pathRadius * robotAngle;
    units::meter_t endArclength = pathRadius * robotEndAngle;
    units::meter_t errorTan = endArclength - robotArclength;
    units::meter_t errorNorm = pathRadius - PRC.Norm();

    // Normal and tangent velocity commands, clamp tangent to prioritize normal (cross path) error
    units::meters_per_second_t normVelCommand = units::meters_per_second_t{m_xController.Calculate(0.0, errorNorm.value())};
    units::meters_per_second_t tanVelCommand = units::meters_per_second_t{std::clamp(m_yController.Calculate(0.0, errorTan.value()), -m_maxVel.value(), m_maxVel.value())};

    // Convert path velocity to field coordinate system
    double pathAngle = PRC.Angle().Radians().value();
    units::meters_per_second_t xVelCommand = tanVelCommand * std::cos(pathAngle) + normVelCommand * std::cos(pathAngle + M_PI/2);
    units::meters_per_second_t yVelCommand = tanVelCommand * std::sin(pathAngle) + normVelCommand * std::sin(pathAngle + M_PI/2);

    // Goal heading as a function of path progress
    double goalHeading = endAngle - (endAngle - startAngle) * errorTan / endArclength;
  
    // Heading velocity command
    units::radians_per_second_t wCommand = units::radians_per_second_t{m_thetaController.Calculate(currentHeading, goalHeading)};

    return frc::ChassisSpeeds{xVelCommand, yVelCommand, wCommand};
}

// Check if robot is within tolerance of drive to pose setpoint
bool SwerveDrive::AtPoseSetpoint(units::meter_t posTol) {
    units::meter_t positionError = frc::Translation2d{m_endPose.X() - GetPose2d().X(), m_endPose.Y() - GetPose2d().Y()}.Norm();

    if (posTol < 0_m) {
        return positionError < m_endPositionTol;

    } else {
        return positionError < posTol;
    }
}

// Check if robot is within tolerance of heading setpoint
bool SwerveDrive::AtHeadingSetpoint(units::radian_t rotTol) {
    double endAngle = NormalizeAngle(m_endPose.Rotation().Radians().value());
    double currentHeading = NormalizeAngle(GetPose2d().Rotation().Radians().value());
    double headingError = std::abs(endAngle - currentHeading);

    if (rotTol < 0_rad) {
        return headingError < m_endHeadingTol.value();
        
    } else {
        return headingError < rotTol.value();
    }
}

// Get robot pose
frc::Pose2d SwerveDrive::GetPose2d() {
    return m_poseEstimator.GetEstimatedPosition();
}

// Normalize angle between -pi and pi
double SwerveDrive::NormalizeAngle(double angle) {
    angle = std::fmod(std::abs(angle), 2 * M_PI);
    return angle > M_PI ? angle - 2 * M_PI : angle;
}

void SwerveDrive::ResetPose(frc::Pose2d pose) {
    m_poseEstimator.ResetPose(pose);
}