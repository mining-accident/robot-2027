#include "Robot.h"
#include <cmath> 

#include <frc/DriverStation.h>
#include <frc/Timer.h>
#include <frc/geometry/Pose2d.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <memory>
#include <iostream>
#include <networktables/NetworkTableInstance.h>
#include <frc/geometry/Rotation2d.h>

#include "Constants.h"
#include "Controllers.h"
#include "util/Util.h"

// subsystem includes
#include "systems/swervedrive/SwerveDrive.h"

// Auto includes
//#include "auto/tasks/AutoDoNothing.h"

// This gets called first. So, initialize everything here.
Robot::Robot() : 
	m_compressor{frc::PneumaticsModuleType::REVPH}
{
	// Call subsystem GetInstance() so the constructors get called
	SwerveDrive::GetInstance();

	// enable compressor
	m_compressor.EnableDigital();
  
	// This initializes the main looper. What you put here will run @200 Hz while
	// the robot is on.
	m_looper = Looper{[this] {
    	Mode mode = kDisabled;
    	if (IsEnabled()) {
      		if (IsAutonomous()) {
        		mode = kAuto;
      		} else if (IsTeleop()) {
        		mode = kTeleop;
      		}
    	}
    
    	// update variables used throughout the loop
    	double t = frc::Timer::GetFPGATimestamp().value();
		m_currentPose = SwerveDrive::GetInstance().GetPose2d();

    	if (frc::DriverStation::GetAlliance().has_value()) {
      		m_alliance = (frc::DriverStation::GetAlliance().value() == frc::DriverStation::Alliance::kRed ? 'R' : 'B');
    	} else {
      		m_alliance = 'N';
    	}

    	Controllers::GetInstance().GetDriverController().SetRumble(frc::GenericHID::RumbleType::kBothRumble, 0);
    	Controllers::GetInstance().GetOperatorController().SetRumble(frc::GenericHID::RumbleType::kBothRumble, 0);

    	if (mode == kAuto) {
      		if (m_auto) {
        		//m_auto->Update(t);
      		}      

    	} else if (mode == kTeleop) {
      		if (m_braking) {
        		//SwerveDrive::GetInstance().Coast();
        		m_braking = false;
      		}

      		// The auto will reset the pose to be facing towards the driver on the red
			// alliance so it needs to be corrected

      
      		// Get the inputs from the controller during teleop mode. Note this uses
      		// the split setup where the left joystick controls velocity, and the
      		// right joystick controls the rotation. The Util::exp() function squares
      		// the input while keeping the sign.
      		double leftY = Controllers::GetInstance().GetDriverController().GetLeftY();
      		double vx = Util::Exp(-leftY);

      		double leftX = Controllers::GetInstance().GetDriverController().GetLeftX();
      		double vy = Util::Exp(-leftX);
      
      		double rightX = Controllers::GetInstance().GetDriverController().GetRightX();
      		double w = Util::Exp(-rightX);

      		// Slow/ Medium Mode
      		if (Controllers::GetInstance().GetDriverController().GetRightTriggerAxis() > 0.5) {
        		vy *= Constants::kSlowMode;
        		vx *= Constants::kSlowMode;

      		} else if (Controllers::GetInstance().GetDriverController().GetLeftTriggerAxis() > 0.5) {
        		vx *= Constants::kMediumMode;
        		vy *= Constants::kMediumMode;
      		}

      		// Alternate Mode
      		// if (m_alternateMode.GetSelected()) {
        	// 	double leftMultiplier = Util::Exp(Controllers::GetInstance().GetDriverController().GetRightTriggerAxis()) *  Constants::kDriveControlMultipler;

        	// 	leftY = Controllers::GetInstance().GetDriverController().GetLeftY();
        	// 	leftX = Controllers::GetInstance().GetDriverController().GetLeftX();
        	// 	double leftMagnitude = std::sqrt(leftY * leftY + leftX * leftX);

        	// 	// Deadband and divide by zero prevention
        	// 	if (leftMagnitude > 0.1) {
          	// 		vx = -leftY * leftMultiplier / leftMagnitude;
          	// 		vy = -leftX * leftMultiplier / leftMagnitude;

        	// 	} else {
          	// 		vx = 0;
          	// 		vy = 0;
        	// 	}
      		// }

      		// Brake Mode
      		if (Controllers::GetInstance().GetDriverController().GetLeftBumperButton() || 
          		Controllers::GetInstance().GetDriverController().GetRightBumperButton()) {
        		vx = 0;
        		vy = 0;
      		}

			// Invert driver controls when on red
			if (m_alliance == 'R') {
				vx *= -1;
				vy *= -1;
			}

      		// Reset robot pose
      		if (Controllers::GetInstance().GetDriverController().GetRawButton(9) &&
          		Controllers::GetInstance().GetDriverController().GetRawButton(10)) {
        		if (leftX >= 0.5 && rightX <= -0.5) {
          			if (m_alliance == 'R') {
            			SwerveDrive::GetInstance().ResetPose(frc::Pose2d{frc::Translation2d{}, frc::Rotation2d{units::radian_t{M_PI}}});
          			} else {
            			SwerveDrive::GetInstance().ResetPose(frc::Pose2d{});
          			}
        		}

        		SwerveDrive::GetInstance().TeleopDriveRequest(0, 0, 0);

      		} else {
        		//makes swerve work
				//std::cout << "vx:" << vx << " vy:" << vy << " omega:" << w << std::endl;
        		SwerveDrive::GetInstance().TeleopDriveRequest(vx, vy, w);
      		}

      		
    	} else if (mode == kDisabled) {

    	}

    	// Call update functions for subsystems instances
    	SwerveDrive::GetInstance().update(mode, t);
  	}};
 };

// This destructor gets called when the robot program shuts down.
// Cleanup any resources (especially files) before the robot code gets restarted.
Robot::~Robot() {}

// Ensure this matches the declaration in Robot.h (typically: void DisabledInit();)
void Robot::DisabledInit() {}

void Robot::DisabledExit() {
	auto alliance = frc::DriverStation::GetAlliance();

  	if (alliance.has_value()) {
    	frc::Pose2d start = frc::Pose2d{0_m, 0_m, 0_rad};//Locations::GetInstance().GetStartPosition(alliance.value(), m_startChooser.GetSelected());
    	SwerveDrive::GetInstance().ResetPose(start);

    	std::string autoName = m_autoChooser.GetSelected();
    	double t = frc::Timer::GetFPGATimestamp().value();
    	int endBehavior = m_autoEndChooser.GetSelected();

    	// simple autos
    	// if (autoName == "Shoot") { 

    	// // autodonothing!!!
    	// } else { 
      	// 	//m_auto = std::make_shared<AutoDoNothing>(); 
    	// } 

    	//m_auto->Start(t);
  	}
}

void Robot::TeleopInit() {
	// Make sure that ramping is enabled for the driver motors even if auto is incomplete
	//SwerveDrive::GetInstance().EnableRamp();
}

#ifndef RUNNING_FRC_TESTS
	int main(int argc, char **argv) { frc::StartRobot<Robot>(); }
#endif