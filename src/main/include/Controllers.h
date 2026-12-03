#pragma once

#include <frc/XboxController.h>

class Controllers {
public:
    // Singleton pattern GetInstance
    static Controllers &GetInstance() {
        static Controllers instance;
        return instance;
    }

    // Controller Getters
    frc::XboxController &GetDriverController();
    frc::XboxController &GetOperatorController();

private:
    // Controllers instances
    frc::XboxController m_driverController;
    frc::XboxController m_operatorController;

    // Private singleton constructor
    Controllers();
};