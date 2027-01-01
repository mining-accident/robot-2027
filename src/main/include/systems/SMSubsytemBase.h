#pragma once

#include "Robot.h"

template <typename SystemStates> class SMSubSystemBase {
public:
    // getSystemState: returns current system state
    SystemStates getSystemState() {
        return m_currentState;
    }

    // compareSystemState: compares argument to current system state
    bool compareSystemState(SystemStates state) {
        return m_currentState == state;
    }

    // update: called periodically by the robot code, calls state handlers, logs current state, updates m_lastState
    void update(Robot::Mode mode, double t) {
        handleStateTransition(mode, t);
        applyStates(mode, t);

        // Log values
        logSubsystem(mode, t);

        // Store Last subsystem state
        m_lastState = m_currentState;
        m_lastDesiredState = m_desiredState;
    }

protected:
    // Periodic functions
    virtual void handleStateTransition(Robot::Mode mode, double t) = 0;
    virtual void applyStates(Robot::Mode mode, double t) = 0;
    virtual void logSubsystem(Robot::Mode mode, double t) = 0;

    // Internal state variables
    bool m_firstStep;
    bool m_newDesiredState;
    SystemStates m_currentState;
    SystemStates m_lastState;
    SystemStates m_desiredState;
    SystemStates m_lastDesiredState;

    // setDesiredState: Sets m_desiredState to be evaluated by the state transition handler
    void setDesiredState(SystemStates state) {
        // Update desiredState to state and set newDesiredState to true if desiredState is null or not equal to state
        if (m_desiredState != state) {
            m_desiredState = state;
            m_newDesiredState = true;

        // Set firstStep to false
        } else {
            m_newDesiredState = false;
        }
    }

    // queueSystemState: queues system state, sets m_firstStep true if not equal to current state
    void queueSystemState(SystemStates nextState) {
        // Update currentState to nextState and set firstStep to true if currentState is null or not equal to nextState
        if (m_currentState != nextState) {
            m_currentState = nextState;
            m_firstStep = true;

        // Set firstStep to false
        } else {
            m_firstStep = false;
        }
    }

    // stateInit: resets m_firstStep
    bool stateReInit() {
        // Set firstStep false and return true if firstStep is true
        if (m_firstStep) {
            m_firstStep = false;
            return true;
        
        // return false
        } else {
            return false;
        }
    }
};