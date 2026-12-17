
// OSR-Alpha3_ESP32
// by TempestMAx 9-7-21
// Please copy, share, learn, innovate, give attribution.
// Decodes T-code commands and uses them to control servos and vibration motors
// It can handle:
//   10x linear channels (L0, L1, L2... L9)
//   10x rotation channels (R0, R1, R2... L9) 
//   10x vibration channels (V0, V1, V2... V9)
//   10x auxilliary channels (A0, A1, A2... A9)
// This code is for the ESP32 DevKit v1 and is designed to drive the SR6 stroker robot, 
// but is also able to drive the OSR2. See below for servo pin assignments
// Have fun, play safe!
// History:
// Alpha3 - First ESP32 release, 9-7-2021


// ----------------------------
//   Settings
// ----------------------------

#pragma once

#include "Global.h"
#include "settingsFactory.h"
#include "SettingsHandler.h"
#include "TagHandler.h"
#include "pinMap.h"
#include "TCode0_4.h"
#include "MotorHandler0_4.h"

class ServoHandler0_4 : public MotorHandler0_4 {

public:
    ServoHandler0_4(TCode0_4* tcode) : MotorHandler0_4(tcode) { }
    // Setup function
    // This is run once, when the arduino starts
    bool setup() override 
    {
        LogHandler::debug(_TAG, "Setting up servo handler v4");
        m_settingsFactory = SettingsFactory::getInstance();
        
        m_settingsFactory->getValue(DEVICE_TYPE, m_deviceType);
        LogHandler::debug(_TAG, "DEVICE_TYPE: %d", m_deviceType);
        if(m_deviceType == DeviceType::NONE)
        {
            LogHandler::error(_TAG, "No device type selected. Visit the web config or use the command to set a device before starting the firmware.");
            snprintf(setupError, sizeof setupError, "No device type selected. Visit the web config or use the command to set a device before starting the firmware.");
            SettingsHandler::addPersistentError(setupError);
            return false;
        }
        if(m_deviceType == DeviceType::TVIBE) 
        {
            LogHandler::info(_TAG, "Setting up motor for device type TVibe");
            setupCommon();
            m_tcode->sendMessage("Ready!");
            m_initialized = true;
            return true;
        }
        setupCommon();
        LogHandler::debug(_TAG, "MS_PER_RAD: %d", ms_per_rad);

        // Set SR6 arms to startup positions
        if (m_deviceType == DeviceType::SR6) 
        {
            read("R2750\n", 7); 
        }

        // Register device axes
        stroke = new Axis(TCODE_MID);
        m_tcode->addAxis(TCODE_CHANNEL_STROKE, *stroke);
        if (m_deviceType == DeviceType::SR6) 
        {
            surge = new Axis(TCODE_MID);
            m_tcode->addAxis(TCODE_CHANNEL_SURGE, *surge);
            sway = new Axis(TCODE_MID);
            m_tcode->addAxis(TCODE_CHANNEL_SWAY, *sway);
            m_tcode->addAxis(TCODE_CHANNEL_SR6_FRAME, m_sr6Frame);
        }
        roll = new Axis(TCODE_MID);
        m_tcode->addAxis(TCODE_CHANNEL_ROLL, *roll);
        pitch = new Axis(TCODE_MID);
        m_tcode->addAxis(TCODE_CHANNEL_PITCH, *pitch);
        PinMap* pinMap;
        if (m_deviceType == DeviceType::SR6) 
        {
            pinMap = PinMapSR6::getInstance();
        } 
        else 
        {
            pinMap = PinMapOSR::getInstance();
        }
        // Lower Left Servo
        #ifndef ESP_PROG// The default pins for these are used on the debugger board.
        m_leftServoPin = ((PinMapOSR*)pinMap)->leftServo();
        m_lowerLeftServoChannel = ((PinMapOSR*)pinMap)->leftServoChannel();
        if(m_leftServoPin > -1 && m_lowerLeftServoChannel > -1) {
            int freq = ((PinMapOSR*)pinMap)->getChannelFrequency(m_lowerLeftServoChannel);
            m_leftServo_Int = frequencyToMicroseconds(freq);
            attachPin("left servo", m_leftServoPin, freq, m_lowerLeftServoChannel);
        } else {
            LogHandler::error(_TAG, "Invalid left servo to pin: %d for channel: %d", m_leftServoPin, m_lowerLeftServoChannel);
            snprintf(setupError, sizeof setupError, "Invalid left servo to pin: %d for channel: %d", m_leftServoPin, m_lowerLeftServoChannel);
            SettingsHandler::addPersistentError(setupError);
            m_initialized = false;
            return false;
        }
        m_rightServoPin = ((PinMapOSR*)pinMap)->rightServo();
        m_lowerRightServoChannel = ((PinMapOSR*)pinMap)->rightServoChannel();
        if(m_rightServoPin > -1 && m_lowerRightServoChannel > -1) {
            int freq = ((PinMapOSR*)pinMap)->getChannelFrequency(m_lowerRightServoChannel);
            m_rightServo_Int = frequencyToMicroseconds(freq);
            attachPin("right servo", m_rightServoPin, freq, m_lowerRightServoChannel);
        } else {
            LogHandler::error(_TAG, "Invalid right servo to pin: %d for channel: %d", m_rightServoPin, m_lowerRightServoChannel);
            snprintf(setupError, sizeof setupError, "Invalid right servo to pin: %d for channel: %d", m_rightServoPin, m_lowerRightServoChannel);
            SettingsHandler::addPersistentError(setupError);
            m_initialized = false;
            return false;
        }
        #endif
        if(m_deviceType == DeviceType::SR6)
        {
            m_leftUpperServoPin = ((PinMapSR6*)pinMap)->leftUpperServo();
            m_upperLeftServoChannel = ((PinMapSR6*)pinMap)->leftUpperServoChannel();
            if(m_leftUpperServoPin > -1 && m_upperLeftServoChannel > -1) {
                int freq = ((PinMapSR6*)pinMap)->getChannelFrequency(m_upperLeftServoChannel);
                m_leftUpperServo_Int = frequencyToMicroseconds(freq);
                attachPin("left upper servo", m_leftUpperServoPin, freq, m_upperLeftServoChannel);
            } else {
                LogHandler::error(_TAG, "Invalid left upper servo to pin: %d for channel: %d", m_leftUpperServoPin, m_upperLeftServoChannel);
                snprintf(setupError, sizeof setupError, "Invalid left upper servo to pin: %d for channel: %d", m_leftUpperServoPin, m_upperLeftServoChannel);
                SettingsHandler::addPersistentError(setupError);
                m_initialized = false;
                return false;
            }
            #ifndef ESP_PROG// The default pins for these are used on the debugger board. 12, 13, 14 & 15
                m_rightUpperServoPin = ((PinMapSR6*)pinMap)->rightUpperServo();
                m_upperRightServoChannel = ((PinMapSR6*)pinMap)->rightUpperServoChannel();
                if(m_rightUpperServoPin > -1 && m_upperRightServoChannel > -1) {
                    int freq = ((PinMapSR6*)pinMap)->getChannelFrequency(m_upperRightServoChannel);
                    m_rightUpperServo_Int = frequencyToMicroseconds(freq);
                    attachPin("right upper servo", m_rightUpperServoPin, freq, m_upperRightServoChannel);
                } else {
                    LogHandler::error(_TAG, "Invalid right upper servo to pin: %d for channel: %d", m_rightUpperServoPin, m_upperRightServoChannel);
                    snprintf(setupError, sizeof setupError, "Invalid right upper servo to pin: %d for channel: %d", m_rightUpperServoPin, m_upperRightServoChannel);
                    SettingsHandler::addPersistentError(setupError);
                    m_initialized = false;
                    return false;
                }
                m_rightPitchServoPin = ((PinMapSR6*)pinMap)->pitchRight();
                m_rightPitchServoChannel = ((PinMapSR6*)pinMap)->pitchRightChannel();
                if(m_rightPitchServoPin > -1 && m_rightPitchServoChannel > -1) {
                    int freq = ((PinMapSR6*)pinMap)->getChannelFrequency(m_rightPitchServoChannel);
                    m_pitchRightServo_Int = frequencyToMicroseconds(freq);
                    attachPin("right pitch servo", m_rightPitchServoPin, freq, m_rightPitchServoChannel);
                } else {
                    LogHandler::error(_TAG, "Invalid right pitch servo to pin: %d for channel: %d", m_rightPitchServoPin, m_rightPitchServoChannel);
                    snprintf(setupError, sizeof setupError, "Invalid right pitch servo to pin: %d for channel: %d", m_rightPitchServoPin, m_rightPitchServoChannel);
                    SettingsHandler::addPersistentError(setupError);
                    m_initialized = false;
                    return false;
                }
            #endif
        }
        m_leftPitchServoPin = ((PinMapSR6*)pinMap)->pitchLeft();
        m_leftPitchServoChannel = ((PinMapSR6*)pinMap)->pitchLeftChannel();
        if(m_leftPitchServoPin > -1 && m_leftPitchServoChannel > -1) {
            int freq = ((PinMapSR6*)pinMap)->getChannelFrequency(m_leftPitchServoChannel);
            m_pitchLeftServo_Int = frequencyToMicroseconds(freq);
            attachPin("pitch servo", m_leftPitchServoPin, freq, m_leftPitchServoChannel);
        } else {
            LogHandler::error(_TAG, "Invalid pitch servo to pin: %d for channel: %d", m_leftPitchServoPin, m_leftPitchServoChannel);
            snprintf(setupError, sizeof setupError, "Invalid pitch servo to pin: %d for channel: %d", m_leftPitchServoPin, m_leftPitchServoChannel);
            SettingsHandler::addPersistentError(setupError);
            m_initialized = false;
            return false;
        }
        
        // Signal done
        m_initialized = true;
        return true;
    }

    void setMessageCallback(TCodeCommandCallback function) override 
    {
        m_tcode->setMessageCallback(function);
    }

    // void read(const String &input) override
    // {
    //     m_tcode->read(input);
    // }
    
    void read(const char* input, size_t len) override
    {
        // Serial reads end in a newline, not necessarily a NUL. Never replay a previous line's tail.
        for (size_t i = 0; i < len && input[i]; ++i) m_tcode->byteInput(input[i]);
    }

    void read(byte input) override 
    {
        m_tcode->byteInput(input);
    }

    // String getDeviceSettings() {
    //     return m_tcode->getDeviceSettings();
    // }
// int testVar = -1;
// int testVar2 = -1;
    void execute() override {
        if(!m_initialized) 
            return;
        int twistCommand = -1;
        if(m_deviceType != DeviceType::TVIBE)
        {
            // Collect inputs
            // These functions query the t-code object for the position/level at a specified time
            // Number recieved will be an integer, 0-9999
            strokeTCode = channelRead(TCODE_CHANNEL_STROKE, stroke);
            rollTCode = channelRead(TCODE_CHANNEL_ROLL, roll);
            pitchTCode = channelRead(TCODE_CHANNEL_PITCH, pitch);
            // If you want to mix your servos differently, enter your code below:

            if(m_deviceType == DeviceType::OSR)
            {
                executeOSR(strokeTCode, rollTCode, pitchTCode);
            }
            else if(m_deviceType == DeviceType::SR6)
            {
                twistCommand = executeSR6(strokeTCode, rollTCode, pitchTCode);
            }
        }

        executeCommon(stroke, twistCommand);
        // Done with servo channels

    }

private:
    const char* _TAG = TagHandler::ServoHandler;
    SettingsFactory* m_settingsFactory;
    DeviceType m_deviceType;
    bool m_initialized = false;
    char setupError[125];

	// Declare axes
    Axis* stroke = 0;
    Axis* surge = 0;
    Axis* sway = 0;
    Axis* roll = 0;
    Axis* pitch = 0;

    int8_t m_leftServoPin = -1;
    int8_t m_rightServoPin = -1;
    int8_t m_rightUpperServoPin = -1;
    int8_t m_leftUpperServoPin = -1;
    int8_t m_leftPitchServoPin = -1;
    int8_t m_rightPitchServoPin = -1;

    int8_t m_lowerLeftServoChannel = -1;
    int8_t m_lowerRightServoChannel = -1;
    int8_t m_upperLeftServoChannel = -1;
    int8_t m_upperRightServoChannel = -1;
    int8_t m_leftPitchServoChannel = -1;
    int8_t m_rightPitchServoChannel = -1;

    int m_leftServo_Int = -1;
    int m_rightServo_Int = -1;
    int m_leftUpperServo_Int = -1;
    int m_rightUpperServo_Int = -1;
    int m_pitchLeftServo_Int = -1;
    int m_pitchRightServo_Int = -1;

    SR6Output m_sr6Output;
    SR6Pose m_sr6FollowPose{};
    bool m_sr6FollowPoseKnown = false;
    Axis m_sr6Frame{0, Axis::Mode::Switch};
    bool m_sr6Global = false;
    bool m_sr6Transition = false;
    bool m_sr6Advanced = false;
    uint32_t m_sr6StopGeneration = 0;
    bool m_sr6Stopped = false;
    unsigned long m_sr6LastUnreachableLog = 0;

    // Position variables
    int strokeTCode = 5000,
        surgeTCode = 5000,
        swayTCode = 5000;
    // Rotation variables
    int rollTCode,pitchTCode;

    void executeOSR(int strokeTcode, int rollTcode, int pitchTcode) {
        // Calculate arm angles
        // Linear scale inputs to servo appropriate numbers
        int stroke,roll,pitch;
        if(m_settingsFactory->getInverseStroke()) 
        {
            stroke = map(strokeTcode,TCODE_MIN,TCODE_MAX,350,-350);
            roll   = map(rollTcode,TCODE_MIN,TCODE_MAX,180,-180);
        } 
        else 
        {
            stroke = map(strokeTcode,TCODE_MIN,TCODE_MAX,-350,350);
            roll   = map(rollTcode,TCODE_MIN,TCODE_MAX,-180,180);
        }
        if(m_settingsFactory->getInversePitch()) 
        {
            pitch  = map(pitchTcode,TCODE_MIN,TCODE_MAX,350,-350);
        }
        else
        {
            pitch  = map(pitchTcode,TCODE_MIN,TCODE_MAX,-350,350);
        }

        int leftDuty = map(m_settingsFactory->getLeftServo_ZERO() + stroke + roll,0,m_leftServo_Int,0,m_servoPWMMaxDuty);
        int rightDuty = map(m_settingsFactory->getRightServo_ZERO() - stroke + roll,0,m_rightServo_Int,0,m_servoPWMMaxDuty);
        int pitchDuty = map(m_settingsFactory->getPitchLeftServo_ZERO() - pitch,0,m_pitchLeftServo_Int,0,m_servoPWMMaxDuty);

#ifndef ESP_PROG
        #ifdef ESP_ARDUINO3
        ledcWrite(m_leftServoPin, leftDuty);
        ledcWrite(m_rightServoPin, rightDuty);
        ledcWrite(m_leftPitchServoPin, pitchDuty);
        #else
        ledcWrite(m_lowerLeftServoChannel, leftDuty);
        ledcWrite(m_lowerRightServoChannel, rightDuty);
        ledcWrite(m_leftPitchServoChannel, pitchDuty);
        #endif
#endif
}

    // SR6: three ways to drive the six servos.
    //  - calibration mode: raw pulses from SettingsHandler::sr6CalibrationUs (#sr6-cal-* commands)
    //  - advanced kinematics: full 3D six-leg solver (lib/struct/sr6Kinematics.h)
    //  - stock kinematics: TempestMAx planar model (default)
    // -2: hold positional twist or stop a velocity drive; otherwise synchronized R0.
    int executeSR6(int strokeTcode, int rollTcode, int pitchTcode)
    {
        std::unique_lock<std::mutex> lock(SettingsHandler::sr6Mutex, std::try_to_lock);
        if (!lock.owns_lock() || !SettingsHandler::sr6Ready) return -2;
        bool advanced = m_settingsFactory->getSr6AdvancedKinematics();
        bool calibration = SettingsHandler::sr6CalibrationMode;
        const auto& k = SettingsHandler::sr6Kinematics;
        auto& motion = SettingsHandler::sr6Motion;
        motion.global = m_sr6Frame.getPosition() == 9999;
        motion.hold = {};
        motion.ramping = false;
        motion.followLinePlanned = false;
        motion.followLineAdmitted = false;
        motion.followLineLimited = false;
        motion.followLineHold = nullptr;
        motion.followLineOffsetScale = motion.followLineAngleScale = motion.followLineLengthScale = 1.0f;
        motion.followLineU = 0.0f;
        const bool followLine = k.followLineEnabled;
        if (!followLine) m_sr6FollowPoseKnown = false;
        if (calibration || !advanced) motion.hasTarget = false;
        bool coupled = advanced && (k.compensateTwist || followLine);
        if (m_sr6StopGeneration != m_tcode->stopGeneration()) {
            motion.hold = {"DSTOP"};
            m_sr6StopGeneration = m_tcode->stopGeneration();
            m_sr6Stopped = true;
            if (calibration && m_sr6Output.initialized) {
                memcpy(SettingsHandler::sr6CalibrationUs, m_sr6Output.us, sizeof(SettingsHandler::sr6CalibrationUs));
                SettingsHandler::sr6AtTarget = true;
            }
            return -2;
        }
        if (SettingsHandler::getMotionPaused()) {
            motion.hold = {"Motion paused"};
            return -2;
        }
        if (m_sr6Stopped) {
            motion.hold = {"DSTOP"};
            if (calibration) {
                if (SettingsHandler::sr6AtTarget) return -2;
            } else if (stroke->stopped() && surge->stopped() && sway->stopped() &&
                       roll->stopped() && pitch->stopped() && (!coupled || twistStopped())) {
                if (!coupled && !twistStopped()) {
                    int twist = readTwist();
                    m_sr6Output.us[6] = twist / 5;
                    SettingsHandler::sr6LastTwist = twist;
                    return twist;
                }
                return -2;
            }
            m_sr6Stopped = false;
            motion.hold = {};
        }
        if (followLine && (!advanced || calibration || !positionalTwist())) {
            motion.hold = {calibration ? "Follow-line unavailable in calibration" :
                !advanced ? "Follow-line requires advanced kinematics" : "Follow-line requires positional twist"};
            motion.followLineHold = motion.hold.reason;
            m_sr6FollowPoseKnown = false;
            return -2;
        }
        if (!calibration && (SettingsHandler::sr6ResetMotion || advanced != m_sr6Advanced)) {
            m_sr6FollowPoseKnown = false;
            // Reset buffered commands and live interpolation, not just the instantaneous position.
            for (Axis* axis : {stroke, surge, sway, roll, pitch}) *axis = Axis(TCODE_MID);
            resetTwist();
            strokeTcode = rollTcode = pitchTcode = TCODE_MID;
            SettingsHandler::sr6ResetMotion = false;
            m_sr6Advanced = advanced;
            m_sr6Transition = true;
        }
        surgeTCode = channelRead(TCODE_CHANNEL_SURGE, surge);
        swayTCode = channelRead(TCODE_CHANNEL_SWAY, sway);
        const bool global = advanced && motion.global;
        SR6Command cmd{};
        int us[7] = {};
        bool holdTwist = twistStopped() && !calibration && !m_sr6Transition;
        int r0 = calibration || m_sr6Transition ? TCODE_MID :
            holdTwist ? (m_sr6Output.initialized ? m_sr6Output.us[6] * 5 : TCODE_MID) : readTwist();
        if (coupled) r0 -= r0 % 5;
        us[6] = r0 / 5;
        if (!calibration && !m_sr6Transition && !coupled && !followLine) m_sr6Output.us[6] = us[6];
        if (calibration) {
            for (int i = 0; i < SR6_LEG_COUNT; i++) us[i] = SettingsHandler::sr6CalibrationUs[i];
        } else if (advanced) {
            if (coupled && !positionalTwist()) {
                motion.hold = {"Twist requires positional servo"};
                warnSR6("Twist compensation requires a positional twist servo without feedback");
                return -2;
            }
            cmd = m_sr6Transition ? SR6Command{} :
                k.commandFromTCode(followLine ? 5000 : strokeTcode, surgeTCode, swayTCode, rollTcode, pitchTcode,
                    m_settingsFactory->getInverseStroke(), m_settingsFactory->getInversePitch(), r0);
            cmd.global = followLine ? false : global;
            if (followLine) {
                const float u = m_sr6Transition ? 0.0f :
                    fmaxf(0.0f, fminf(1.0f, (float)strokeTcode / 9999.0f));
                SR6FollowLine::Plan plan = SR6FollowLine::plan(k, cmd, u);
                motion.followLinePlanned = plan.planned;
                motion.followLineAdmitted = plan.admitted;
                motion.followLineLimited = plan.limited;
                motion.followLineHold = plan.hold;
                motion.followLineOffsetScale = plan.offsetScale;
                motion.followLineAngleScale = plan.angleScale;
                motion.followLineLengthScale = plan.lengthScale;
                motion.followLineU = u;
                if (!plan.admitted) {
                    motion.hold = {plan.hold ? plan.hold : "Follow-line plan rejected"};
                    warnSR6("Follow-line stroke rejected; holding all six arms");
                    return -2;
                }
                for (int i = 0; i < SR6_LEG_COUNT; ++i) us[i] = plan.us[i];
            } else if (!k.solvePulses(cmd, us, &motion.hold)) {
                if (!coupled) motion.target.twistDeg = cmd.twistDeg;
                warnSR6("Pose outside reach, travel, arm window or keep-out box; holding all six arms");
                return coupled || holdTwist ? -2 : r0;
            }
        } else {
            if (m_sr6Transition) strokeTcode = rollTcode = pitchTcode = surgeTCode = swayTCode = TCODE_MID;
            executeSR6Stock(strokeTcode, rollTcode, pitchTcode, us);
        }
        if (!k.windowsAllow(us)) {
            motion.hold = {"Arm window"};
            warnSR6("Target outside configured arm window; holding all six arms");
            return -2;
        }
        bool transition = m_sr6Transition;
        if (!advanced && !calibration && !transition) m_sr6Output.initialized = false;
        const bool slow = calibration || transition || global != m_sr6Global;
        uint32_t now = millis();
        bool reached = false;
        if (followLine) {
            int homeUs[SR6_LEG_COUNT];
            SR6Command homeCommand{};
            SR6Pose homePose = k.poseFromCommand(homeCommand);
            if (!m_sr6Output.initialized || !k.solvePulses(homeCommand, homeUs)) {
                motion.hold = {"Follow-line output unknown"};
                motion.followLineHold = motion.hold.reason;
                motion.followLineAdmitted = false;
                return -2;
            }
            if (!m_sr6FollowPoseKnown) {
                bool atKnownHome = true;
                for (int i = 0; i < SR6_LEG_COUNT; ++i)
                    atKnownHome &= m_sr6Output.us[i] == homeUs[i];
                if (!atKnownHome) {
                    motion.hold = {"Follow-line output unknown"};
                    motion.followLineHold = motion.hold.reason;
                    motion.followLineAdmitted = false;
                    return -2;
                }
                SR6Pose reconstructed;
                SR6Hold startHold;
                if (!SR6FollowLine::forwardPose(k, homeUs, homePose, reconstructed, &startHold) ||
                    !SR6FollowLine::samePose(homePose, reconstructed)) {
                    motion.hold = {startHold.reason ? startHold.reason : "Cannot establish follow-line start"};
                    motion.followLineHold = motion.hold.reason;
                    motion.followLineAdmitted = false;
                    return -2;
                }
                m_sr6FollowPose = reconstructed;
                m_sr6FollowPoseKnown = true;
            }
            int nextOutput[7];
            m_sr6Output.preview(us, now, slow, nextOutput);
            SR6Pose nextPose;
            const char* transitionHold = nullptr;
            if (!SR6FollowLine::checkPulseTransition(k, m_sr6Output.us, nextOutput,
                    m_sr6FollowPose, nextPose, transitionHold)) {
                motion.hold = {transitionHold ? transitionHold : "Follow-line transition rejected"};
                motion.followLineHold = motion.hold.reason;
                motion.followLineAdmitted = false;
                return -2;
            }
            reached = m_sr6Output.advance(us, now, slow);
            m_sr6FollowPose = nextPose;
            motion.followLineAdmitted = true;
        } else {
            reached = m_sr6Output.advance(us, now, slow);
        }
        writeSR6Servos(m_sr6Output.us);
        memcpy(SettingsHandler::sr6LastUs, m_sr6Output.us, sizeof(SettingsHandler::sr6LastUs));
        if (!positionalTwist()) SettingsHandler::sr6LastTwist = -1;
        else if (calibration || transition || coupled) SettingsHandler::sr6LastTwist = m_sr6Output.us[6] * 5;
        else if (!holdTwist) SettingsHandler::sr6LastTwist = r0;
        motion.ramping = !reached;
        if (advanced && !calibration) {
            motion.target = cmd;
            motion.hasTarget = true;
        }
        if (calibration) SettingsHandler::sr6AtTarget = reached;
        else if (reached) {
            m_sr6Transition = false;
            m_sr6Global = global;
        }
        if (calibration || transition) return positionalTwist() ? m_sr6Output.us[6] * 5 : -2;
        return coupled ? m_sr6Output.us[6] * 5 : holdTwist ? -2 : r0;
    }

    void sr6ServoZeros(int zeros[SR6_LEG_COUNT])
    {
        zeros[0] = m_settingsFactory->getLeftServo_ZERO();
        zeros[1] = m_settingsFactory->getRightServo_ZERO();
        zeros[2] = m_settingsFactory->getLeftUpperServo_ZERO();
        zeros[3] = m_settingsFactory->getRightUpperServo_ZERO();
        zeros[4] = m_settingsFactory->getPitchLeftServo_ZERO();
        zeros[5] = m_settingsFactory->getPitchRightServo_ZERO();
    }

    void executeSR6Stock(int strokeTcode, int rollTcode, int pitchTcode, int us[SR6_LEG_COUNT])
    {
        // SR6 Kinematics
        // Calculate arm angles
        int roll,pitch,fwd,thrust,side;
        if(m_settingsFactory->getInverseStroke())
        {
            roll = map(rollTcode,TCODE_MIN,TCODE_MAX,3000,-3000);
            pitch = map(pitchTcode,TCODE_MIN,TCODE_MAX,2500,-2500);
            fwd = map(surgeTCode,TCODE_MIN,TCODE_MAX,3000,-3000);
            thrust = map(strokeTcode,TCODE_MIN,TCODE_MAX,6000,-6000);
            side = map(swayTCode,TCODE_MIN,TCODE_MAX,3000,-3000);
        }
        else
        {
            roll = map(rollTcode,TCODE_MIN,TCODE_MAX,-3000,3000);
            pitch = map(pitchTcode,TCODE_MIN,TCODE_MAX,-2500,2500);
            fwd = map(surgeTCode,TCODE_MIN,TCODE_MAX,-3000,3000);
            thrust = map(strokeTcode,TCODE_MIN,TCODE_MAX,-6000,6000);
            side = map(swayTCode,TCODE_MIN,TCODE_MAX,-3000,3000);
        }

        // Main arms
        int lowerLeftValue = SetMainServo(16248 - fwd, 1500 + thrust + roll); // Lower left servo
        int lowerRightValue = SetMainServo(16248 - fwd, 1500 + thrust - roll); // Lower right servo
        int upperLeftValue = SetMainServo(16248 - fwd, 1500 - thrust - roll); // Upper left servo
        int upperRightValue = SetMainServo(16248 - fwd, 1500 - thrust + roll); // Upper right servo
        int pitchLeftValue = SetPitchServo(16248 - fwd, 4500 - thrust, side - 1.5*roll, -pitch);
        int pitchRightValue = SetPitchServo(16248 - fwd, 4500 - thrust, -side + 1.5*roll, -pitch);

        int zeros[SR6_LEG_COUNT];
        sr6ServoZeros(zeros);
        us[0] = zeros[0] - lowerLeftValue;
        us[1] = zeros[1] + lowerRightValue;
        us[2] = zeros[2] + upperLeftValue;
        us[3] = zeros[3] - upperRightValue;
        us[4] = constrain(zeros[4] - pitchLeftValue, zeros[4] - 600, zeros[4] + 1000);
        us[5] = constrain(zeros[5] + pitchRightValue, zeros[5] - 1000, zeros[5] + 600);
    }

    void warnSR6(const char* reason)
    {
        unsigned long now = millis();
        if (!m_sr6LastUnreachableLog || now - m_sr6LastUnreachableLog >= 1000) {
            m_sr6LastUnreachableLog = now;
            LogHandler::warning(_TAG, "SR6: %s", reason);
        }
    }

    void writeSR6Servos(const int us[SR6_LEG_COUNT])
    {
        int lowerLeftDuty = map(us[0], 0, m_leftServo_Int, 0, m_servoPWMMaxDuty);
        int lowerRightDuty = map(us[1], 0, m_rightServo_Int, 0, m_servoPWMMaxDuty);
        int upperLeftDuty = map(us[2], 0, m_leftUpperServo_Int, 0, m_servoPWMMaxDuty);
        int upperRightDuty = map(us[3], 0, m_rightUpperServo_Int, 0, m_servoPWMMaxDuty);
        int pitchLeftDuty = map(us[4], 0, m_pitchLeftServo_Int, 0, m_servoPWMMaxDuty);
        int pitchRightDuty = map(us[5], 0, m_pitchRightServo_Int, 0, m_servoPWMMaxDuty);
        // Set Servos
#if !ESP_PROG
        #ifdef ESP_ARDUINO3
        ledcWrite(m_leftServoPin, lowerLeftDuty);
        ledcWrite(m_rightServoPin, lowerRightDuty);
        ledcWrite(m_leftUpperServoPin, upperLeftDuty);
        ledcWrite(m_rightUpperServoPin, upperRightDuty);
        ledcWrite(m_leftPitchServoPin, pitchLeftDuty);
        ledcWrite(m_rightPitchServoPin, pitchRightDuty);
        #else
        ledcWrite(m_lowerLeftServoChannel, lowerLeftDuty);
        ledcWrite(m_lowerRightServoChannel, lowerRightDuty);
        ledcWrite(m_upperLeftServoChannel, upperLeftDuty);
        ledcWrite(m_upperRightServoChannel, upperRightDuty);
        ledcWrite(m_leftPitchServoChannel, pitchLeftDuty);
        ledcWrite(m_rightPitchServoChannel, pitchRightDuty);
        #endif
#endif
    }
    // Function to calculate the angle for the main arm servos
    // Inputs are target x,y coords of receiver pivot in 1/100 of a mm
    int SetMainServo(float x, float y)
    {
        x /= 100; y /= 100;          // Convert to mm
        float gamma = atan2(x,y);    // Angle of line from servo pivot to receiver pivot
        float csq = sq(x) + sq(y);   // Square of distance between servo pivot and receiver pivot
        float c = sqrt(csq);         // Distance between servo pivot and receiver pivot
        float beta = acos(constrain((csq - 28125)/(100*c), -1, 1));  // Angle between c-line and servo arm
        int out = ms_per_rad*(gamma + beta - 3.14159); // Servo signal output, from neutral
        return out;
    }

    // Function to calculate the angle for the pitcher arm servos
    // Inputs are target x,y,z coords of receiver upper pivot in 1/100 of a mm
    // Also pitch in 1/100 of a degree
    int SetPitchServo(float x, float y, float z, float pitch)
    {
        pitch *= 0.0001745; // Convert to radians
        x += 5500*sin(0.2618 + pitch);
        y -= 5500*cos(0.2618 + pitch);
        x /= 100; y /= 100; z /= 100;   // Convert to mm
        float bsq = 36250 - sq(75 + z); // Equivalent arm length
        float gamma = atan2(x,y);       // Angle of line from servo pivot to receiver pivot
        float csq = sq(x) + sq(y);      // Square of distance between servo pivot and receiver pivot
        float c = sqrt(csq);            // Distance between servo pivot and receiver pivot
        float beta = acos(constrain((csq + 5625 - bsq)/(150*c), -1, 1)); // Angle between c-line and servo arm
        int out = ms_per_rad*(gamma + beta - 3.14159); // Servo signal output, from neutral
        return out;
    }

};
