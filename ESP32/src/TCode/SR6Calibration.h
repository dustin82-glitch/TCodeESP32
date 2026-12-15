#pragma once
// SR6 servo calibration helpers shared by the system command handler (#sr6-cal-* commands)
// and the HTTP API (/sr6Calibration). State lives in SettingsHandler so the servo handler
// can pick it up on its own task without locking.
//
// Workflow: enable calibration -> servos go to their ZERO pulses -> jog a servo until its
// horn pin is at a known physical angle -> "home" stores the resulting horn-at-ZERO angle
// in the kinematics geometry and saves it.

#include <Arduino.h>
#include <ArduinoJson.h>
#include "SettingsHandler.h"
#include "settingsFactory.h"
#include "struct/sr6Kinematics.h"

class SR6Calibration {
public:
    static constexpr int MIN_US = 500;
    static constexpr int MAX_US = 2500;
    static const char* legName(int i) {
        static const char* names[SR6_LEG_COUNT] = { "LL", "LR", "UL", "UR", "PL", "PR" };
        return (i >= 0 && i < SR6_LEG_COUNT) ? names[i] : "?";
    }
    // Accepts 0-5 or LL/LR/UL/UR/PL/PR (case-insensitive). Returns -1 if invalid.
    static int parseLeg(const char* s) {
        if (!s || !*s) return -1;
        if (s[0] >= '0' && s[0] <= '5' && s[1] == 0) return s[0] - '0';
        for (int i = 0; i < SR6_LEG_COUNT; i++)
            if (strcasecmp(s, legName(i)) == 0) return i;
        return -1;
    }
    static void servoZeros(int zeros[SR6_LEG_COUNT]) {
        SettingsFactory* f = SettingsFactory::getInstance();
        zeros[0] = f->getLeftServo_ZERO();
        zeros[1] = f->getRightServo_ZERO();
        zeros[2] = f->getLeftUpperServo_ZERO();
        zeros[3] = f->getRightUpperServo_ZERO();
        zeros[4] = f->getPitchLeftServo_ZERO();
        zeros[5] = f->getPitchRightServo_ZERO();
    }
    static int usPerRad() {
        int maxServoRange = 180;
        SettingsFactory::getInstance()->getValue(MAX_SERVO_RANGE, maxServoRange);
        if (maxServoRange <= 0) maxServoRange = 180;
        return 114592 / maxServoRange;
    }

    static void setEnabled(bool enabled) {
        if (enabled && !SettingsHandler::sr6CalibrationMode) goToZero();
        SettingsHandler::sr6CalibrationMode = enabled;
        LogHandler::info("sr6-cal", "Calibration mode %s", enabled ? "ENABLED (servos at raw pulses)" : "disabled");
    }
    static bool isEnabled() { return SettingsHandler::sr6CalibrationMode; }

    static void goToZero() {
        int zeros[SR6_LEG_COUNT];
        servoZeros(zeros);
        for (int i = 0; i < SR6_LEG_COUNT; i++) SettingsHandler::sr6CalibrationUs[i] = zeros[i];
    }

    static bool setPulse(int leg, int us) {
        if (leg < 0 || leg >= SR6_LEG_COUNT) return false;
        SettingsHandler::sr6CalibrationUs[leg] = constrain(us, MIN_US, MAX_US);
        LogHandler::debug("sr6-cal", "%s -> %d us", legName(leg), SettingsHandler::sr6CalibrationUs[leg]);
        return true;
    }
    static bool jog(int leg, int deltaUs) {
        if (leg < 0 || leg >= SR6_LEG_COUNT) return false;
        return setPulse(leg, SettingsHandler::sr6CalibrationUs[leg] + deltaUs);
    }

    // The horn pin of `leg` is physically at knownAngleDeg (0 = parallel to the base plate
    // toward the orifice end, 90 = toward the receiver) while the servo sits at its current
    // calibration pulse. Derives and stores the horn angle at the ZERO pulse.
    static bool setHome(int leg, float knownAngleDeg, bool save = true) {
        if (leg < 0 || leg >= SR6_LEG_COUNT) return false;
        int zeros[SR6_LEG_COUNT];
        servoZeros(zeros);
        SR6KinematicsSettings& k = SettingsHandler::sr6Kinematics;
        int offset = SettingsHandler::sr6CalibrationUs[leg] - zeros[leg];
        float zeroAngle = k.hornZeroFromJog(leg, offset, usPerRad(), knownAngleDeg);
        k.legs[leg].hornZeroAngleDeg = zeroAngle;
        k.finalize();
        SettingsHandler::sr6KinematicsGeneration++;
        LogHandler::info("sr6-cal", "%s: horn at %.1f deg with %+d us from ZERO -> horn at ZERO = %.2f deg (home theta %.2f deg%s)",
            legName(leg), knownAngleDeg, offset, zeroAngle, k.legs[leg].homeTheta * SR6Math::RAD_TO_DEG_F,
            k.legs[leg].homeReachable ? "" : ", HOME UNREACHABLE");
        if (save) return SettingsHandler::saveSR6Kinematics();
        return true;
    }

    // Set the horn-at-ZERO angle directly (e.g. measured with a protractor at ZERO).
    static bool setHornZero(int leg, float angleDeg, bool save = true) {
        if (leg < 0 || leg >= SR6_LEG_COUNT) return false;
        SR6KinematicsSettings& k = SettingsHandler::sr6Kinematics;
        k.legs[leg].hornZeroAngleDeg = angleDeg;
        k.finalize();
        SettingsHandler::sr6KinematicsGeneration++;
        if (save) return SettingsHandler::saveSR6Kinematics();
        return true;
    }

    // Drive the servos to the solver's home pose pulses (T-Code neutral) while in calibration
    // mode, so the horn angles can be checked against the install sheet.
    static void goToHome() {
        int zeros[SR6_LEG_COUNT];
        servoZeros(zeros);
        const SR6KinematicsSettings& k = SettingsHandler::sr6Kinematics;
        int upr = usPerRad();
        for (int i = 0; i < SR6_LEG_COUNT; i++)
            SettingsHandler::sr6CalibrationUs[i] = constrain(zeros[i] + k.pulseOffsetUs(i, k.legs[i].homeTheta, upr), MIN_US, MAX_US);
    }

    static void status(JsonObject out) {
        int zeros[SR6_LEG_COUNT];
        servoZeros(zeros);
        const SR6KinematicsSettings& k = SettingsHandler::sr6Kinematics;
        int upr = usPerRad();
        out["enabled"] = SettingsHandler::sr6CalibrationMode;
        out["usPerRad"] = upr;
        out["advancedKinematics"] = SettingsFactory::getInstance()->getSr6AdvancedKinematics();
        JsonArray legs = out["legs"].to<JsonArray>();
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            JsonObject l = legs.add<JsonObject>();
            l["name"] = legName(i);
            l["us"] = SettingsHandler::sr6CalibrationUs[i];
            l["zeroUs"] = zeros[i];
            l["hornZeroAngleDeg"] = k.legs[i].hornZeroAngleDeg;
            // Horn angle implied by the current calibration pulse
            float theta = (float)(SettingsHandler::sr6CalibrationUs[i] - zeros[i]) / (float)upr * k.legs[i].pulseSign;
            l["hornAngleNowDeg"] = k.legs[i].hornZeroAngleDeg + k.hornAngleSign(i) * theta * SR6Math::RAD_TO_DEG_F;
            l["homeThetaDeg"] = k.legs[i].homeTheta * SR6Math::RAD_TO_DEG_F;
            l["homeUs"] = zeros[i] + k.pulseOffsetUs(i, k.legs[i].homeTheta, upr);
            l["homeReachable"] = k.legs[i].homeReachable;
        }
    }

    // Generic entry point for "<action>[:<leg>[:<value>]]" used by the # command handler.
    // Actions: enable, disable, zero, home, status, servo (leg,us), jog (leg,delta),
    //          sethome (leg,knownAngleDeg), sethornzero (leg,angleDeg)
    static bool command(const char* action, const char* legStr, const char* valueStr) {
        if (!action) return false;
        if (!strcmp(action, "enable")) { setEnabled(true); return true; }
        if (!strcmp(action, "disable")) { setEnabled(false); return true; }
        if (!strcmp(action, "zero")) { goToZero(); return true; }
        if (!strcmp(action, "home")) { goToHome(); return true; }
        if (!strcmp(action, "status")) {
            JsonDocument doc;
            status(doc.to<JsonObject>());
            char buf[1024];
            serializeJson(doc, buf, sizeof(buf));
            LogHandler::raw("%s\n", buf);
            return true;
        }
        int leg = parseLeg(legStr);
        if (leg < 0) { LogHandler::error("sr6-cal", "Invalid leg '%s' (use 0-5 or LL,LR,UL,UR,PL,PR)", legStr ? legStr : ""); return false; }
        if (!valueStr || !*valueStr) { LogHandler::error("sr6-cal", "Missing value"); return false; }
        float value = atof(valueStr);
        if (!strcmp(action, "servo")) return setPulse(leg, (int)value);
        if (!strcmp(action, "jog")) return jog(leg, (int)value);
        if (!strcmp(action, "sethome")) return setHome(leg, value);
        if (!strcmp(action, "sethornzero")) return setHornZero(leg, value);
        LogHandler::error("sr6-cal", "Unknown calibration action '%s'", action);
        return false;
    }
};
