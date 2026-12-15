#pragma once
#include "SettingsHandler.h"

class SR6Calibration {
    static int parseLeg(const char* s) {
        if (!s || !*s) return -1;
        if (s[0] >= '0' && s[0] <= '5' && !s[1]) return s[0] - '0';
        for (int i = 0; i < 6; ++i)
            if (!strcasecmp(s, SR6Json::names[i])) return i;
        return -1;
    }

    static bool reject(const char* reason) {
        LogHandler::error("sr6-cal", "%s", reason);
        return false;
    }

public:
    static void status(JsonObject out) {
        std::lock_guard<std::mutex> lock(SettingsHandler::sr6Mutex);
        const auto& k = SettingsHandler::sr6Kinematics;
        out["ready"] = bool(SettingsHandler::sr6Ready);
        out["enabled"] = SettingsHandler::sr6CalibrationMode;
        out["atTarget"] = SettingsHandler::sr6AtTarget;
        out["usPerRad"] = k.usPerRad();
        out["advancedKinematics"] = SettingsFactory::getInstance()->getSr6AdvancedKinematics();
        JsonArray legs = out["legs"].to<JsonArray>();
        for (int i = 0; i < 6; ++i) {
            const auto& leg = k.legs[i];
            JsonObject l = legs.add<JsonObject>();
            int us = SettingsHandler::sr6CalibrationUs[i];
            l["name"] = SR6Json::names[i];
            l["us"] = us;
            l["zeroUs"] = k.zeroUs[i];
            l["hornZeroAngleDeg"] = leg.hornZeroAngleDeg;
            float theta = (us - k.zeroUs[i]) * (float)leg.pulseSign / k.usPerRad();
            l["hornAngleNowDeg"] = k.pinAngleDeg(i, theta);
            if (leg.hasWindow) {
                JsonArray window = l["hornWindowDeg"].to<JsonArray>();
                window.add(leg.hornMinDeg);
                window.add(leg.hornMaxDeg);
            }
            l["homeThetaDeg"] = leg.homeTheta * SR6Math::RAD_TO_DEG_F;
            l["homeUs"] = k.zeroUs[i] + k.pulseOffsetUs(i, leg.homeTheta, k.usPerRad());
            l["homeReachable"] = SettingsHandler::sr6Ready && leg.homeReachable && k.pulseAllowed(i, leg.homeTheta);
        }
    }

    static bool command(const char* action, const char* legStr, const char* valueStr) {
        if (!action || !*action) return reject("Missing action");
        if (!strcmp(action,"status") && !legStr && !valueStr) {
            JsonDocument doc;
            status(doc.to<JsonObject>());
            String text;
            serializeJson(doc, text);
            LogHandler::raw("%s\n", text.c_str());
            return true;
        }
        std::lock_guard<std::mutex> lock(SettingsHandler::sr6Mutex);
        auto& enabled = SettingsHandler::sr6CalibrationMode;
        auto& atTarget = SettingsHandler::sr6AtTarget;
        auto& pulses = SettingsHandler::sr6CalibrationUs;
        const auto& k = SettingsHandler::sr6Kinematics;
        if (!legStr && !valueStr && !strcmp(action, "disable")) {
            if (enabled) SettingsHandler::sr6ResetMotion = true;
            enabled = atTarget = false;
            return true;
        }
        if (!SettingsHandler::sr6Ready) return reject("Load valid geometry first");
        if (!legStr && !valueStr && !strcmp(action, "enable")) {
            if (!enabled) {
                memcpy(pulses, k.zeroUs, sizeof(pulses));
                enabled = true;
                atTarget = false;
            }
            return true;
        }
        if (!enabled) return reject("Enable calibration first");
        if (!legStr && !valueStr && !strcmp(action, "zero")) {
            memcpy(pulses, k.zeroUs, sizeof(pulses));
            atTarget = false;
            return true;
        }
        if (!legStr && !valueStr && !strcmp(action, "home")) {
            if (!k.solvePulses({}, pulses)) return reject("Unreachable home");
            atTarget = false;
            return true;
        }
        int i = parseLeg(legStr);
        if (i < 0 || !valueStr || !*valueStr) return reject("Invalid leg or missing value");
        char* end;
        double value = strtod(valueStr, &end);
        if (end == valueStr || *end || !isfinite(value) || fabs(value) > 2500)
            return reject("Invalid numeric value");
        if (!strcmp(action, "servo") || !strcmp(action, "jog")) {
            double us = !strcmp(action, "jog") ? pulses[i] + value : value;
            if (floor(us) != us || !k.rawPulseAllowed(i, (int)us))
                return reject("Pulse outside travel or arm window");
            pulses[i] = (int)us;
            atTarget = false;
            return true;
        }
        if (!atTarget || fabs(value) > 360) return reject("Wait for target and check angle");
        auto candidate = k;
        if (!strcmp(action, "sethome"))
            value = k.hornZeroFromJog(i, pulses[i] - k.zeroUs[i], k.usPerRad(), value);
        else if (strcmp(action, "sethornzero")) return reject("Unknown action");
        candidate.legs[i].hornZeroAngleDeg = value;
        candidate.finalize();
        if (!candidate.windowsAllow(pulses)) return reject("Reference outside arm window");
        return SettingsHandler::commitSR6(candidate);
    }
};
