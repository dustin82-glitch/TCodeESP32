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

    static bool reply(const JsonDocument& doc) {
        String text;
        if (doc.overflowed() || serializeJson(doc, text) != measureJson(doc))
            return reject("Cannot serialize SR6 reply");
        LogHandler::rawJsonLine(text);
        return true;
    }

    // Caller holds sr6Mutex. Never infer Home from the calibration target pulses.
    static bool atKnownHomeOutputs() {
        if (!SettingsHandler::sr6Ready || SettingsHandler::sr6CalibrationMode ||
            SettingsHandler::sr6ResetMotion || SettingsHandler::sr6Motion.hold.reason ||
            SettingsHandler::sr6Motion.ramping)
            return false;
        int home[SR6_LEG_COUNT];
        if (!SettingsHandler::sr6Kinematics.solvePulses({}, home) || !SettingsHandler::sr6LastUs[0])
            return false;
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            if (SettingsHandler::sr6LastUs[i] != home[i]) return false;
        return true;
    }

    static bool atHome() {
        const auto& m = SettingsHandler::sr6Motion;
        const auto& c = m.target;
        return SettingsFactory::getInstance()->getSr6AdvancedKinematics() &&
            m.hasTarget && atKnownHomeOutputs() &&
            !c.stroke && !c.surge && !c.sway && !c.pitchDeg && !c.rollDeg && !c.twistDeg;
    }

    static bool patchGeometry(JsonObject doc, const char* key, JsonVariantConst value) {
        if (!strcmp(key, "followLine")) return doc[key].set(value);
        if (!strcmp(key, "hornZeroAngleDeg")) {
            if (!value.is<JsonArrayConst>() || value.size() != SR6_LEG_COUNT) return false;
            for (int i = 0; i < SR6_LEG_COUNT; ++i)
                if (!doc["legs"][i][key].set(value[i])) return false;
            return true;
        }
        for (const char* section : {"receiver", "tcode", "servo", "followLine"}) {
            JsonObject fields = doc[section];
            if (!fields[key].isUnbound() && !fields[key].is<JsonObject>())
                return fields[key].set(value);
        }
        if (strlen(key) < 4 || key[2] != '.') return false;
        char name[] = {key[0], key[1], 0};
        int i = parseLeg(name);
        if (i < 0) return false;
        JsonObject leg = doc["legs"][i];
        key += 3;
        if (!strcmp(key, "pulseWindowUs") || !strcmp(key, "hornWindowDeg")) {
            if (value.isNull()) leg.remove(key);
            else return leg[key].set(value);
            return true;
        }
        return strcmp(key, "name") && strcmp(key, "homeTheta") && !leg[key].isUnbound() && leg[key].set(value);
    }

public:
    static bool geometry(const char* input) {
        std::unique_lock<std::mutex> lock(SettingsHandler::sr6Mutex);
        if (!SettingsHandler::sr6Ready) return reject("Load valid geometry first");
        JsonDocument doc;
        SR6Json::encode(doc.to<JsonObject>(), SettingsHandler::sr6Kinematics);
        if (!strcmp(input, "get")) {
            lock.unlock();
            return reply(doc);
        }
        const char* sep = strchr(input, ':');
        char key[32] = {};
        if (!sep || sep == input || sep - input >= (int)sizeof(key) || !sep[1])
            return reject("Use #sr6-geo:<field>:<compact JSON value>");
        memcpy(key, input, sep - input);
        const char* value = sep + 1;
        const bool followLineObject = !strcmp(key, "followLine") && value[0] == '{';
        const char* valueEnd = value + strlen(value);
        while (valueEnd > value && (valueEnd[-1] == ' ' || valueEnd[-1] == '\t')) --valueEnd;
        JsonDocument update;
        // The JSON reader may stop at a closing bracket instead of consuming the whole token.
        if ((followLineObject && valueEnd[-1] != '}') ||
            (!followLineObject && (strpbrk(value, "{}") || (strchr(value, ']') && strchr(value, ']')[1]))) ||
            deserializeJson(update, value) || update.overflowed() ||
            !patchGeometry(doc.as<JsonObject>(), key, update.as<JsonVariantConst>()) || doc.overflowed())
            return reject("Invalid SR6 field or value");
        std::unique_ptr<SR6KinematicsSettings> owner(new (std::nothrow) SR6KinematicsSettings());
        if (!owner) return reject("Out of memory");
        SR6KinematicsSettings& candidate = *owner;
        if (!SR6Json::decode(doc.as<JsonObjectConst>(), candidate))
            return reject("Invalid SR6 geometry, limits or Home");
        const bool disableOnly = !strcmp(key, "followLine") &&
            SettingsHandler::sr6Kinematics.followLineEnabled && !candidate.followLineEnabled &&
            candidate.followLineLengthMm == SettingsHandler::sr6Kinematics.followLineLengthMm &&
            candidate.followLineBaseMm.x == SettingsHandler::sr6Kinematics.followLineBaseMm.x &&
            candidate.followLineBaseMm.y == SettingsHandler::sr6Kinematics.followLineBaseMm.y &&
            candidate.followLineBaseMm.z == SettingsHandler::sr6Kinematics.followLineBaseMm.z;
        if (!atHome() && !(disableOnly && atKnownHomeOutputs()))
            return reject("Stop streams and return to settled advanced Home first");
        doc.clear();
        if (!SettingsHandler::commitSR6(candidate)) return false;
        lock.unlock();
        LogHandler::raw("SR6 geometry saved: %s\n", key);
        return true;
    }

    static void status(JsonObject out) {
        std::lock_guard<std::mutex> lock(SettingsHandler::sr6Mutex);
        const auto& k = SettingsHandler::sr6Kinematics;
        out["ready"] = bool(SettingsHandler::sr6Ready);
        out["enabled"] = SettingsHandler::sr6CalibrationMode;
        out["atTarget"] = SettingsHandler::sr6AtTarget;
        out["usPerRad"] = k.usPerRad();
        const bool advanced = SettingsFactory::getInstance()->getSr6AdvancedKinematics();
        out["advancedKinematics"] = advanced;
        out["deadCentreMarginDeg"] = k.deadCentreMarginDeg;
        out["maxServoRangeDeg"] = k.maxServoRangeDeg;
        const auto& motion = SettingsHandler::sr6Motion;
        out["frame"] = motion.global ? "global" : "tool";
        out["ramping"] = motion.ramping;
        out["holdReason"] = motion.hold.reason;
        out["heldLeg"] = motion.hold.leg >= 0 ? SR6Json::names[motion.hold.leg] : nullptr;
        // const char* is copied (a char array would be linked as a literal).
        const bool keepOut = motion.hold.probe >= 0 && motion.hold.probe < k.probeCount &&
            motion.hold.zone >= 0 && motion.hold.zone < k.zoneCount;
        out["keepOutProbe"] = keepOut ? static_cast<const char*>(k.probes[motion.hold.probe].name) : nullptr;
        out["keepOutZone"] = keepOut ? static_cast<const char*>(k.zones[motion.hold.zone].name) : nullptr;
        out["keepOutBoxes"] = k.zoneCount + k.probeCount;
        out["atHome"] = atHome();
        JsonObject followLine = out["followLine"].to<JsonObject>();
        followLine["enabled"] = k.followLineEnabled;
        followLine["planned"] = motion.followLinePlanned;
        followLine["admitted"] = motion.followLineAdmitted;
        followLine["limited"] = motion.followLineLimited;
        followLine["hold"] = motion.followLineHold;
        followLine["offsetScale"] = motion.followLineOffsetScale;
        followLine["angleScale"] = motion.followLineAngleScale;
        followLine["lengthScale"] = motion.followLineLengthScale;
        followLine["u"] = motion.followLineU;
        out["target"] = nullptr;
        if (advanced && SettingsHandler::sr6Ready && !SettingsHandler::sr6CalibrationMode && motion.hasTarget) {
            using namespace SR6Math;
            const auto& cmd = motion.target;
            SR6Pose pose;
            bool targetAvailable = true;
            if (k.followLineEnabled)
                targetAvailable = motion.followLineAdmitted && SR6FollowLine::makePose(k, cmd, motion.followLineU,
                    motion.followLineOffsetScale, motion.followLineAngleScale, motion.followLineLengthScale, pose);
            else
                pose = k.poseFromCommand(cmd);
            if (targetAvailable) {
                auto spin = axisAngle({0, 0, 1}, cmd.twistDeg * DEG_TO_RAD_F);
                auto tcp = add(pose.pos, mul(pose.R, mul(spin, k.tcpOffset)));
                JsonObject target = out["target"].to<JsonObject>();
                JsonArray xyz = target["tcp"].to<JsonArray>();
                xyz.add(tcp.x); xyz.add(tcp.y); xyz.add(tcp.z);
                target["pitchDeg"] = cmd.pitchDeg * (k.followLineEnabled ? motion.followLineAngleScale : 1.0f);
                target["rollDeg"] = cmd.rollDeg * (k.followLineEnabled ? motion.followLineAngleScale : 1.0f);
            }
        }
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
            SR6Json::writeWindows(l, leg);
            l["homeThetaDeg"] = leg.homeTheta * SR6Math::RAD_TO_DEG_F;
            l["homeAngleDeg"] = k.pinAngleDeg(i, leg.homeTheta);
            l["homeUs"] = k.zeroUs[i] + k.pulseOffsetUs(i, leg.homeTheta, k.usPerRad());
            l["homeReachable"] = SettingsHandler::sr6Ready && leg.homeReachable && k.pulseAllowed(i, leg.homeTheta);
            const int last = SettingsHandler::sr6LastUs[i];
            if (last) {
                l["lastUs"] = last;
                l["lastAngleDeg"] = k.pinAngleDeg(i, (last - k.zeroUs[i]) * (float)leg.pulseSign / k.usPerRad());
            } else {
                l["lastUs"] = nullptr;
                l["lastAngleDeg"] = nullptr;
            }
        }
    }

    static bool command(const char* action, const char* legStr, const char* valueStr) {
        if (!action || !*action) return reject("Missing action");
        if (!strcmp(action,"status") && !legStr && !valueStr) {
            JsonDocument doc;
            status(doc.to<JsonObject>());
            return reply(doc);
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
            if (k.followLineEnabled) return reject("Disable follow-line before calibration");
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
        std::unique_ptr<SR6KinematicsSettings> owner(new (std::nothrow) SR6KinematicsSettings(k));
        if (!owner) return reject("Out of memory");
        SR6KinematicsSettings& candidate = *owner;
        if (!strcmp(action, "sethome"))
            value = k.hornZeroFromJog(i, pulses[i] - k.zeroUs[i], k.usPerRad(), value);
        else if (strcmp(action, "sethornzero")) return reject("Unknown action");
        candidate.legs[i].hornZeroAngleDeg = value;
        candidate.finalize();
        if (!candidate.windowsAllow(pulses)) return reject("Reference outside arm window");
        return SettingsHandler::commitSR6(candidate);
    }
};
