#pragma once
#include <string.h>
#include <ArduinoJson.h>
#include "sr6Kinematics.h"
#include "sr6FollowLine.h"

namespace SR6Json {
    static const char* const names[] = {"LL","LR","UL","UR","PL","PR"};

    inline bool number(JsonVariantConst value, float& out) {
        if (!value.is<float>()) return false;
        out = value.as<float>();
        return isfinite(out) && fabsf(out) <= 10000;
    }

    inline bool vector(JsonVariantConst v, SR6Vec3& out, bool unit = false) {
        return v.is<JsonArrayConst>() && v.size() == 3 && number(v[0], out.x) &&
            number(v[1], out.y) && number(v[2], out.z) &&
            (!unit || fabsf(SR6Math::norm(out) - 1) < 0.0001f);
    }

    inline bool validServo(const SR6KinematicsSettings& k) {
        if (k.maxServoRangeDeg <= 0 || k.maxServoRangeDeg > 360) return false;
        if (!(k.deadCentreMarginDeg >= 0 && k.deadCentreMarginDeg <= k.MAX_DEAD_CENTRE_MARGIN_DEG)) return false;
        for (int zero : k.zeroUs) if (zero < k.MIN_US || zero > k.MAX_US) return false;
        return true;
    }

    inline void writeWindows(JsonObject out, const SR6Leg& leg) {
        if (leg.hasWindow) {
            JsonArray window = out["hornWindowDeg"].to<JsonArray>();
            window.add(leg.hornMinDeg);
            window.add(leg.hornMaxDeg);
        }
        if (leg.hasPulseWindow) {
            JsonArray pulses = out["pulseWindowUs"].to<JsonArray>();
            pulses.add(leg.pulseMinUs);
            pulses.add(leg.pulseMaxUs);
        }
    }

    inline void writeVec(JsonArray v, const SR6Vec3& in) {
        v.add(in.x); v.add(in.y); v.add(in.z);
    }

    inline const char* frameName(int8_t frame) {
        return frame == SR6_FRAME_WORLD ? "world" : frame == SR6_FRAME_RECEIVER ? "receiver" : names[frame];
    }

    inline void writeBoxes(JsonArray out, const SR6Box* boxes, int count) {
        for (int i = 0; i < count; i++) {
            JsonObject b = out.add<JsonObject>();
            // A char array would be stored by size, not up to the terminator.
            b["name"] = static_cast<const char*>(boxes[i].name);
            b["frame"] = frameName(boxes[i].frame);
            writeVec(b["min"].to<JsonArray>(), boxes[i].min);
            writeVec(b["max"].to<JsonArray>(), boxes[i].max);
        }
    }

    // zones: world or receiver frames; probes: receiver or a leg's link frame. Names 1-15 printable ASCII.
    inline bool readBoxes(JsonVariantConst in, SR6Box* boxes, int& count, int max, bool zones) {
        if (!in.is<JsonArrayConst>() || in.size() > (size_t)max) return false;
        count = 0;
        for (JsonVariantConst b : in.as<JsonArrayConst>()) {
            SR6Box& box = boxes[count];
            const char* name = b["name"].as<const char*>();
            const char* frame = b["frame"].as<const char*>();
            size_t length = name ? strlen(name) : 0;
            if (!b["name"].is<const char*>() || !length || length >= SR6_BOX_NAME || !frame) return false;
            for (size_t i = 0; i < length; i++) if (name[i] < 0x20 || name[i] > 0x7e) return false;
            memcpy(box.name, name, length + 1);
            box.frame = -3;
            if (!strcmp(frame, "world") && zones) box.frame = SR6_FRAME_WORLD;
            else if (!strcmp(frame, "receiver")) box.frame = SR6_FRAME_RECEIVER;
            else if (!zones) for (int i = 0; i < SR6_LEG_COUNT; i++) if (!strcmp(frame, names[i])) box.frame = i;
            if (box.frame == -3 || !vector(b["min"], box.min) || !vector(b["max"], box.max) ||
                !(box.min.x < box.max.x && box.min.y < box.max.y && box.min.z < box.max.z)) return false;
            count++;
        }
        return true;
    }

    inline void encode(JsonObject doc, const SR6KinematicsSettings& k) {
        const bool keepOut = k.zoneCount || k.probeCount;
        doc["version"] = 4;
        doc["units"] = "mm";
        doc["servo"]["maxServoRangeDeg"] = k.maxServoRangeDeg;
        for (int zero : k.zeroUs) doc["servo"]["zeroUs"].add(zero);
        doc["servo"]["deadCentreMarginDeg"] = k.deadCentreMarginDeg;
        JsonObject frame = doc["frame"].to<JsonObject>();
        writeVec(frame["strokeDir"].to<JsonArray>(), k.strokeDir);
        writeVec(frame["upDir"].to<JsonArray>(), k.upDir);
        writeVec(frame["surgeDir"].to<JsonArray>(), k.surgeDir);
        writeVec(frame["swayDir"].to<JsonArray>(), k.swayDir);
        writeVec(frame["pitchAxis"].to<JsonArray>(), k.pitchAxis);
        writeVec(frame["rollAxis"].to<JsonArray>(), k.rollAxis);
        JsonObject receiver = doc["receiver"].to<JsonObject>();
        writeVec(receiver["homePosition"].to<JsonArray>(), k.homePosition);
        JsonObject axes = receiver["axes"].to<JsonObject>();
        writeVec(axes["x"].to<JsonArray>(), k.recvX);
        writeVec(axes["y"].to<JsonArray>(), k.recvY);
        writeVec(axes["z"].to<JsonArray>(), k.recvZ);
        writeVec(receiver["tcpOffset"].to<JsonArray>(), k.tcpOffset);
        writeVec(receiver["tcpTiltDeg"].to<JsonArray>(), k.tcpTiltDeg);
        JsonObject tcode = doc["tcode"].to<JsonObject>();
        tcode["strokeHalfMm"] = k.strokeHalfMm;
        tcode["surgeHalfMm"] = k.surgeHalfMm;
        tcode["swayHalfMm"] = k.swayHalfMm;
        tcode["rollHalfDeg"] = k.rollHalfDeg;
        tcode["pitchHalfDeg"] = k.pitchHalfDeg;
        tcode["twistHalfDeg"] = k.twistHalfDeg;
        tcode["compensateTwist"] = k.compensateTwist;
        tcode["rotationCenter"] = k.rotateAboutPivot ? "pivot" : "tcp";
        JsonObject followLine = doc["followLine"].to<JsonObject>();
        followLine["enabled"] = k.followLineEnabled;
        writeVec(followLine["baseMm"].to<JsonArray>(), k.followLineBaseMm);
        followLine["lengthMm"] = k.followLineLengthMm;
        JsonArray legs = doc["legs"].to<JsonArray>();
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            const SR6Leg& l = k.legs[i];
            JsonObject leg = legs.add<JsonObject>();
            leg["name"] = names[i];
            writeVec(leg["servo"].to<JsonArray>(), l.servo);
            writeVec(leg["axis"].to<JsonArray>(), l.axis);
            leg["hornRadius"] = l.hornRadius;
            leg["hornZeroAngleDeg"] = l.hornZeroAngleDeg;
            writeWindows(leg, l);
            leg["linkLength"] = l.linkLength;
            writeVec(leg["platformJoint"].to<JsonArray>(), l.platformJoint);
            leg["pulseSign"] = (int)l.pulseSign;
            leg["homeTheta"] = l.homeTheta;
        }
        if (keepOut) {
            JsonObject c = doc["collision"].to<JsonObject>();
            c["marginMm"] = k.keepOutMarginMm;
            writeBoxes(c["zones"].to<JsonArray>(), k.zones, k.zoneCount);
            writeBoxes(c["probes"].to<JsonArray>(), k.probes, k.probeCount);
        }
    }

    // Decode only into a private candidate. Old files inherit device pulse settings.
    inline bool decode(JsonObjectConst json, SR6KinematicsSettings& k) {
        using namespace SR6Math;
        auto frame = json["frame"], receiver = json["receiver"], axes = receiver["axes"];
        auto t = json["tcode"], legs = json["legs"], servo = json["servo"];
        if ((json["version"] != 1 && json["version"] != 2 && json["version"] != 3 && json["version"] != 4) ||
            (json["version"] != 4 && !json["followLine"].isUnbound()) ||
            json["units"] != "mm" || !legs.is<JsonArrayConst>() || legs.size() != 6 ||
            !vector(frame["strokeDir"], k.strokeDir, true) || !vector(frame["upDir"], k.upDir, true) ||
            !vector(frame["surgeDir"], k.surgeDir, true) || !vector(frame["swayDir"], k.swayDir, true) ||
            !vector(frame["pitchAxis"], k.pitchAxis, true) || !vector(frame["rollAxis"], k.rollAxis, true) ||
            !vector(receiver["homePosition"], k.homePosition) || !vector(receiver["tcpOffset"], k.tcpOffset) ||
            !vector(axes["x"], k.recvX, true) || !vector(axes["y"], k.recvY, true) || !vector(axes["z"], k.recvZ, true) ||
            norm(sub(cross(k.recvX, k.recvY), k.recvZ)) > 0.0001f || fabsf(dot(k.recvX,k.recvY)) > 0.0001f ||
            norm(sub(k.strokeDir, k.recvZ)) > 0.0001f || fabsf(dot(k.strokeDir,k.upDir)) > 0.0001f ||
            !number(t["strokeHalfMm"], k.strokeHalfMm) || !number(t["surgeHalfMm"], k.surgeHalfMm) ||
            !number(t["swayHalfMm"], k.swayHalfMm) || !number(t["rollHalfDeg"], k.rollHalfDeg) ||
            !number(t["pitchHalfDeg"], k.pitchHalfDeg) || k.strokeHalfMm < 0 || k.surgeHalfMm < 0 ||
            k.swayHalfMm < 0 || k.rollHalfDeg < 0 || k.pitchHalfDeg < 0 ||
            (t["rotationCenter"] != "tcp" && t["rotationCenter"] != "pivot")) return false;
        k.rotateAboutPivot = t["rotationCenter"] == "pivot";
        if (!receiver["tcpTiltDeg"].isUnbound() && !vector(receiver["tcpTiltDeg"], k.tcpTiltDeg)) return false;
        if (!t["compensateTwist"].isUnbound()) {
            if (!t["compensateTwist"].is<bool>()) return false;
            k.compensateTwist = t["compensateTwist"].as<bool>();
        }
        if (!t["twistHalfDeg"].isUnbound() && (!number(t["twistHalfDeg"], k.twistHalfDeg) ||
            k.twistHalfDeg == 0 || fabsf(k.twistHalfDeg) > 360)) return false;
        if (k.compensateTwist && t["twistHalfDeg"].isUnbound()) return false;
        if (json["version"] == 4) {
            auto followLine = json["followLine"];
            if (!followLine.is<JsonObjectConst>() || !followLine["enabled"].is<bool>() ||
                !vector(followLine["baseMm"], k.followLineBaseMm) ||
                !number(followLine["lengthMm"], k.followLineLengthMm) ||
                k.followLineLengthMm < 0 || k.followLineLengthMm > 1000) return false;
            k.followLineEnabled = followLine["enabled"].as<bool>();
        } else {
            k.followLineEnabled = false;
            k.followLineBaseMm = {0, 0, 0};
            k.followLineLengthMm = 0;
        }
        if (!servo.isUnbound()) {
            if (!servo["maxServoRangeDeg"].is<int>() || !servo["zeroUs"].is<JsonArrayConst>() ||
                servo["zeroUs"].size() != 6) return false;
            k.maxServoRangeDeg = servo["maxServoRangeDeg"].as<int>();
            for (int i = 0; i < 6; ++i) {
                if (!servo["zeroUs"][i].is<int>()) return false;
                k.zeroUs[i] = servo["zeroUs"][i].as<int>();
            }
            auto margin = servo["deadCentreMarginDeg"];
            k.deadCentreMarginDeg = k.DEFAULT_DEAD_CENTRE_MARGIN_DEG;
            if (!margin.isUnbound() && !number(margin, k.deadCentreMarginDeg)) return false;
        }
        if (!validServo(k)) return false;
        for (int i = 0; i < 6; ++i) {
            auto leg = legs[i];
            SR6Leg& l = k.legs[i];
            if (leg["name"] != names[i] || !vector(leg["servo"], l.servo) ||
                !vector(leg["axis"], l.axis, true) || fabsf(dot(l.axis,k.strokeDir)) > 0.0001f ||
                fabsf(dot(l.axis,k.upDir)) > 0.0001f || !vector(leg["platformJoint"], l.platformJoint) ||
                !number(leg["hornRadius"], l.hornRadius) || l.hornRadius <= 0 ||
                !number(leg["linkLength"], l.linkLength) || l.linkLength <= 0 ||
                !number(leg["hornZeroAngleDeg"], l.hornZeroAngleDeg) ||
                (leg["pulseSign"] != 1 && leg["pulseSign"] != -1)) return false;
            l.pulseSign = leg["pulseSign"].as<int>();
            auto window = leg["hornWindowDeg"];
            l.hasWindow = !window.isUnbound();
            if (l.hasWindow && (!window.is<JsonArrayConst>() || window.size() != 2 ||
                !number(window[0], l.hornMinDeg) || !number(window[1], l.hornMaxDeg) ||
                l.hornMinDeg >= l.hornMaxDeg || l.hornMaxDeg - l.hornMinDeg > 360)) return false;
            auto pulses = leg["pulseWindowUs"];
            l.hasPulseWindow = !pulses.isUnbound();
            if (l.hasPulseWindow) {
                if (!pulses.is<JsonArrayConst>() || pulses.size() != 2 ||
                    !pulses[0].is<int>() || !pulses[1].is<int>()) return false;
                l.pulseMinUs = pulses[0].as<int>();
                l.pulseMaxUs = pulses[1].as<int>();
                if (l.pulseMinUs < k.MIN_US || l.pulseMaxUs > k.MAX_US || l.pulseMinUs >= l.pulseMaxUs) return false;
            }
        }
        auto collision = json["collision"];
        k.zoneCount = k.probeCount = 0;
        k.keepOutMarginMm = 0;
        if (!collision.isUnbound()) {
            // Boxes are fitted in the STL frame (orifice +Y); the editor converts older geometry first.
            if (!collision.is<JsonObjectConst>() || k.strokeDir.y < -1e-6f ||
                !number(collision["marginMm"], k.keepOutMarginMm) || k.keepOutMarginMm < 0 ||
                k.keepOutMarginMm > k.MAX_KEEP_OUT_MARGIN_MM ||
                !readBoxes(collision["zones"], k.zones, k.zoneCount, SR6_MAX_ZONES, true) ||
                !readBoxes(collision["probes"], k.probes, k.probeCount, SR6_MAX_PROBES, false)) return false;
        }
        k.finalize();
        return k.validHome() && SR6FollowLine::configValid(k);
    }
}
