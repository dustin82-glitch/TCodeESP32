#pragma once

#include "sr6Kinematics.h"

namespace SR6FollowLine {
    static constexpr int MAX_COLLISION_PAIR_CHECKS = 200000;
    static constexpr int MAX_EMITTED_PULSE_STEPS = 40;

    struct Plan {
        bool planned = false;
        bool admitted = false;
        bool limited = false;
        const char* hold = nullptr;
        float offsetScale = 1.0f;
        float angleScale = 1.0f;
        float lengthScale = 1.0f;
        float u = 0.0f;
        SR6Pose pose{};
        int us[SR6_LEG_COUNT] = {};
    };

    inline bool configValid(const SR6KinematicsSettings& k) {
        if (!k.followLineEnabled) return true;
        if (!isfinite(k.followLineLengthMm) || k.followLineLengthMm <= 0.0f ||
            k.followLineLengthMm > 1000.0f || !isfinite(k.followLineBaseMm.x) ||
            !isfinite(k.followLineBaseMm.y) || !isfinite(k.followLineBaseMm.z) ||
            !(k.keepOutMarginMm > 0.0f) ||
            k.keepOutMarginMm > SR6KinematicsSettings::MAX_KEEP_OUT_MARGIN_MM ||
            !(k.deadCentreMarginDeg > 0.0f) || !k.zoneCount || !k.probeCount)
            return false;
        bool worldZone = false, receiverZone = false, receiverProbe = false;
        bool linkProbe[SR6_LEG_COUNT] = {};
        for (int i = 0; i < k.zoneCount; ++i) {
            worldZone |= k.zones[i].frame == SR6_FRAME_WORLD;
            receiverZone |= k.zones[i].frame == SR6_FRAME_RECEIVER;
        }
        for (int i = 0; i < k.probeCount; ++i) {
            receiverProbe |= k.probes[i].frame == SR6_FRAME_RECEIVER;
            if (k.probes[i].frame >= 0 && k.probes[i].frame < SR6_LEG_COUNT)
                linkProbe[k.probes[i].frame] = true;
        }
        if (!worldZone || !receiverZone || !receiverProbe) return false;
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            if (!linkProbe[i] || !k.legs[i].hasWindow || !k.legs[i].hasPulseWindow) return false;
        return true;
    }

    inline bool safeConfigHandoff(const SR6KinematicsSettings& current, const SR6KinematicsSettings& proposed,
                                  const SR6MotionStatus& motion, bool advanced, bool calibration, bool reset,
                                  const int lastUs[SR6_LEG_COUNT], int lastTwist) {
        if (!advanced || calibration || reset || !motion.hasTarget || motion.hold.reason || motion.ramping ||
            lastTwist != 5000) return false;
        int oldHome[SR6_LEG_COUNT], newHome[SR6_LEG_COUNT];
        if (!current.solvePulses({}, oldHome) || !proposed.solvePulses({}, newHome)) return false;
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            if (lastUs[i] != oldHome[i] || lastUs[i] != newHome[i]) return false;
        const SR6Pose oldPose = current.poseFromCommand({});
        const SR6Pose newPose = proposed.poseFromCommand({});
        if (SR6Math::norm(SR6Math::sub(oldPose.pos, newPose.pos)) > 0.001f) return false;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                if (fabsf(oldPose.R.m[i][j] - newPose.R.m[i][j]) > 0.00001f) return false;
        return true;
    }

    inline bool makePose(const SR6KinematicsSettings& k, const SR6Command& cmd, float u,
                         float offsetScale, float angleScale, float lengthScale, SR6Pose& out) {
        using namespace SR6Math;
        if (!isfinite(u) || u < 0.0f || u > 1.0f || !isfinite(offsetScale) ||
            !isfinite(angleScale) || !isfinite(lengthScale)) return false;
        SR6Command nominalCommand{};
        nominalCommand.pitchDeg = cmd.pitchDeg * angleScale;
        nominalCommand.rollDeg = cmd.rollDeg * angleScale;
        SR6Pose nominal = k.poseFromCommand(nominalCommand);
        Mat3 tilt = k.tcpTiltRotation();
        Mat3 nominalAttachment = mul(nominal.R, tilt);
        SR6Vec3 d = unit(mul(nominalAttachment, SR6Vec3{0, 0, 1}));
        SR6Vec3 q = {-cmd.sway * offsetScale, 0, -cmd.surge * offsetScale};
        const float qd = dot(q, d);
        const float length = k.followLineLengthMm * lengthScale;
        const float discriminant = qd * qd + length * length - dot(q, q);
        if (!isfinite(discriminant) || discriminant < 0.0f) return false;
        const float a = -qd + sqrtf(discriminant);
        if (!isfinite(a) || a < 0.0f) return false;
        SR6Vec3 v = add(q, scale(d, a));
        if (fabsf(norm(v) - length) > 0.01f || norm(v) <= 1e-6f) return false;
        SR6Vec3 direction = unit(v);
        const float alignment = fmaxf(-1.0f, fminf(1.0f, dot(d, direction)));
        SR6Vec3 axis = cross(d, direction);
        const float axisLength = norm(axis);
        Mat3 shortest;
        if (axisLength <= 1e-6f) {
            if (alignment < 0.0f) return false;
            shortest = {{{1,0,0},{0,1,0},{0,0,1}}};
        } else {
            shortest = axisAngle(scale(axis, 1.0f / axisLength), atan2f(axisLength, alignment));
        }
        Mat3 spin = axisAngle({0, 0, 1}, cmd.twistDeg * DEG_TO_RAD_F);
        Mat3 attachment = mul(shortest, mul(nominalAttachment, spin));
        out.R = mul(attachment, mul(transpose(tilt), transpose(spin)));
        SR6Vec3 spunTcp = mul(spin, k.tcpOffset);
        out.pos = sub(add(k.followLineBaseMm, scale(direction, u * length)),
                      mul(out.R, spunTcp));
        return isfinite(out.pos.x) && isfinite(out.pos.y) && isfinite(out.pos.z);
    }

    inline bool solvePose(const SR6KinematicsSettings& k, const SR6Pose& pose,
                          int us[SR6_LEG_COUNT], SR6Hold* hold = nullptr) {
        using namespace SR6Math;
        if (hold) *hold = {};
        if (!k.validHome()) {
            if (hold) *hold = {"Invalid home"};
            return false;
        }
        float theta[SR6_LEG_COUNT];
        for (int i = 0; i < SR6_LEG_COUNT; ++i) {
            bool ok = false;
            theta[i] = k.solveLeg(i, k.platformJointWorld(i, pose), k.legs[i].homeTheta, ok);
            const char* reason = ok ? k.pulseLimit(i, theta[i]) : "Link reach";
            if (reason) {
                if (hold) *hold = {reason, i};
                return false;
            }
            us[i] = k.zeroUs[i] + k.pulseOffsetUs(i, theta[i], k.usPerRad());
        }
        if (!k.windowsAllow(us)) {
            if (hold) *hold = {"Arm window"};
            return false;
        }
        int probe, zone;
        if (k.keepOutHit(pose, theta, probe, zone)) {
            if (hold) *hold = {"Keep-out", k.probes[probe].frame >= 0 ? k.probes[probe].frame : -1, probe, zone};
            return false;
        }
        return true;
    }

    inline bool checkStroke(const SR6KinematicsSettings& k, const SR6Command& cmd,
                            float offsetScale, float angleScale, float lengthScale,
                            float sampleMm, int& pairBudget, const char*& reason) {
        if (!(sampleMm > 0.0f) || !isfinite(sampleMm)) {
            reason = "Invalid sample interval";
            return false;
        }
        const float length = k.followLineLengthMm * lengthScale;
        const int steps = (int)ceilf(length / sampleMm);
        if (steps < 1 || steps > 4096) {
            reason = "Stroke sample limit";
            return false;
        }
        const int pairCost = k.zoneCount * k.probeCount;
        if ((steps + 2) * pairCost > pairBudget) {
            reason = "Follow-line work limit";
            return false;
        }
        for (int i = 0; i <= steps; ++i) {
            SR6Pose pose;
            int pulses[SR6_LEG_COUNT];
            SR6Hold hold;
            if (!makePose(k, cmd, (float)i / steps, offsetScale, angleScale, lengthScale, pose)) {
                reason = "Invalid line geometry";
                return false;
            }
            if (pairBudget < pairCost) {
                reason = "Follow-line work limit";
                return false;
            }
            pairBudget -= pairCost;
            if (!solvePose(k, pose, pulses, &hold)) {
                reason = hold.reason ? hold.reason : "Invalid endpoint";
                return false;
            }
        }
        return true;
    }

    inline SR6Pose applyDelta(const SR6Pose& seed, const float x[6]) {
        using namespace SR6Math;
        SR6Pose pose;
        pose.pos = add(seed.pos, {x[0], x[1], x[2]});
        SR6Vec3 rotation = {x[3], x[4], x[5]};
        float angle = norm(rotation);
        Mat3 delta = angle < 1e-8f
            ? Mat3{{{1,0,0},{0,1,0},{0,0,1}}}
            : axisAngle(scale(rotation, 1.0f / angle), angle);
        pose.R = mul(delta, seed.R);
        return pose;
    }

    inline bool residuals(const SR6KinematicsSettings& k, const int pulses[SR6_LEG_COUNT],
                          const SR6Pose& pose, float out[SR6_LEG_COUNT]) {
        for (int i = 0; i < SR6_LEG_COUNT; ++i) {
            if (!k.rawPulseAllowed(i, pulses[i])) return false;
            float theta = (pulses[i] - k.zeroUs[i]) * (float)k.legs[i].pulseSign / k.usPerRad();
            SR6Vec3 joint = k.platformJointWorld(i, pose);
            SR6Vec3 tip = k.hornTip(i, theta);
            out[i] = SR6Math::norm(SR6Math::sub(joint, tip)) - k.legs[i].linkLength;
            if (!isfinite(out[i])) return false;
        }
        return true;
    }

    inline bool solveLinear(float a[6][7], float x[6]) {
        for (int col = 0; col < 6; ++col) {
            int pivot = col;
            for (int row = col + 1; row < 6; ++row)
                if (fabsf(a[row][col]) > fabsf(a[pivot][col])) pivot = row;
            if (fabsf(a[pivot][col]) < 1e-8f) return false;
            if (pivot != col)
                for (int j = col; j < 7; ++j) {
                    float tmp = a[col][j]; a[col][j] = a[pivot][j]; a[pivot][j] = tmp;
                }
            float divisor = a[col][col];
            for (int j = col; j < 7; ++j) a[col][j] /= divisor;
            for (int row = 0; row < 6; ++row) {
                if (row == col) continue;
                float factor = a[row][col];
                for (int j = col; j < 7; ++j) a[row][j] -= factor * a[col][j];
            }
        }
        for (int i = 0; i < 6; ++i) x[i] = a[i][6];
        return true;
    }

    // Local numerical forward kinematics, seeded only from a previously established pose.
    inline bool forwardPose(const SR6KinematicsSettings& k, const int pulses[SR6_LEG_COUNT],
                            const SR6Pose& seed, SR6Pose& out, SR6Hold* hold = nullptr) {
        using namespace SR6Math;
        float x[6] = {};
        float f[SR6_LEG_COUNT];
        bool converged = false;
        for (int iteration = 0; iteration < 16; ++iteration) {
            SR6Pose pose = applyDelta(seed, x);
            if (!residuals(k, pulses, pose, f)) {
                if (hold) *hold = {"Pulse window"};
                return false;
            }
            float error = 0;
            for (float value : f) error = fmaxf(error, fabsf(value));
            if (error <= 0.02f) { out = pose; converged = true; break; }
            float jacobian[6][7] = {};
            for (int col = 0; col < 6; ++col) {
                float step = col < 3 ? 0.01f : 0.0001f;
                float perturbed[6];
                for (int j = 0; j < 6; ++j) perturbed[j] = x[j];
                perturbed[col] += step;
                float shifted[SR6_LEG_COUNT];
                if (!residuals(k, pulses, applyDelta(seed, perturbed), shifted)) return false;
                for (int row = 0; row < 6; ++row)
                    jacobian[row][col] = (shifted[row] - f[row]) / step;
            }
            for (int row = 0; row < 6; ++row) jacobian[row][6] = -f[row];
            float delta[6];
            if (!solveLinear(jacobian, delta)) {
                if (hold) *hold = {"Forward kinematics singular"};
                return false;
            }
            for (int j = 0; j < 3; ++j) delta[j] = fmaxf(-20.0f, fminf(20.0f, delta[j]));
            for (int j = 3; j < 6; ++j) delta[j] = fmaxf(-0.25f, fminf(0.25f, delta[j]));
            for (int j = 0; j < 6; ++j) x[j] += delta[j];
        }
        if (!converged) {
            if (hold) *hold = {"Forward kinematics did not converge"};
            return false;
        }
        float theta[SR6_LEG_COUNT];
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            theta[i] = (pulses[i] - k.zeroUs[i]) * (float)k.legs[i].pulseSign / k.usPerRad();
        int probe, zone;
        if (k.keepOutHit(out, theta, probe, zone)) {
            if (hold) *hold = {"Keep-out", k.probes[probe].frame >= 0 ? k.probes[probe].frame : -1, probe, zone};
            return false;
        }
        return true;
    }

    inline bool samePose(const SR6Pose& a, const SR6Pose& b) {
        using namespace SR6Math;
        if (norm(sub(a.pos, b.pos)) > 0.1f) return false;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                if (fabsf(a.R.m[i][j] - b.R.m[i][j]) > 0.001f) return false;
        return true;
    }

    inline bool checkPulseTransition(const SR6KinematicsSettings& k, const int from[7],
                                     const int to[7], const SR6Pose& start,
                                     SR6Pose& end, const char*& reason) {
        int steps = 0;
        for (int i = 0; i < SR6_LEG_COUNT; ++i) steps = (int)fmaxf((float)steps, (float)abs(to[i] - from[i]));
        if (steps > MAX_EMITTED_PULSE_STEPS) {
            reason = "Pulse transition sample limit";
            return false;
        }
        end = start;
        SR6Pose previous = start;
        for (int n = 1; n <= steps; ++n) {
            int pulses[SR6_LEG_COUNT];
            for (int i = 0; i < SR6_LEG_COUNT; ++i)
                pulses[i] = from[i] + (int)lroundf((to[i] - from[i]) * (float)n / steps);
            SR6Hold hold;
            SR6Pose current;
            if (!forwardPose(k, pulses, previous, current, &hold)) {
                reason = hold.reason ? hold.reason : "Forward kinematics rejected";
                return false;
            }
            previous = current;
        }
        end = previous;
        return true;
    }

    // Coverage is configured receiver/link probes versus world/receiver zones at each
    // 0.5 mm stroke sample and each emitted <=1 us pulse step. This is not STL checking:
    // it does not test probe-probe, arm-arm, or arbitrary obstacle collisions.
    // Every candidate is evaluated over the full line before selecting the least-limited one.
    inline Plan plan(const SR6KinematicsSettings& k, const SR6Command& cmd, float u,
                     float sampleMm = 0.5f) {
        Plan out;
        out.u = u;
        if (!k.followLineEnabled || !configValid(k)) {
            out.hold = "Follow-line configuration";
            return out;
        }
        static const float candidates[][3] = {
            {1,1,1}, {.75f,1,1}, {.5f,1,1}, {.25f,1,1}, {0,1,1},
            {0,.75f,1}, {0,.5f,1}, {0,.25f,1}, {0,0,1},
            {0,0,.75f}, {0,0,.5f}, {0,0,.25f}, {0,0,.125f}
        };
        out.planned = true;
        int pairBudget = MAX_COLLISION_PAIR_CHECKS;
        for (const auto& candidate : candidates) {
            const char* reason = nullptr;
            if (!checkStroke(k, cmd, candidate[0], candidate[1], candidate[2], sampleMm, pairBudget, reason)) {
                out.hold = reason;
                continue;
            }
            if (pairBudget < k.zoneCount * k.probeCount) {
                out.hold = "Follow-line work limit";
                continue;
            }
            pairBudget -= k.zoneCount * k.probeCount;
            if (!makePose(k, cmd, u, candidate[0], candidate[1], candidate[2], out.pose) ||
                !solvePose(k, out.pose, out.us, nullptr)) {
                out.hold = "Target solve";
                continue;
            }
            out.admitted = true;
            out.offsetScale = candidate[0];
            out.angleScale = candidate[1];
            out.lengthScale = candidate[2];
            out.limited = candidate[0] != 1.0f || candidate[1] != 1.0f || candidate[2] != 1.0f;
            out.hold = nullptr;
            return out;
        }
        return out;
    }
}
