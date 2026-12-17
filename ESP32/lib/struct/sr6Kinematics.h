#pragma once
// SR6 full six-leg rotary inverse kinematics.
//
// Pure C++ (no Arduino dependencies) so the identical code can be compiled and
// tested on a PC (tools/sr6-editor/test) and is a 1:1 port of
// tools/sr6-editor/sr6-ik.js, which drives the browser editor.
//
// Base frame (mm): the SR6 Base Beta1A STL frame. X across the machine
// (-X = L-frame side), Y along the base (orifice points -Y), Z up from the base plate.
// Each leg: servo axis point S, unit axis u, horn radius r, horn direction d0 when the
// servo sits at its ZERO pulse, link length L and the receiver-frame joint P.
// Horn angle theta is a right-hand rotation about u measured from d0. The link
// constraint |S + r(cos(th) d0 + sin(th) (u x d0)) - Pw| = L reduces to
// a cos(th) + b sin(th) = c. Each linkage stays on its assembled branch.

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#define SR6_LEG_COUNT 6

struct SR6Vec3 {
    float x, y, z;
};

namespace SR6Math {
    static inline SR6Vec3 add(const SR6Vec3& a, const SR6Vec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    static inline SR6Vec3 sub(const SR6Vec3& a, const SR6Vec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    static inline SR6Vec3 scale(const SR6Vec3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
    static inline float dot(const SR6Vec3& a, const SR6Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
    static inline SR6Vec3 cross(const SR6Vec3& a, const SR6Vec3& b) {
        return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
    }
    static inline float norm(const SR6Vec3& a) { return sqrtf(dot(a, a)); }
    static inline SR6Vec3 unit(const SR6Vec3& a) {
        float n = norm(a);
        return n > 0.0f ? scale(a, 1.0f / n) : SR6Vec3{ 0, 0, 0 };
    }
    struct Mat3 { float m[3][3]; };
    static inline SR6Vec3 mul(const Mat3& M, const SR6Vec3& a) {
        return {
            M.m[0][0] * a.x + M.m[0][1] * a.y + M.m[0][2] * a.z,
            M.m[1][0] * a.x + M.m[1][1] * a.y + M.m[1][2] * a.z,
            M.m[2][0] * a.x + M.m[2][1] * a.y + M.m[2][2] * a.z };
    }
    static inline SR6Vec3 mulT(const Mat3& M, const SR6Vec3& a) {
        return {
            M.m[0][0] * a.x + M.m[1][0] * a.y + M.m[2][0] * a.z,
            M.m[0][1] * a.x + M.m[1][1] * a.y + M.m[2][1] * a.z,
            M.m[0][2] * a.x + M.m[1][2] * a.y + M.m[2][2] * a.z };
    }
    static inline Mat3 transpose(const Mat3& A) {
        Mat3 T;
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) T.m[i][j] = A.m[j][i];
        return T;
    }
    static inline Mat3 mul(const Mat3& A, const Mat3& B) {
        Mat3 R;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                R.m[i][j] = A.m[i][0] * B.m[0][j] + A.m[i][1] * B.m[1][j] + A.m[i][2] * B.m[2][j];
        return R;
    }
    // Rodrigues rotation about a unit axis.
    static inline Mat3 axisAngle(const SR6Vec3& u, float th) {
        float c = cosf(th), s = sinf(th), t = 1.0f - c;
        Mat3 R;
        R.m[0][0] = t * u.x * u.x + c;       R.m[0][1] = t * u.x * u.y - s * u.z; R.m[0][2] = t * u.x * u.z + s * u.y;
        R.m[1][0] = t * u.x * u.y + s * u.z; R.m[1][1] = t * u.y * u.y + c;       R.m[1][2] = t * u.y * u.z - s * u.x;
        R.m[2][0] = t * u.x * u.z - s * u.y; R.m[2][1] = t * u.y * u.z + s * u.x; R.m[2][2] = t * u.z * u.z + c;
        return R;
    }
    static inline float wrapPi(float a) { return atan2f(sinf(a), cosf(a)); }
    static const float DEG_TO_RAD_F = 0.017453292519943295f;
    static const float RAD_TO_DEG_F = 57.29577951308232f;
}

struct SR6Leg {
    SR6Vec3 servo;              // servo axis point, base frame (mm)
    SR6Vec3 axis;               // unit rotation axis (+theta = right-hand about this)
    float hornRadius;           // mm, axis to link pin
    float hornZeroAngleDeg;     // horn pin direction at the ZERO pulse (see hornDirFromAngle)
    bool hasWindow = false;
    float hornMinDeg = 0, hornMaxDeg = 0;
    bool hasPulseWindow = false;
    int pulseMinUs = 0, pulseMaxUs = 0;
    float linkLength;           // mm, pin to pin (3D)
    SR6Vec3 platformJoint;      // link joint in the receiver frame (mm)
    int8_t pulseSign;           // +1: pulse increases with +theta
    // Derived by SR6KinematicsSettings::finalize()
    SR6Vec3 hornZeroDir;
    float homeTheta;
    bool homeReachable;
};

struct SR6Command {
    float stroke, surge, sway;  // mm along strokeDir/surgeDir/swayDir
    float rollDeg, pitchDeg, twistDeg; // separate T-wist spindle, not platform yaw
    bool global = false;
};

struct SR6Pose {
    SR6Math::Mat3 R;            // receiver frame -> base frame
    SR6Vec3 pos;                // receiver origin (main pivot) in base frame
};

struct SR6Hold {
    const char* reason = nullptr;
    int leg = -1;
    int probe = -1, zone = -1;  // keep-out hold: indices into probes[] / zones[]
};

// Keep-out box, axis-aligned in its frame (mm): the base ("world"), the receiver, or a leg's link frame
// (origin at the horn pin, x toward the receiver joint, y = the servo axis made perpendicular to x).
static constexpr int8_t SR6_FRAME_WORLD = -2, SR6_FRAME_RECEIVER = -1;
#define SR6_MAX_ZONES 32
#define SR6_MAX_PROBES 24
#define SR6_BOX_NAME 16
struct SR6Box {
    char name[SR6_BOX_NAME];
    int8_t frame;
    SR6Vec3 min, max;
};

struct SR6OrientedBox {
    SR6Vec3 c;
    SR6Math::Mat3 R;            // columns = box axes in the base frame
    float h[3];
    float r;
};

namespace SR6KeepOut {
    static inline float at(const SR6Vec3& v, int k) { return k == 0 ? v.x : k == 1 ? v.y : v.z; }
    static inline SR6OrientedBox place(const SR6Math::Mat3& R, const SR6Vec3& o, const SR6Box& b) {
        SR6OrientedBox out;
        SR6Vec3 centre = SR6Math::scale(SR6Math::add(b.min, b.max), 0.5f);
        out.c = SR6Math::add(o, SR6Math::mul(R, centre));
        out.R = R;
        out.h[0] = (b.max.x - b.min.x) * 0.5f; out.h[1] = (b.max.y - b.min.y) * 0.5f; out.h[2] = (b.max.z - b.min.z) * 0.5f;
        out.r = sqrtf(out.h[0] * out.h[0] + out.h[1] * out.h[1] + out.h[2] * out.h[2]);
        return out;
    }
    // Separating-axis test (Ericson, Real-Time Collision Detection 4.4.1), as boxesOverlap in sr6-ik.js. Touching overlaps.
    static inline bool overlap(const SR6OrientedBox& a, const SR6OrientedBox& b) {
        SR6Vec3 d = SR6Math::sub(b.c, a.c);
        if (SR6Math::dot(d, d) > (a.r + b.r) * (a.r + b.r)) return false;
        float R[3][3], AR[3][3], t[3];
        for (int i = 0; i < 3; i++) {
            t[i] = d.x * a.R.m[0][i] + d.y * a.R.m[1][i] + d.z * a.R.m[2][i];
            for (int j = 0; j < 3; j++) {
                R[i][j] = a.R.m[0][i] * b.R.m[0][j] + a.R.m[1][i] * b.R.m[1][j] + a.R.m[2][i] * b.R.m[2][j];
                AR[i][j] = fabsf(R[i][j]) + 1e-6f;
            }
        }
        for (int i = 0; i < 3; i++)
            if (fabsf(t[i]) > a.h[i] + b.h[0] * AR[i][0] + b.h[1] * AR[i][1] + b.h[2] * AR[i][2]) return false;
        for (int j = 0; j < 3; j++)
            if (fabsf(t[0] * R[0][j] + t[1] * R[1][j] + t[2] * R[2][j]) > a.h[0] * AR[0][j] + a.h[1] * AR[1][j] + a.h[2] * AR[2][j] + b.h[j]) return false;
        for (int i = 0; i < 3; i++) {
            int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            for (int j = 0; j < 3; j++) {
                int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
                if (fabsf(t[i2] * R[i1][j] - t[i1] * R[i2][j]) > a.h[i1] * AR[i2][j] + a.h[i2] * AR[i1][j] + b.h[j1] * AR[i][j2] + b.h[j2] * AR[i][j1]) return false;
            }
        }
        return true;
    }
}

struct SR6MotionStatus {
    SR6Command target{};
    SR6Hold hold;
    bool hasTarget = false;
    bool global = false;
    bool ramping = false;
    bool followLinePlanned = false;
    bool followLineAdmitted = false;
    bool followLineLimited = false;
    const char* followLineHold = nullptr;
    float followLineOffsetScale = 1.0f;
    float followLineAngleScale = 1.0f;
    float followLineLengthScale = 1.0f;
    float followLineU = 0.0f;
};

struct SR6Solution {
    float theta[SR6_LEG_COUNT]; // radians from the ZERO horn direction
    bool ok[SR6_LEG_COUNT];     // false = pose unreachable for this leg (theta is the clamped nearest)
    bool allOk;
    SR6Hold hold;
};

struct SR6KinematicsSettings
{
    static constexpr int MIN_US = 500, MAX_US = 2500;
    static constexpr float DEFAULT_DEAD_CENTRE_MARGIN_DEG = 10.0f, MAX_DEAD_CENTRE_MARGIN_DEG = 45.0f;
    int maxServoRangeDeg = 270;
    int zeroUs[SR6_LEG_COUNT] = {1500, 1500, 1500, 1500, 1500, 1500};
    // Horn rotation kept between every arm and the point where it lines up with its link.
    float deadCentreMarginDeg = DEFAULT_DEAD_CENTRE_MARGIN_DEG;
    int usPerRad() const { return 114592 / maxServoRangeDeg; }
    // Axis conventions (base frame unit vectors)
    SR6Vec3 strokeDir, upDir, surgeDir, swayDir, pitchAxis, rollAxis;
    // Receiver
    SR6Vec3 homePosition;       // main pivot at T-Code neutral
    SR6Vec3 recvX, recvY, recvZ;// receiver STL axes expressed in the base frame
    SR6Vec3 tcpOffset;          // orifice in receiver frame
    SR6Vec3 tcpTiltDeg;         // tool-frame tilt about receiver X,Y,Z (deg, Euler XYZ: R = Rx*Ry*Rz)
    // T-Code scaling (half ranges) and rotation centre
    float strokeHalfMm, surgeHalfMm, swayHalfMm, rollHalfDeg, pitchHalfDeg;
    float twistHalfDeg = 90;
    bool compensateTwist = false;
    bool rotateAboutPivot;      // false = rotate about the TCP (orifice)
    bool followLineEnabled = false;
    SR6Vec3 followLineBaseMm = {0, 0, 0};
    float followLineLengthMm = 0;
    SR6Leg legs[SR6_LEG_COUNT];
    // Keep-out (geometry v3 "collision"): every probe is tested against every zone in a different frame.
    // Zones are world or receiver boxes, probes receiver or link boxes; margins are built into the zones.
    static constexpr float MAX_KEEP_OUT_MARGIN_MM = 100.0f;
    float keepOutMarginMm = 0;
    int zoneCount = 0, probeCount = 0;
    SR6Box zones[SR6_MAX_ZONES];
    SR6Box probes[SR6_MAX_PROBES];
    bool homeClear = true;

    SR6KinematicsSettings() { setDefaults(); }

    // Defaults measured from the SR6 Beta STLs + the stock firmware constants.
    void setDefaults() {
        const float zs = 41.5f;
        const float pivotZ = zs + 162.48f;
        strokeDir = { 0, -1, 0 };
        upDir = { 0, 0, 1 };
        surgeDir = { 0, 0, -1 };
        swayDir = { -1, 0, 0 };
        pitchAxis = { 1, 0, 0 };
        rollAxis = { 0, 0, 1 };
        homePosition = { 0, 15.0f, pivotZ };
        recvX = { -1, 0, 0 };
        recvY = { 0, 0, -1 };
        recvZ = { 0, -1, 0 };
        tcpOffset = { 0, 0, 60.13f };
        tcpTiltDeg = { 0, 0, 0 };
        strokeHalfMm = 60.0f; surgeHalfMm = 30.0f; swayHalfMm = 30.0f;
        rollHalfDeg = 26.6f; pitchHalfDeg = 25.0f;
        rotateAboutPivot = false;
        followLineEnabled = false;
        followLineBaseMm = {0, 0, 0};
        followLineLengthMm = 0;
        keepOutMarginMm = 0;
        zoneCount = probeCount = 0;
        // Links attach outside the 140 mm wide receiver body: lower link inner (72), upper outer (76).
        // Pitch servos sit back-to-back (shafts at +-7.5); the pitch link rides the outboard face of the pitcher.
        const float lowerX = 72.0f, upperX = 76.0f, pitchHornX = 13.25f, pitchJointX = 73.25f;
        setLeg(0, { -lowerX, 30, zs }, { -1, 0, 0 }, 50, 180, 175, { lowerX, 0, 0 }, -1);
        setLeg(1, {  lowerX, 30, zs }, {  1, 0, 0 }, 50, 180, 175, { -lowerX, 0, 0 }, -1);
        setLeg(2, { -upperX, 0, zs }, { -1, 0, 0 }, 50, 0, 175, { upperX, 0, 0 }, -1);
        setLeg(3, {  upperX, 0, zs }, {  1, 0, 0 }, 50, 0, 175, { -upperX, 0, 0 }, -1);
        // Pitch pins installed 19.26 deg above flat to suit the 175 mm top links at neutral.
        setLeg(4, { -pitchHornX, -30, zs }, {  1, 0, 0 }, 75, 19.26f, 175, {  pitchJointX, -14.24f, 53.13f }, -1);
        setLeg(5, {  pitchHornX, -30, zs }, { -1, 0, 0 }, 75, 19.26f, 175, { -pitchJointX, -14.24f, 53.13f }, -1);
        finalize();
    }

    void setLeg(int i, SR6Vec3 servo, SR6Vec3 axis, float r, float hornZeroDeg, float L, SR6Vec3 joint, int8_t sign) {
        legs[i].servo = servo; legs[i].axis = axis; legs[i].hornRadius = r; legs[i].hornZeroAngleDeg = hornZeroDeg;
        legs[i].hasWindow = false;
        legs[i].hasPulseWindow = false;
        legs[i].linkLength = L; legs[i].platformJoint = joint; legs[i].pulseSign = sign;
        legs[i].homeTheta = 0; legs[i].homeReachable = true;
    }

    // Horn direction from the user-facing angle: measured in the swing plane from the
    // +stroke direction toward +up. 0 = parallel to the base plate pointing to the
    // orifice end, 90 = toward the receiver, 180 = pointing away from the orifice end.
    SR6Vec3 hornDirFromAngle(float angleDeg) const {
        using namespace SR6Math;
        float a = angleDeg * DEG_TO_RAD_F;
        return add(scale(unit(strokeDir), cosf(a)), scale(unit(upDir), sinf(a)));
    }
    float hornAngleFromDir(const SR6Vec3& d) const {
        using namespace SR6Math;
        return atan2f(dot(d, unit(upDir)), dot(d, unit(strokeDir))) * RAD_TO_DEG_F;
    }
    // Sign relating a right-hand rotation about the leg axis to the horn angle direction.
    float hornAngleSign(int leg) const {
        using namespace SR6Math;
        float s = dot(unit(legs[leg].axis), cross(unit(strokeDir), unit(upDir)));
        return s >= 0 ? 1.0f : -1.0f;
    }

    SR6Math::Mat3 homeRotation() const {
        SR6Math::Mat3 R;
        R.m[0][0] = recvX.x; R.m[0][1] = recvY.x; R.m[0][2] = recvZ.x;
        R.m[1][0] = recvX.y; R.m[1][1] = recvY.y; R.m[1][2] = recvZ.y;
        R.m[2][0] = recvX.z; R.m[2][1] = recvY.z; R.m[2][2] = recvZ.z;
        return R;
    }

    // Derive cached vectors and the home horn angles used for branch selection.
    void finalize() {
        using namespace SR6Math;
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            SR6Vec3 u = unit(legs[i].axis);
            legs[i].axis = u;
            SR6Vec3 d = hornDirFromAngle(legs[i].hornZeroAngleDeg);
            d = unit(sub(d, scale(u, dot(d, u))));
            legs[i].hornZeroDir = d;
        }
        SR6Command home = { 0, 0, 0, 0, 0, 0 };
        SR6Pose pose = poseFromCommand(home);
        float theta[SR6_LEG_COUNT];
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            SR6Vec3 Pw = platformJointWorld(i, pose);
            bool ok;
            legs[i].homeTheta = solveLeg(i, Pw, 0.0f, ok);
            legs[i].homeReachable = ok;
            theta[i] = legs[i].homeTheta;
        }
        int probe, zone;
        homeClear = !keepOutHit(pose, theta, probe, zone);
    }

    // Link frame of leg i (columns): x toward the receiver joint, y = servo axis made perpendicular, z = x cross y.
    SR6Math::Mat3 linkFrame(int i, const SR6Vec3& tip, const SR6Vec3& joint) const {
        using namespace SR6Math;
        SR6Vec3 c1 = unit(sub(joint, tip)), u = legs[i].axis;
        SR6Vec3 c2 = sub(u, scale(c1, dot(u, c1)));
        if (norm(c2) < 1e-6f) c2 = cross(c1, fabsf(c1.x) < 0.9f ? SR6Vec3{1, 0, 0} : SR6Vec3{0, 1, 0});
        c2 = unit(c2);
        SR6Vec3 c3 = cross(c1, c2);
        Mat3 R;
        R.m[0][0] = c1.x; R.m[0][1] = c2.x; R.m[0][2] = c3.x;
        R.m[1][0] = c1.y; R.m[1][1] = c2.y; R.m[1][2] = c3.y;
        R.m[2][0] = c1.z; R.m[2][1] = c2.z; R.m[2][2] = c3.z;
        return R;
    }

    // First probe (probe-major order, as keepOutHit in sr6-ik.js) inside a zone for a pose and horn angles.
    bool keepOutHit(const SR6Pose& pose, const float theta[SR6_LEG_COUNT], int& probe, int& zone) const {
        using namespace SR6Math;
        probe = zone = -1;
        if (!zoneCount || !probeCount) return false;
        Mat3 R[SR6_LEG_COUNT + 2];
        SR6Vec3 o[SR6_LEG_COUNT + 2];
        R[0] = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; o[0] = {0, 0, 0};
        R[1] = pose.R; o[1] = pose.pos;
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            o[i + 2] = hornTip(i, theta[i]);
            R[i + 2] = linkFrame(i, o[i + 2], platformJointWorld(i, pose));
        }
        for (int p = 0; p < probeCount; p++) {
            const int pf = probes[p].frame + 2;
            SR6OrientedBox pb = SR6KeepOut::place(R[pf], o[pf], probes[p]);
            for (int z = 0; z < zoneCount; z++) {
                const int zf = zones[z].frame + 2;
                if (zf == pf || !SR6KeepOut::overlap(SR6KeepOut::place(R[zf], o[zf], zones[z]), pb)) continue;
                probe = p; zone = z;
                return true;
            }
        }
        return false;
    }

    // Tool-frame tilt in the receiver frame.
    SR6Math::Mat3 tcpTiltRotation() const {
        using namespace SR6Math;
        return mul(axisAngle({ 1, 0, 0 }, tcpTiltDeg.x * DEG_TO_RAD_F),
            mul(axisAngle({ 0, 1, 0 }, tcpTiltDeg.y * DEG_TO_RAD_F), axisAngle({ 0, 0, 1 }, tcpTiltDeg.z * DEG_TO_RAD_F)));
    }
    // Base-frame rotation taking the untilted command directions to the tilted tool frame: R0 * Rtilt * R0^T.
    SR6Math::Mat3 toolFrameRotation() const {
        using namespace SR6Math;
        Mat3 R0 = homeRotation();
        return mul(R0, mul(tcpTiltRotation(), transpose(R0)));
    }

    SR6Pose poseFromCommand(const SR6Command& cmd) const {
        using namespace SR6Math;
        Mat3 R0 = homeRotation();
        Mat3 Rt = toolFrameRotation();
        Mat3 Rp = axisAngle(mul(Rt, unit(pitchAxis)), cmd.pitchDeg * DEG_TO_RAD_F);
        Mat3 Rr = axisAngle(mul(Rt, unit(rollAxis)), cmd.rollDeg * DEG_TO_RAD_F);
        Mat3 R = mul(mul(Rr, Rp), R0);
        SR6Vec3 t;
        if (cmd.global) {
            // Legacy geometry mirrors base Y; the editor migrates it on import.
            t = add(homePosition, {-cmd.sway, strokeDir.y < -1e-6f ? -cmd.stroke : cmd.stroke, -cmd.surge});
        } else {
            SR6Vec3 sDir = mul(Rt, unit(strokeDir)), suDir = mul(Rt, unit(surgeDir)), swDir = mul(Rt, unit(swayDir));
            SR6Vec3 strokeAxis = mul(R, mulT(R0, sDir));
            t = add(homePosition, add(scale(strokeAxis, cmd.stroke), add(scale(suDir, cmd.surge), scale(swDir, cmd.sway))));
        }
        SR6Vec3 centre = rotateAboutPivot ? SR6Vec3{ 0, 0, 0 } : tcpOffset;
        SR6Pose pose;
        pose.R = R;
        pose.pos = add(t, sub(mul(R0, centre), mul(R, centre)));
        if (compensateTwist && cmd.twistDeg != 0) {
            Mat3 spin = axisAngle({0, 0, 1}, cmd.twistDeg * DEG_TO_RAD_F);
            pose.pos = add(pose.pos, mul(R, sub(tcpOffset, mul(spin, tcpOffset))));
        }
        return pose;
    }

    SR6Vec3 platformJointWorld(int i, const SR6Pose& pose) const {
        return SR6Math::add(pose.pos, SR6Math::mul(pose.R, legs[i].platformJoint));
    }

    SR6Vec3 hornTip(int i, float theta) const {
        using namespace SR6Math;
        const SR6Leg& l = legs[i];
        SR6Vec3 e = cross(l.axis, l.hornZeroDir);
        return add(l.servo, scale(add(scale(l.hornZeroDir, cosf(theta)), scale(e, sinf(theta))), l.hornRadius));
    }

    // Lower arms point away from the orifice, upper and pitch arms toward it.
    // Changing the spline angle changes the pulse, not the assembly branch.
    float solveLeg(int i, const SR6Vec3& Pw, float thetaRef, bool& ok, bool* deadCentre = nullptr) const {
        using namespace SR6Math;
        const SR6Leg& l = legs[i];
        SR6Vec3 e = cross(l.axis, l.hornZeroDir);
        SR6Vec3 w = sub(Pw, l.servo);
        float r = l.hornRadius;
        float a = 2.0f * r * dot(l.hornZeroDir, w);
        float b = 2.0f * r * dot(e, w);
        float c = dot(w, w) + r * r - l.linkLength * l.linkLength;
        float m = sqrtf(a * a + b * b);
        ok = false;
        if (!isfinite(m) || !isfinite(c) || m <= 1e-9f) return thetaRef;
        float phi = atan2f(b, a);
        ok = true;
        float ratio = c / m;
        if (ratio > 1.0f) { ratio = 1.0f; ok = false; }
        if (ratio < -1.0f) { ratio = -1.0f; ok = false; }
        // |ratio| -> 1 is dead centre: the horn lines up with the shaft-to-joint line and can lock or flip.
        if (fabsf(ratio) > cosf(deadCentreMarginDeg * DEG_TO_RAD_F)) {
            if (deadCentre) *deadCentre = ok;
            ok = false;
        }
        float delta = acosf(ratio);
        float branch = (i < 2 ? 1.0f : -1.0f) * hornAngleSign(i);
        return thetaRef + wrapPi(phi + branch * delta - thetaRef);
    }

    void solve(const SR6Command& cmd, SR6Solution& out) const {
        SR6Pose pose = poseFromCommand(cmd);
        out.allOk = true;
        out.hold = {};
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            SR6Vec3 Pw = platformJointWorld(i, pose);
            bool dead = false;
            out.theta[i] = solveLeg(i, Pw, legs[i].homeTheta, out.ok[i], &dead);
            const char* reason = out.ok[i] ? pulseLimit(i, out.theta[i]) : (dead ? "Dead centre" : "Link reach");
            out.ok[i] = !reason;
            if (reason && out.allOk) {
                out.hold = {reason, i};
                out.allOk = false;
            }
        }
        int probe, zone;
        if (out.allOk && keepOutHit(pose, out.theta, probe, zone)) {
            const int leg = probes[probe].frame >= 0 ? probes[probe].frame : -1;
            out.hold = {"Keep-out", leg, probe, zone};
            out.allOk = false;
            for (int i = 0; i < SR6_LEG_COUNT; i++) if (leg < 0 || leg == i) out.ok[i] = false;
        }
    }

    float pinAngleDeg(int i, float theta) const {
        const auto& l = legs[i];
        float zero = l.hornZeroAngleDeg;
        if (l.hasWindow) {
            // Unwrap ZERO once so e.g. -179 is 181 in a [150, 210] window.
            // Never wrap a moving arm through a forbidden sector.
            float mid = (l.hornMinDeg + l.hornMaxDeg) * 0.5f;
            zero += 360.0f * floorf((mid - zero) / 360.0f + 0.5f);
        }
        return zero + hornAngleSign(i) * theta * SR6Math::RAD_TO_DEG_F;
    }

    bool withinWindow(int i, float theta) const {
        const auto& l = legs[i];
        if (!l.hasWindow) return true;
        float angle = pinAngleDeg(i, theta);
        return angle >= l.hornMinDeg && angle <= l.hornMaxDeg;
    }

    bool rawPulseAllowed(int i, int us) const {
        if (maxServoRangeDeg < 1 || maxServoRangeDeg > 360 ||
            us < MIN_US || us > MAX_US || abs(us - zeroUs[i]) > 1000) return false;
        const auto& l = legs[i];
        if (l.hasPulseWindow && (us < l.pulseMinUs || us > l.pulseMaxUs)) return false;
        float theta = (us - zeroUs[i]) * (float)legs[i].pulseSign / usPerRad();
        return fabsf(theta) <= maxServoRangeDeg * 0.5f * SR6Math::DEG_TO_RAD_F && withinWindow(i, theta);
    }

    bool windowsAllow(const int us[SR6_LEG_COUNT]) const {
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            if ((legs[i].hasWindow || legs[i].hasPulseWindow) && !rawPulseAllowed(i, us[i])) return false;
        return true;
    }

    const char* pulseLimit(int i, float theta) const {
        if (!isfinite(theta) || maxServoRangeDeg < 1 || maxServoRangeDeg > 360 ||
            fabsf(theta) > maxServoRangeDeg * 0.5f * SR6Math::DEG_TO_RAD_F) return "Servo travel";
        // The nearest whole microsecond can be just outside the geometric boundary.
        if (!withinWindow(i, theta)) return "Pin angle";
        int us = zeroUs[i] + pulseOffsetUs(i, theta, usPerRad());
        if (rawPulseAllowed(i, us)) return nullptr;
        const auto& leg = legs[i];
        if (leg.hasPulseWindow && (us < leg.pulseMinUs || us > leg.pulseMaxUs)) return "Pulse window";
        if (!withinWindow(i, (us - zeroUs[i]) * (float)leg.pulseSign / usPerRad())) return "Pin angle";
        return "Servo travel";
    }
    bool pulseAllowed(int i, float theta) const { return !pulseLimit(i, theta); }

    bool validHome() const {
        if (!homeClear) return false;
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            if (!legs[i].homeReachable || !rawPulseAllowed(i, zeroUs[i]) || !pulseAllowed(i, legs[i].homeTheta)) return false;
        return true;
    }

    // Commit all six pulses together or leave the previous output unchanged.
    bool solvePulses(const SR6Command& cmd, int us[SR6_LEG_COUNT], SR6Hold* hold = nullptr) const {
        SR6Solution sol;
        solve(cmd, sol);
        if (hold) *hold = sol.hold;
        if (!sol.allOk) return false;
        if (!validHome()) {
            if (hold) *hold = {"Invalid home"};
            return false;
        }
        for (int i = 0; i < SR6_LEG_COUNT; ++i)
            us[i] = zeroUs[i] + pulseOffsetUs(i, sol.theta[i], usPerRad());
        return true;
    }

    // Scale T-Code 0..9999 into a command (inverse flags mirror the stock firmware:
    // inverseStroke flips every axis, inversePitch additionally flips pitch).
    SR6Command commandFromTCode(int L0, int L1, int L2, int R1, int R2, bool inverseStroke, bool inversePitch, int R0 = 5000) const {
        float s = inverseStroke ? -1.0f : 1.0f;
        SR6Command c;
        c.stroke = s * (L0 - 5000) / 5000.0f * strokeHalfMm;
        c.surge = s * (L1 - 5000) / 5000.0f * surgeHalfMm;
        c.sway = s * (L2 - 5000) / 5000.0f * swayHalfMm;
        c.rollDeg = s * (R1 - 5000) / 5000.0f * rollHalfDeg;
        c.pitchDeg = s * (inversePitch ? -1.0f : 1.0f) * (R2 - 5000) / 5000.0f * pitchHalfDeg;
        c.twistDeg = (R0 - 5000) / 5000.0f * twistHalfDeg;
        return c;
    }

    // Pulse offset (microseconds from the ZERO pulse) for a horn angle.
    int pulseOffsetUs(int i, float theta, int usPerRad) const {
        return (int)lroundf(legs[i].pulseSign * theta * usPerRad);
    }

    // Calibration: the servo currently sits at pulseOffsetUs from ZERO and the user
    // reports the horn pin is physically at knownAngleDeg. Returns the horn angle at ZERO.
    float hornZeroFromJog(int i, int pulseOffsetUs, int usPerRad, float knownAngleDeg) const {
        float theta = (float)pulseOffsetUs / (float)usPerRad * legs[i].pulseSign;
        return SR6Math::wrapPi((knownAngleDeg - hornAngleSign(i) * theta * SR6Math::RAD_TO_DEG_F) * SR6Math::DEG_TO_RAD_F) * SR6Math::RAD_TO_DEG_F;
    }
};

// Slew all channels by the same fraction so a rejected interval or mode change
// cannot be followed by an instantaneous full-range output change.
struct SR6Output {
    int us[7] = {}; // six arm pulses and optional positional twist (5 T-Code units/us)
    uint32_t last = 0;
    bool initialized = false;

    bool preview(const int target[7], uint32_t now, bool slow, int next[7]) const {
        uint32_t dt = now - last;
        int span = 0;
        for (int i = 0; i < 7; ++i) {
            int d = abs(target[i] - us[i]);
            if (d > span) span = d;
        }
        int step = (dt > 10 ? 10 : dt) * (slow ? 1 : 4);
        bool reached = !initialized || span <= step;
        for (int i = 0; i < 7; ++i)
            next[i] = !initialized || span <= step ? target[i] : us[i] + (int)lroundf((target[i]-us[i]) * (float)step / span);
        return reached;
    }

    bool advance(const int target[7], uint32_t now, bool slow) {
        int next[7];
        bool reached = preview(target, now, slow, next);
        for (int i = 0; i < 7; ++i) us[i] = next[i];
        last = now;
        initialized = true;
        return reached;
    }
};
