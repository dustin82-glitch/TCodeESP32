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
// a cos(th) + b sin(th) = c, solved in closed form; the branch nearest a reference
// angle (previous frame, or home) is chosen for continuity.

#include <math.h>
#include <stdint.h>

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
    float rollDeg, pitchDeg, yawDeg;
};

struct SR6Pose {
    SR6Math::Mat3 R;            // receiver frame -> base frame
    SR6Vec3 pos;                // receiver origin (main pivot) in base frame
};

struct SR6Solution {
    float theta[SR6_LEG_COUNT]; // radians from the ZERO horn direction
    bool ok[SR6_LEG_COUNT];     // false = pose unreachable for this leg (theta is the clamped nearest)
    bool allOk;
};

struct SR6KinematicsSettings
{
    // Axis conventions (base frame unit vectors)
    SR6Vec3 strokeDir, upDir, surgeDir, swayDir, pitchAxis, rollAxis;
    // Receiver
    SR6Vec3 homePosition;       // main pivot at T-Code neutral
    SR6Vec3 recvX, recvY, recvZ;// receiver STL axes expressed in the base frame
    SR6Vec3 tcpOffset;          // orifice in receiver frame
    SR6Vec3 tcpTiltDeg;         // tool-frame tilt about receiver X,Y,Z (deg, Euler XYZ: R = Rx*Ry*Rz)
    // T-Code scaling (half ranges) and rotation centre
    float strokeHalfMm, surgeHalfMm, swayHalfMm, rollHalfDeg, pitchHalfDeg;
    bool rotateAboutPivot;      // false = rotate about the TCP (orifice)
    SR6Leg legs[SR6_LEG_COUNT];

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
        // Links attach outside the 140 mm wide receiver body: lower link inner (72), upper outer (76).
        // Pitch servos sit back-to-back (shafts at +-7.5); the pitch link rides the outboard face of the pitcher.
        const float lowerX = 72.0f, upperX = 76.0f, pitchHornX = 13.25f, pitchJointX = 73.25f;
        setLeg(0, { -lowerX, 30, zs }, { -1, 0, 0 }, 50, 180, 175, { lowerX, 0, 0 }, -1);
        setLeg(1, {  lowerX, 30, zs }, {  1, 0, 0 }, 50, 180, 175, { -lowerX, 0, 0 }, -1);
        setLeg(2, { -upperX, 0, zs }, { -1, 0, 0 }, 50, 0, 175, { upperX, 0, 0 }, -1);
        setLeg(3, {  upperX, 0, zs }, {  1, 0, 0 }, 50, 0, 175, { -upperX, 0, 0 }, -1);
        // Pitch pins installed 11.09 deg above flat so that ZERO pulse = neutral pose (no 82 us offset as in stock)
        setLeg(4, { -pitchHornX, -30, zs }, {  1, 0, 0 }, 75, 11.09f, 185, {  pitchJointX, -14.24f, 53.13f }, -1);
        setLeg(5, {  pitchHornX, -30, zs }, { -1, 0, 0 }, 75, 11.09f, 185, { -pitchJointX, -14.24f, 53.13f }, -1);
        finalize();
    }

    void setLeg(int i, SR6Vec3 servo, SR6Vec3 axis, float r, float hornZeroDeg, float L, SR6Vec3 joint, int8_t sign) {
        legs[i].servo = servo; legs[i].axis = axis; legs[i].hornRadius = r; legs[i].hornZeroAngleDeg = hornZeroDeg;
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
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            SR6Vec3 Pw = platformJointWorld(i, pose);
            bool ok;
            legs[i].homeTheta = solveLeg(i, Pw, 0.0f, ok);
            legs[i].homeReachable = ok;
        }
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
        SR6Vec3 sDir = mul(Rt, unit(strokeDir)), suDir = mul(Rt, unit(surgeDir)), swDir = mul(Rt, unit(swayDir));
        Mat3 Rp = axisAngle(mul(Rt, unit(pitchAxis)), cmd.pitchDeg * DEG_TO_RAD_F);
        Mat3 Rr = axisAngle(mul(Rt, unit(rollAxis)), cmd.rollDeg * DEG_TO_RAD_F);
        Mat3 Ry = axisAngle(sDir, cmd.yawDeg * DEG_TO_RAD_F);
        Mat3 R = mul(mul(Ry, mul(Rr, Rp)), R0);
        SR6Vec3 t = add(homePosition, add(scale(sDir, cmd.stroke), add(scale(suDir, cmd.surge), scale(swDir, cmd.sway))));
        SR6Vec3 centre = rotateAboutPivot ? SR6Vec3{ 0, 0, 0 } : tcpOffset;
        SR6Pose pose;
        pose.R = R;
        pose.pos = add(t, sub(mul(R0, centre), mul(R, centre)));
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

    // Closed-form single-leg solve; picks the branch nearest thetaRef.
    float solveLeg(int i, const SR6Vec3& Pw, float thetaRef, bool& ok) const {
        using namespace SR6Math;
        const SR6Leg& l = legs[i];
        SR6Vec3 e = cross(l.axis, l.hornZeroDir);
        SR6Vec3 w = sub(Pw, l.servo);
        float r = l.hornRadius;
        float a = 2.0f * r * dot(l.hornZeroDir, w);
        float b = 2.0f * r * dot(e, w);
        float c = dot(w, w) + r * r - l.linkLength * l.linkLength;
        float m = sqrtf(a * a + b * b);
        float phi = atan2f(b, a);
        ok = true;
        float ratio = m > 1e-9f ? c / m : 2.0f;
        if (ratio > 1.0f) { ratio = 1.0f; ok = false; }
        if (ratio < -1.0f) { ratio = -1.0f; ok = false; }
        float delta = acosf(ratio);
        float c1 = phi + delta, c2 = phi - delta;
        float e1 = fabsf(wrapPi(c1 - thetaRef)), e2 = fabsf(wrapPi(c2 - thetaRef));
        return wrapPi(e1 <= e2 ? c1 : c2);
    }

    // Solve all legs for a command. thetaRef may be null (uses home angles).
    void solve(const SR6Command& cmd, const float* thetaRef, SR6Solution& out) const {
        SR6Pose pose = poseFromCommand(cmd);
        out.allOk = true;
        for (int i = 0; i < SR6_LEG_COUNT; i++) {
            SR6Vec3 Pw = platformJointWorld(i, pose);
            float ref = thetaRef ? thetaRef[i] : legs[i].homeTheta;
            out.theta[i] = solveLeg(i, Pw, ref, out.ok[i]);
            if (!out.ok[i]) out.allOk = false;
        }
    }

    // Scale T-Code 0..9999 into a command (inverse flags mirror the stock firmware:
    // inverseStroke flips every axis, inversePitch additionally flips pitch).
    SR6Command commandFromTCode(int L0, int L1, int L2, int R1, int R2, bool inverseStroke, bool inversePitch) const {
        float s = inverseStroke ? -1.0f : 1.0f;
        SR6Command c;
        c.stroke = s * (L0 - 5000) / 5000.0f * strokeHalfMm;
        c.surge = s * (L1 - 5000) / 5000.0f * surgeHalfMm;
        c.sway = s * (L2 - 5000) / 5000.0f * swayHalfMm;
        c.rollDeg = s * (R1 - 5000) / 5000.0f * rollHalfDeg;
        c.pitchDeg = s * (inversePitch ? -1.0f : 1.0f) * (R2 - 5000) / 5000.0f * pitchHalfDeg;
        c.yawDeg = 0;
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
