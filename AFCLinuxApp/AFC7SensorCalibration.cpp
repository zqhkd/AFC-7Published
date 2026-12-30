/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 文件：AFC7SensorCalibration.cpp
 * 描述：仅 A35 的 QGC 传感器校准实现（不修改 M33）。
 *       - 从 SHM 分区4 读取 ICM42688 滤波数据、分区3 读取 IST8310 数据；
 *       - 使用 A35 本地状态机完成 Gyro/Accel/Compass 校准；
 *       - 校准结果写入 SHM 分区9 的 TSHMSensorCalibParam，并保存 JSON；
 *       - M33 未改代码，仅在启动时读取分区9的标定参数；因此
 *         Accel 参数在 M33 下次启动后生效，fGyroBias/TMagCalib 上游 M33
 *         目前不参与补偿（用户选择方案2时的已知限制）。
 *****************************************************************************/
#include "AFC7SystemManager.hpp"
#include "../Common/AFCSHMTypes.h"
#include "../Common/AFCSHMPartition.h"

// FetchMagData() 是 C 链接函数，定义在 AFC7SharedMemMap.c
extern "C" {
#include "AFC7SharedMemMap.h"
}

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <nlohmann/json.hpp>

namespace {

constexpr uint64_t kCalTickUs = 50000ULL;
constexpr float    kGravity  = 9.80665f;
constexpr float    kGravTol  = 1.0f;       // |a| 允许偏离 1g 的容差 (m/s^2)，原 0.5
constexpr float    kAccelGyroMax = 0.45f;  // Accel 六面静止判断的角速度上限 (rad/s, ≈25.8°/s)
constexpr float    kMagGyroMax   = 0.80f;  // Compass 面检测/静止判断的角速度上限 (rad/s, ≈45.8°/s)
constexpr float    kAccelOffMax  = 2.0f;   // Accel 零偏合法性上限 (m/s^2)，原 1.0
constexpr float    kAccelScaleMin = 0.7f;  // Accel 比例下限，原 0.8
constexpr float    kAccelScaleMax = 1.3f;  // Accel 比例上限，原 1.2
constexpr float    kMagOffMax    = 3000.0f;// Compass 零偏合法性上限，原 2000
constexpr float    kMagScaleMin  = 0.80f;  // Compass 对角软铁比例验收下限
constexpr float    kMagScaleMax  = 1.20f;  // Compass 对角软铁比例验收上限
constexpr float    kMagTurnMinDeg = 360.0f; // Compass 每面仍需完整旋转 360°
constexpr float    kMagSlotDeg = kMagTurnMinDeg / 16.0f;
constexpr float    kMagFaceAlign = 0.35f;  // 法线方向最小余弦：允许约 69.5° 倾角
constexpr float    kRadToDeg = 57.2957795f;
constexpr uint32_t kGyroSamples = 10U;
constexpr uint32_t kAccelSamples = 20U;
constexpr uint32_t kAccelRestTicks = 20U;
constexpr uint32_t kMagSamples = 16U;
constexpr uint32_t kMagRestTicks = 20U;
constexpr uint32_t kAccelTimeout = 1800U;  // 90 s
constexpr uint32_t kMagTimeout = 4800U;    // 240 s，六面各转满 360° 时留出人工换面时间
constexpr uint32_t kGyroTimeout = 100U;

const char* const kSide[6] = {"front", "back", "right", "left", "down", "up"};
const uint8_t kAxisPos[3] = {1U, 3U, 5U};
const uint8_t kAxisNeg[3] = {0U, 2U, 4U};
const uint8_t kPendingOrder[6] = {1U, 0U, 3U, 2U, 5U, 4U};

enum {
    PH_IDLE = 0,
    PH_GYRO_START, PH_GYRO_SAMPLE, PH_GYRO_FINISH,
    PH_ACCEL_START, PH_ACCEL_PENDING, PH_ACCEL_WAIT, PH_ACCEL_FACE,
    PH_ACCEL_MEAS, PH_ACCEL_SAMPLE, PH_ACCEL_SIDE_RESULT,
    PH_ACCEL_SIDE_DONE, PH_ACCEL_PROGRESS, PH_ACCEL_PENDING_MORE, PH_ACCEL_FINISH,
    PH_MAG_START, PH_MAG_PENDING, PH_MAG_WAIT, PH_MAG_FACE,
    PH_MAG_ROTATE, PH_MAG_SAMPLE, PH_MAG_SIDE_DONE, PH_MAG_PROGRESS,
    PH_MAG_PENDING_MORE, PH_MAG_FINISH
};

uint64_t CalNowUs() {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

const char* CalTypeName(uint8_t type) {
    switch (type) {
        case 1U: return "gyro";
        case 2U: return "accel";
        case 3U: return "mag";
        default: return "sensor";
    }
}

void CalSetImuIdentity(TImuCalib& c) {
    memset(&c, 0, sizeof(c));
    c.fGyroScale[0] = 1.0f; c.fGyroScale[4] = 1.0f; c.fGyroScale[8] = 1.0f;
    c.fAccScale[0] = 1.0f; c.fAccScale[4] = 1.0f; c.fAccScale[8] = 1.0f;
}

void CalSetMagIdentity(TMagCalib& c) {
    memset(&c, 0, sizeof(c));
    c.fMagScale[0] = 1.0f; c.fMagScale[4] = 1.0f; c.fMagScale[8] = 1.0f;
}

bool CalStill(const TImuData& imu, float gyroMax) {
    const float n2 = imu.fAcc[0] * imu.fAcc[0] + imu.fAcc[1] * imu.fAcc[1] +
                     imu.fAcc[2] * imu.fAcc[2];
    const float glo = kGravity - kGravTol;
    const float ghi = kGravity + kGravTol;
    const float g2 = imu.fGyro[0] * imu.fGyro[0] + imu.fGyro[1] * imu.fGyro[1] +
                     imu.fGyro[2] * imu.fGyro[2];
    return (n2 >= glo * glo) && (n2 <= ghi * ghi) &&
           (g2 <= gyroMax * gyroMax);
}

uint8_t CalDetectFace(const float a[3]) {
    uint8_t axis = 0U;
    if (fabsf(a[1]) > fabsf(a[axis])) { axis = 1U; }
    if (fabsf(a[2]) > fabsf(a[axis])) { axis = 2U; }
    return (a[axis] >= 0.0f) ? kAxisPos[axis] : kAxisNeg[axis];
}

void CalFormat3(char* out, size_t n, float v) {
    float a = fabsf(v);
    int whole = static_cast<int>(a);
    int frac = static_cast<int>((a - static_cast<float>(whole)) * 1000.0f + 0.5f);
    if (frac >= 1000) { whole++; frac -= 1000; }
    snprintf(out, n, "%c%d.%03d", (v < 0.0f) ? '-' : '+', whole, frac);
}

/* out = in^{-1}；3x3 用 double 保护行列式 */
bool CalInvert3x3(const float in[9], float out[9]) {
    const double a00 = in[0], a01 = in[1], a02 = in[2];
    const double a10 = in[3], a11 = in[4], a12 = in[5];
    const double a20 = in[6], a21 = in[7], a22 = in[8];
    const double det = a00 * (a11 * a22 - a12 * a21) -
                       a01 * (a10 * a22 - a12 * a20) +
                       a02 * (a10 * a21 - a11 * a20);
    if (!std::isfinite(det) || (fabs(det) < 1e-9)) {
        return false;
    }
    const double inv = 1.0 / det;
    out[0] = static_cast<float>((a11 * a22 - a12 * a21) * inv);
    out[1] = static_cast<float>((a02 * a21 - a01 * a22) * inv);
    out[2] = static_cast<float>((a01 * a12 - a02 * a11) * inv);
    out[3] = static_cast<float>((a12 * a20 - a10 * a22) * inv);
    out[4] = static_cast<float>((a00 * a22 - a02 * a20) * inv);
    out[5] = static_cast<float>((a02 * a10 - a00 * a12) * inv);
    out[6] = static_cast<float>((a10 * a21 - a11 * a20) * inv);
    out[7] = static_cast<float>((a01 * a20 - a00 * a21) * inv);
    out[8] = static_cast<float>((a00 * a11 - a01 * a10) * inv);
    return true;
}

void CalMul3x3(const float a[9], const float b[9], float out[9]) {
    float r[9] = {0.0f};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            r[i * 3 + j] = a[i * 3 + 0] * b[0 * 3 + j] +
                           a[i * 3 + 1] * b[1 * 3 + j] +
                           a[i * 3 + 2] * b[2 * 3 + j];
        }
    }
    memcpy(out, r, sizeof(r));
}

void CalPrint3x3(const char* label, const float m[9]) {
    fprintf(stderr, "[A35] %s:\n", label);
    fprintf(stderr, "[A35]   [% .6f, % .6f, % .6f]\n",
            m[0], m[1], m[2]);
    fprintf(stderr, "[A35]   [% .6f, % .6f, % .6f]\n",
            m[3], m[4], m[5]);
    fprintf(stderr, "[A35]   [% .6f, % .6f, % .6f]\n",
            m[6], m[7], m[8]);
}

void CalPrint3(const char* label, const float v[3]) {
    fprintf(stderr, "[A35] %s: [% .6f, % .6f, % .6f]\n",
            label, v[0], v[1], v[2]);
}

bool CalSolve4(double mat[4][4], double rhs[4], double out[4]) {
    double a[4][5];
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) { a[i][j] = mat[i][j]; }
        a[i][4] = rhs[i];
    }
    for (int col = 0; col < 4; col++) {
        int pivot = col;
        for (int r = col + 1; r < 4; r++) {
            if (fabs(a[r][col]) > fabs(a[pivot][col])) { pivot = r; }
        }
        if (fabs(a[pivot][col]) < 1e-12) { return false; }
        if (pivot != col) {
            for (int c = col; c < 5; c++) {
                const double t = a[col][c];
                a[col][c] = a[pivot][c];
                a[pivot][c] = t;
            }
        }
        const double d = a[col][col];
        for (int c = col; c < 5; c++) { a[col][c] /= d; }
        for (int r = col + 1; r < 4; r++) {
            const double factor = a[r][col];
            if (factor == 0.0) { continue; }
            for (int c = col; c < 5; c++) { a[r][c] -= factor * a[col][c]; }
        }
    }
    for (int i = 3; i >= 0; i--) {
        double v = a[i][4];
        for (int j = i + 1; j < 4; j++) { v -= a[i][j] * out[j]; }
        out[i] = v;
    }
    return true;
}

bool CalFitMagSphere(const float samples[][3], uint16_t n,
                     float bias[3], float scale[3],
                     float* meanRadius, float* maxErr, float* rmsErr) {
    if (n < 12U) { return false; }
    double M[4][4] = {{0.0}};
    double rhs[4] = {0.0};
    for (uint16_t k = 0U; k < n; k++) {
        const double x = samples[k][0];
        const double y = samples[k][1];
        const double z = samples[k][2];
        const double f[4] = {2.0 * x, 2.0 * y, 2.0 * z, 1.0};
        const double t = x * x + y * y + z * z;
        for (int r = 0; r < 4; r++) {
            rhs[r] += f[r] * t;
            for (int c = 0; c < 4; c++) { M[r][c] += f[r] * f[c]; }
        }
    }
    double p[4] = {0.0};
    if (!CalSolve4(M, rhs, p)) { return false; }
    const double bx = p[0], by = p[1], bz = p[2];
    if (!std::isfinite(bx) || !std::isfinite(by) || !std::isfinite(bz)) { return false; }

    double minv[3] = {1e30, 1e30, 1e30};
    double maxv[3] = {-1e30, -1e30, -1e30};
    double sumR = 0.0;
    for (uint16_t k = 0U; k < n; k++) {
        const double dx = samples[k][0] - bx;
        const double dy = samples[k][1] - by;
        const double dz = samples[k][2] - bz;
        const double d[3] = {dx, dy, dz};
        for (int i = 0; i < 3; i++) {
            if (d[i] < minv[i]) { minv[i] = d[i]; }
            if (d[i] > maxv[i]) { maxv[i] = d[i]; }
        }
        sumR += sqrt(dx * dx + dy * dy + dz * dz);
    }
    const double radius = sumR / static_cast<double>(n);
    double sc[3];
    for (int i = 0; i < 3; i++) {
        const double extent = maxv[i] - minv[i];
        if (!(extent > 0.2)) { return false; }
        sc[i] = (2.0 * radius) / extent;
    }

    double sumSq = 0.0, errMax = 0.0;
    for (uint16_t k = 0U; k < n; k++) {
        const double x = sc[0] * (samples[k][0] - bx);
        const double y = sc[1] * (samples[k][1] - by);
        const double z = sc[2] * (samples[k][2] - bz);
        const double v = sqrt(x * x + y * y + z * z) - radius;
        if (fabs(v) > errMax) { errMax = fabs(v); }
        sumSq += v * v;
    }

    bias[0] = static_cast<float>(bx);
    bias[1] = static_cast<float>(by);
    bias[2] = static_cast<float>(bz);
    scale[0] = static_cast<float>(sc[0]);
    scale[1] = static_cast<float>(sc[1]);
    scale[2] = static_cast<float>(sc[2]);
    *meanRadius = static_cast<float>(radius);
    *maxErr = static_cast<float>(errMax);
    *rmsErr = static_cast<float>(sqrt(sumSq / static_cast<double>(n)));
    return true;
}

bool CalSolve6(double mat[6][6], double rhs[6], double out[6]) {
    double a[6][7];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) { a[i][j] = mat[i][j]; }
        a[i][6] = rhs[i];
    }
    for (int col = 0; col < 6; col++) {
        int pivot = col;
        for (int r = col + 1; r < 6; r++) {
            if (fabs(a[r][col]) > fabs(a[pivot][col])) { pivot = r; }
        }
        if (fabs(a[pivot][col]) < 1e-12) { return false; }
        if (pivot != col) {
            for (int c = col; c < 7; c++) {
                const double t = a[col][c];
                a[col][c] = a[pivot][c];
                a[pivot][c] = t;
            }
        }
        const double d = a[col][col];
        for (int c = col; c < 7; c++) { a[col][c] /= d; }
        for (int r = col + 1; r < 6; r++) {
            const double factor = a[r][col];
            if (factor == 0.0) { continue; }
            for (int c = col; c < 7; c++) { a[r][c] -= factor * a[col][c]; }
        }
    }
    for (int i = 5; i >= 0; i--) {
        double v = a[i][6];
        for (int j = i + 1; j < 6; j++) { v -= a[i][j] * out[j]; }
        out[i] = v;
    }
    return true;
}

// 用六面旋转期间的全部磁力计原始样本拟合：
// A*x^2 + B*y^2 + C*z^2 + D*x + E*y + F*z = 1
// 输出零偏、对角比例矩阵，以及校正后磁场模长残差。
bool CalFitMagEllipsoid(const float samples[][3], uint16_t n,
                        float bias[3], float scale[3],
                        float* meanRadius, float* maxErr, float* rmsErr) {
    if (n < 24U) { return false; }

    double M[6][6] = {{0.0}};
    double rhs[6] = {0.0};
    for (uint16_t k = 0U; k < n; k++) {
        const double x = samples[k][0];
        const double y = samples[k][1];
        const double z = samples[k][2];
        const double f[6] = {x * x, y * y, z * z, x, y, z};
        for (int r = 0; r < 6; r++) {
            rhs[r] += f[r];
            for (int c = 0; c < 6; c++) { M[r][c] += f[r] * f[c]; }
        }
    }
    double p[6] = {0.0};
    if (!CalSolve6(M, rhs, p)) { return false; }

    const double A = p[0], B = p[1], C = p[2];
    const double D = p[3], E = p[4], F = p[5];
    if (!(A > 0.0) || !(B > 0.0) || !(C > 0.0)) { return false; }

    const double bx = -D / (2.0 * A);
    const double by = -E / (2.0 * B);
    const double bz = -F / (2.0 * C);
    const double R = 1.0 + A * bx * bx + B * by * by + C * bz * bz;
    if (!std::isfinite(R) || !(R > 0.0)) { return false; }

    double sumR = 0.0;
    for (uint16_t k = 0U; k < n; k++) {
        const double dx = samples[k][0] - bx;
        const double dy = samples[k][1] - by;
        const double dz = samples[k][2] - bz;
        sumR += sqrt(dx * dx + dy * dy + dz * dz);
    }
    const double radius = sumR / static_cast<double>(n);
    if (!std::isfinite(radius) || !(radius > 0.1)) { return false; }

    const double sx = sqrt(A / R) * radius;
    const double sy = sqrt(B / R) * radius;
    const double sz = sqrt(C / R) * radius;

    double sumSq = 0.0, errMax = 0.0;
    for (uint16_t k = 0U; k < n; k++) {
        const double x = sx * (samples[k][0] - bx);
        const double y = sy * (samples[k][1] - by);
        const double z = sz * (samples[k][2] - bz);
        const double v = sqrt(x * x + y * y + z * z) - radius;
        if (fabs(v) > errMax) { errMax = fabs(v); }
        sumSq += v * v;
    }

    bias[0] = static_cast<float>(bx);
    bias[1] = static_cast<float>(by);
    bias[2] = static_cast<float>(bz);
    scale[0] = static_cast<float>(sx);
    scale[1] = static_cast<float>(sy);
    scale[2] = static_cast<float>(sz);
    *meanRadius = static_cast<float>(radius);
    *maxErr = static_cast<float>(errMax);
    *rmsErr = static_cast<float>(sqrt(sumSq / static_cast<double>(n)));
    return true;
}

}  // namespace

void AFC7SystemManager::InitSensorCalibrationDefaults()
{
    memset(&m_sensorCalib, 0, sizeof(m_sensorCalib));
    m_sensorCalib.u32CalibVersion = 1U;
    CalSetImuIdentity(m_sensorCalib.sICM42688);
    CalSetImuIdentity(m_sensorCalib.sICM20602);
    CalSetMagIdentity(m_sensorCalib.sIST8310);
}

bool AFC7SystemManager::LoadSensorCalibration()
{
    InitSensorCalibrationDefaults();

    std::ifstream f("/home/root/afc7Config/afc7SensorCalib.json");
    if (!f.is_open()) {
        return false;
    }

    nlohmann::json j;
    try {
        f >> j;
    } catch (const std::exception& e) {
        fprintf(stderr, "[A35] sensor calib JSON parse failed: %s\n", e.what());
        return false;
    }

    auto loadArray = [](const nlohmann::json& obj, const char* key, float* dst, size_t count) {
        if (!obj.contains(key) || !obj[key].is_array()) { return; }
        const auto& arr = obj[key];
        if (arr.size() < count) { return; }
        for (size_t i = 0; i < count; i++) {
            if (arr[i].is_number()) { dst[i] = arr[i].get<float>(); }
        }
    };
    auto loadImu = [&loadArray](const nlohmann::json& obj, TImuCalib& c) {
        loadArray(obj, "gyroBias", c.fGyroBias, 3U);
        loadArray(obj, "accBias", c.fAccBias, 3U);
        loadArray(obj, "gyroScale", c.fGyroScale, 9U);
        loadArray(obj, "accScale", c.fAccScale, 9U);
        if (obj.contains("gyroVarTol") && obj["gyroVarTol"].is_number()) {
            c.fGyroVarTol = obj["gyroVarTol"].get<float>();
        }
    };

    if (j.contains("version") && j["version"].is_number_integer()) {
        uint32_t v = static_cast<uint32_t>(j["version"].get<int32_t>());
        m_sensorCalib.u32CalibVersion = (v == 0U) ? 1U : v;
    }
    if (j.contains("icm42688") && j["icm42688"].is_object()) {
        loadImu(j["icm42688"], m_sensorCalib.sICM42688);
    }
    if (j.contains("icm20602") && j["icm20602"].is_object()) {
        loadImu(j["icm20602"], m_sensorCalib.sICM20602);
    }
    if (j.contains("ist8310") && j["ist8310"].is_object()) {
        loadArray(j["ist8310"], "magBias", m_sensorCalib.sIST8310.fMagBias, 3U);
        loadArray(j["ist8310"], "magScale", m_sensorCalib.sIST8310.fMagScale, 9U);
    }
    return true;
}

bool AFC7SystemManager::SaveSensorCalibration()
{
    auto toArray = [](const float* src, size_t count) {
        nlohmann::json arr = nlohmann::json::array();
        for (size_t i = 0; i < count; i++) { arr.push_back(src[i]); }
        return arr;
    };
    auto toImu = [&toArray](const TImuCalib& c) {
        return nlohmann::json{
            {"gyroBias", toArray(c.fGyroBias, 3U)},
            {"accBias", toArray(c.fAccBias, 3U)},
            {"gyroScale", toArray(c.fGyroScale, 9U)},
            {"accScale", toArray(c.fAccScale, 9U)},
            {"gyroVarTol", c.fGyroVarTol},
        };
    };
    nlohmann::json j = {
        {"version", m_sensorCalib.u32CalibVersion},
        {"icm42688", toImu(m_sensorCalib.sICM42688)},
        {"icm20602", toImu(m_sensorCalib.sICM20602)},
        {"ist8310", {
            {"magBias", toArray(m_sensorCalib.sIST8310.fMagBias, 3U)},
            {"magScale", toArray(m_sensorCalib.sIST8310.fMagScale, 9U)},
        }},
    };
    std::ofstream f("/home/root/afc7Config/afc7SensorCalib.json", std::ios::trunc);
    if (!f.is_open()) { return false; }
    f << j.dump(4) << "\n";
    f.close();
    return true;
}

void AFC7SystemManager::RequestSensorCalibration(uint8_t type)
{
    if ((type >= 1U) && (type <= 3U)) {
        m_sensorCalRequest.store(type, std::memory_order_relaxed);
    }
}

void AFC7SystemManager::RequestSensorCalibrationCancel()
{
    m_sensorCalCancelRequest.store(true, std::memory_order_relaxed);
}

void AFC7SystemManager::PublishSensorCalibrationText(const char* text)
{
    if (!m_telemetry || (text == nullptr)) { return; }
    mavsdk::TelemetryServer::StatusText st;
    st.type = mavsdk::TelemetryServer::StatusTextType::Info;
    st.text = text;
    m_telemetry->publish_status_text(st);
    fprintf(stderr, "[A35] CAL STATUSTEXT: %s\n", text);
}

void AFC7SystemManager::StartSensorCalibration(uint8_t type)
{
    TImuData imu;
    TMagData mag;

    if (m_sensorCalActive) { return; }
    if (!FetchM33Imu42688(imu)) {
        PublishSensorCalibrationText("[cal] calibration failed: reading sensor");
        return;
    }
    if ((type == 3U) && !FetchMagData(&mag)) {
        PublishSensorCalibrationText("[cal] calibration failed: reading sensor");
        return;
    }

    m_sensorCalActive = true;
    m_sensorCalType = type;
    m_sensorCalPhase = (type == 1U) ? PH_GYRO_START : ((type == 2U) ? PH_ACCEL_START : PH_MAG_START);
    m_sensorCalTickCount = 0U;
    m_sensorCalFaceMask = 0U;
    m_sensorCalFace = 0xFFU;
    m_sensorCalFaceCount = 0U;
    m_sensorCalRestCount = 0U;
    m_sensorCalSampleCount = 0U;
    m_sensorCalSlot = 0U;
    m_sensorCalTurnDeg = 0.0f;
    memset(m_sensorCalRestAccSum, 0, sizeof(m_sensorCalRestAccSum));
    memset(m_sensorCalSampleAccSum, 0, sizeof(m_sensorCalSampleAccSum));
    memset(m_sensorCalSampleMagSum, 0, sizeof(m_sensorCalSampleMagSum));
    memset(m_sensorCalGyroSum, 0, sizeof(m_sensorCalGyroSum));
    memset(m_sensorCalFaceAcc, 0, sizeof(m_sensorCalFaceAcc));
    memset(m_sensorCalFaceMag, 0, sizeof(m_sensorCalFaceMag));
    memset(m_sensorCalFaceNormal, 0, sizeof(m_sensorCalFaceNormal));
    memset(m_sensorCalMagSamples, 0, sizeof(m_sensorCalMagSamples));
    m_sensorCalMagSampleCount = 0U;
    m_sensorCalLastTickUs = CalNowUs();
    fprintf(stderr, "[A35] sensor calib start type=%u (A35-only)\n", static_cast<unsigned>(type));
    fprintf(stderr,
            "[A35] calib cfg: grav_tol=%.2f accel_gyro_max=%.2f mag_gyro_max=%.2f "
            "mag_face_cos=%.2f mag_scale=[%.2f,%.2f] accel_timeout=%u mag_timeout=%u\n",
            static_cast<double>(kGravTol),
            static_cast<double>(kAccelGyroMax),
            static_cast<double>(kMagGyroMax),
            static_cast<double>(kMagFaceAlign),
            static_cast<double>(kMagScaleMin),
            static_cast<double>(kMagScaleMax),
            static_cast<unsigned>(kAccelTimeout),
            static_cast<unsigned>(kMagTimeout));
}

void AFC7SystemManager::FinishSensorCalibration(bool success, bool cancelled, const char* reason)
{
    if (!m_sensorCalActive) { return; }
    m_sensorCalActive = false;
    m_sensorCalPhase = PH_IDLE;

    if (success) {
        uint32_t v = m_sensorCalib.u32CalibVersion + 1U;
        if (v == 0U) { v = 1U; }
        m_sensorCalib.u32CalibVersion = v;
        (void)SaveSensorCalibration();
        WriteSensorCalibrationToShm();
        char txt[64];
        snprintf(txt, sizeof(txt), "[cal] calibration done: %s", CalTypeName(m_sensorCalType));
        PublishSensorCalibrationText(txt);
        fprintf(stderr, "[A35] sensor calib done type=%u version=%u saved=1\n",
                static_cast<unsigned>(m_sensorCalType), static_cast<unsigned>(v));
    } else if (!cancelled) {
        char txt[64];
        snprintf(txt, sizeof(txt), "[cal] calibration failed: %s", CalTypeName(m_sensorCalType));
        PublishSensorCalibrationText(txt);
        fprintf(stderr, "[A35] sensor calib FAIL type=%u reason=%s ticks=%u\n",
                static_cast<unsigned>(m_sensorCalType),
                (reason != nullptr) ? reason : "unspecified",
                static_cast<unsigned>(m_sensorCalTickCount));
    }
}

void AFC7SystemManager::ServiceSensorCalibration()
{
    if (m_sensorCalCancelRequest.exchange(false, std::memory_order_relaxed)) {
        if (m_sensorCalActive) {
            FinishSensorCalibration(false, true);
        }
    }

    const uint8_t req = m_sensorCalRequest.exchange(0U, std::memory_order_relaxed);
    if ((req >= 1U) && (req <= 3U) && !m_sensorCalActive) {
        StartSensorCalibration(req);
    }
    if (!m_sensorCalActive) { return; }

    const uint64_t nowUs = CalNowUs();
    if ((nowUs - m_sensorCalLastTickUs) < kCalTickUs) { return; }
    m_sensorCalLastTickUs = nowUs;
    TickSensorCalibration();
}

void AFC7SystemManager::TickSensorCalibration()
{
    TImuData imu;
    TMagData mag;
    const bool haveImu = FetchM33Imu42688(imu);
    const bool haveMag = FetchMagData(&mag);
    m_sensorCalTickCount++;

    if (((m_sensorCalType == 1U) && (m_sensorCalTickCount > kGyroTimeout)) ||
        ((m_sensorCalType == 2U) && (m_sensorCalTickCount > kAccelTimeout)) ||
        ((m_sensorCalType == 3U) && (m_sensorCalTickCount > kMagTimeout))) {
        FinishSensorCalibration(false, false, "timeout");
        return;
    }

    char text[64];
    uint8_t i;

    switch (m_sensorCalPhase) {
        case PH_GYRO_START:
            PublishSensorCalibrationText("[cal] calibration started: 2 gyro");
            m_sensorCalPhase = PH_GYRO_SAMPLE;
            break;

        case PH_GYRO_SAMPLE:
            if (!haveImu) { FinishSensorCalibration(false, false, "gyro IMU read failed"); break; }
            for (i = 0U; i < 3U; i++) { m_sensorCalGyroSum[i] += imu.fGyro[i]; }
            m_sensorCalSampleCount++;
            snprintf(text, sizeof(text), "[cal] progress <%u>",
                     static_cast<unsigned>((m_sensorCalSampleCount * 100U) / kGyroSamples));
            PublishSensorCalibrationText(text);
            if (m_sensorCalSampleCount >= kGyroSamples) { m_sensorCalPhase = PH_GYRO_FINISH; }
            break;

        case PH_GYRO_FINISH:
            for (i = 0U; i < 3U; i++) {
                m_sensorCalib.sICM42688.fGyroBias[i] =
                    m_sensorCalGyroSum[i] / static_cast<float>(kGyroSamples);
            }
            FinishSensorCalibration(true, false);
            break;

        case PH_ACCEL_START:
            PublishSensorCalibrationText("[cal] calibration started: 2 accel");
            m_sensorCalPhase = PH_ACCEL_PENDING;
            break;

        case PH_ACCEL_PENDING:
            if (m_sensorCalFaceMask == 0U) {
                PublishSensorCalibrationText("[cal] pending: back left right up down");
            }
            m_sensorCalPhase = PH_ACCEL_WAIT;
            break;

        case PH_ACCEL_WAIT:
            if (!haveImu || !CalStill(imu, kAccelGyroMax)) {
                m_sensorCalRestCount = 0U;
                memset(m_sensorCalRestAccSum, 0, sizeof(m_sensorCalRestAccSum));
                break;
            }
            m_sensorCalRestCount++;
            for (i = 0U; i < 3U; i++) { m_sensorCalRestAccSum[i] += imu.fAcc[i]; }
            if (m_sensorCalRestCount >= kAccelRestTicks) {
                PublishSensorCalibrationText("[cal] detected rest position, hold still...");
                m_sensorCalPhase = PH_ACCEL_FACE;
            }
            break;

        case PH_ACCEL_FACE: {
            float mean[3];
            uint8_t side;
            const float inv = 1.0f / static_cast<float>(kAccelRestTicks);
            for (i = 0U; i < 3U; i++) { mean[i] = m_sensorCalRestAccSum[i] * inv; }
            m_sensorCalRestCount = 0U;
            memset(m_sensorCalRestAccSum, 0, sizeof(m_sensorCalRestAccSum));
            side = CalDetectFace(mean);
            if ((m_sensorCalFaceMask & static_cast<uint8_t>(1U << side)) != 0U) {
                PublishSensorCalibrationText("[cal] hold vehicle still on a pending side");
                m_sensorCalPhase = PH_ACCEL_WAIT;
                break;
            }
            snprintf(text, sizeof(text), "[cal] %s orientation detected", kSide[side]);
            PublishSensorCalibrationText(text);
            m_sensorCalFace = side;
            m_sensorCalPhase = PH_ACCEL_MEAS;
            break;
        }

        case PH_ACCEL_MEAS:
            snprintf(text, sizeof(text), "[cal] Hold still, measuring %s side", kSide[m_sensorCalFace]);
            PublishSensorCalibrationText(text);
            m_sensorCalSampleCount = 0U;
            memset(m_sensorCalSampleAccSum, 0, sizeof(m_sensorCalSampleAccSum));
            m_sensorCalPhase = PH_ACCEL_SAMPLE;
            break;

        case PH_ACCEL_SAMPLE:
            if (!haveImu) { FinishSensorCalibration(false, false, "accel IMU read failed"); break; }
            if (!CalStill(imu, kAccelGyroMax)) {
                PublishSensorCalibrationText("[cal] detected motion, hold still...");
                m_sensorCalSampleCount = 0U;
                memset(m_sensorCalSampleAccSum, 0, sizeof(m_sensorCalSampleAccSum));
                m_sensorCalPhase = PH_ACCEL_WAIT;
                break;
            }
            for (i = 0U; i < 3U; i++) { m_sensorCalSampleAccSum[i] += imu.fAcc[i]; }
            m_sensorCalSampleCount++;
            if (m_sensorCalSampleCount >= kAccelSamples) {
                const float inv = 1.0f / static_cast<float>(kAccelSamples);
                for (i = 0U; i < 3U; i++) {
                    m_sensorCalFaceAcc[m_sensorCalFace][i] = m_sensorCalSampleAccSum[i] * inv;
                }
                m_sensorCalPhase = PH_ACCEL_SIDE_RESULT;
            }
            break;

        case PH_ACCEL_SIDE_RESULT: {
            char t0[12], t1[12], t2[12];
            CalFormat3(t0, sizeof(t0), m_sensorCalFaceAcc[m_sensorCalFace][0]);
            CalFormat3(t1, sizeof(t1), m_sensorCalFaceAcc[m_sensorCalFace][1]);
            CalFormat3(t2, sizeof(t2), m_sensorCalFaceAcc[m_sensorCalFace][2]);
            snprintf(text, sizeof(text), "[cal] %s side result: [%s %s %s]",
                     kSide[m_sensorCalFace], t0, t1, t2);
            PublishSensorCalibrationText(text);
            m_sensorCalPhase = PH_ACCEL_SIDE_DONE;
            break;
        }

        case PH_ACCEL_SIDE_DONE:
            snprintf(text, sizeof(text), "[cal] %s side done, rotate to a different side",
                     kSide[m_sensorCalFace]);
            PublishSensorCalibrationText(text);
            m_sensorCalFaceMask |= static_cast<uint8_t>(1U << m_sensorCalFace);
            m_sensorCalFaceCount++;
            m_sensorCalFace = 0xFFU;
            m_sensorCalPhase = PH_ACCEL_PROGRESS;
            break;

        case PH_ACCEL_PROGRESS:
            snprintf(text, sizeof(text), "[cal] progress <%u>",
                     static_cast<unsigned>((m_sensorCalFaceCount * 100U) / 6U));
            PublishSensorCalibrationText(text);
            m_sensorCalPhase = (m_sensorCalFaceMask == 0x3FU) ? PH_ACCEL_FINISH : PH_ACCEL_PENDING_MORE;
            break;

        case PH_ACCEL_PENDING_MORE:
            PublishSensorCalibrationText("[cal] pending: ...");
            m_sensorCalPhase = PH_ACCEL_WAIT;
            break;

        case PH_ACCEL_FINISH: {
            float off[3], denom[3];
            float A[9], invA[9], Tfit[9], invMc[9], Tnew[9], bNew[3];
            TImuCalib& c = m_sensorCalib.sICM42688;
            bool bad = false;

            // 1) 正反面均值求残余零偏；残余跨度用于合理性检查。
            for (i = 0U; i < 3U; i++) {
                const float p = m_sensorCalFaceAcc[kAxisPos[i]][i];
                const float m = m_sensorCalFaceAcc[kAxisNeg[i]][i];
                off[i] = (p + m) * 0.5f;
                denom[i] = (fabsf(p) + fabsf(m)) / (2.0f * kGravity);
                if (fabsf(off[i]) > kAccelOffMax ||
                    denom[i] < kAccelScaleMin || denom[i] > kAccelScaleMax) {
                    bad = true;
                }
            }

            // 2) PX4 加速计校准模型：
            //    z = T * (y - offset)，六个参考向量为 ±g 的坐标轴方向。
            //    用三个正面 y=+g 的测量构造 A，残余 3x3 变换 Tfit 满足
            //    Tfit * (y_positive - off) = g * I。
            for (i = 0U; i < 3U; i++) {
                for (uint8_t j = 0U; j < 3U; j++) {
                    A[i * 3U + j] = m_sensorCalFaceAcc[kAxisPos[i]][j] - off[j];
                }
            }
            if (bad) {
                fprintf(stderr,
                        "[A35] ACCEL sanity FAIL: off=[%.6f %.6f %.6f] "
                        "denom=[%.6f %.6f %.6f] bounds: |off|<=%.2f scale=[%.2f,%.2f]\n",
                        static_cast<double>(off[0]), static_cast<double>(off[1]),
                        static_cast<double>(off[2]), static_cast<double>(denom[0]),
                        static_cast<double>(denom[1]), static_cast<double>(denom[2]),
                        static_cast<double>(kAccelOffMax),
                        static_cast<double>(kAccelScaleMin),
                        static_cast<double>(kAccelScaleMax));
                FinishSensorCalibration(false, false, "accel offset/scale out of range");
                break;
            }
            if (!CalInvert3x3(A, invA)) {
                FinishSensorCalibration(false, false, "accel positive-face matrix singular");
                break;
            }
            for (i = 0U; i < 3U; i++) {
                for (uint8_t j = 0U; j < 3U; j++) {
                    Tfit[i * 3U + j] = kGravity * invA[j * 3U + i];
                }
                if (!std::isfinite(Tfit[i * 3U + i]) ||
                    Tfit[i * 3U + i] < kAccelScaleMin ||
                    Tfit[i * 3U + i] > kAccelScaleMax) {
                    bad = true;
                }
            }
            if (bad) {
                fprintf(stderr,
                        "[A35] ACCEL fit FAIL: Tfit diagonal=[%.6f %.6f %.6f] "
                        "allowed scale=[%.2f,%.2f]\n",
                        static_cast<double>(Tfit[0]), static_cast<double>(Tfit[4]),
                        static_cast<double>(Tfit[8]),
                        static_cast<double>(kAccelScaleMin),
                        static_cast<double>(kAccelScaleMax));
                FinishSensorCalibration(false, false, "accel fitted scale out of range");
                break;
            }
            if (!CalInvert3x3(c.fAccScale, invMc)) {
                FinishSensorCalibration(false, false, "current accel matrix singular");
                break;
            }

            // 3) 与 M33 当前使用的 fAccBias/fAccScale 复合。
            //    当前输出 y = M_current * (raw - b_current)，本次拟合 z = Tfit * (y - off)。
            for (i = 0U; i < 3U; i++) {
                bNew[i] = c.fAccBias[i] +
                          invMc[i * 3U + 0U] * off[0] +
                          invMc[i * 3U + 1U] * off[1] +
                          invMc[i * 3U + 2U] * off[2];
            }
            CalMul3x3(Tfit, c.fAccScale, Tnew);

            // 4) 用全部六个面做独立残差检查（三个正面只用于拟合，反面用于验证）。
            //    残差 e_f = Tfit * (y_f - off) - g * unit(f)，单位 m/s^2。
            float maxErr = 0.0f;
            float sumSq = 0.0f;
            uint32_t count = 0U;
            float maxAxisErr[3] = {0.0f, 0.0f, 0.0f};
            double errSqAxis[3] = {0.0, 0.0, 0.0};
            double errCross[9] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            const double nFaces = 6.0;
            for (uint8_t f = 0U; f < 6U; f++) {
                float target[3] = {0.0f, 0.0f, 0.0f};
                float e[3] = {0.0f, 0.0f, 0.0f};
                for (i = 0U; i < 3U; i++) {
                    if (f == kAxisPos[i]) { target[i] = kGravity; }
                    if (f == kAxisNeg[i]) { target[i] = -kGravity; }
                }
                for (i = 0U; i < 3U; i++) {
                    const float z = Tfit[i * 3U + 0U] * (m_sensorCalFaceAcc[f][0] - off[0]) +
                                    Tfit[i * 3U + 1U] * (m_sensorCalFaceAcc[f][1] - off[1]) +
                                    Tfit[i * 3U + 2U] * (m_sensorCalFaceAcc[f][2] - off[2]);
                    e[i] = z - target[i];
                    if (fabsf(e[i]) > maxErr) { maxErr = fabsf(e[i]); }
                    if (fabsf(e[i]) > maxAxisErr[i]) { maxAxisErr[i] = fabsf(e[i]); }
                    sumSq += e[i] * e[i];
                    errSqAxis[i] += static_cast<double>(e[i] * e[i]);
                    count++;
                }
                for (i = 0U; i < 3U; i++) {
                    for (uint8_t j = 0U; j < 3U; j++) {
                        errCross[i * 3U + j] += static_cast<double>(e[i]) * static_cast<double>(e[j]);
                    }
                }
            }
            const float rmsErr = (count > 0U) ? sqrtf(sumSq / static_cast<float>(count)) : 0.0f;
            float cov[9];
            float rmsAxis[3];
            for (i = 0U; i < 3U; i++) {
                rmsAxis[i] = static_cast<float>(sqrt(errSqAxis[i] / nFaces));
                for (uint8_t j = 0U; j < 3U; j++) {
                    cov[i * 3U + j] = static_cast<float>(errCross[i * 3U + j] / nFaces);
                }
            }

            // 5) 输出最终应用的 3x3 矩阵、偏置和校验残差。
            CalPrint3x3("ACCEL final applied 3x3 matrix", Tnew);
            CalPrint3("ACCEL final bias", bNew);
            CalPrint3x3("ACCEL validation error covariance (m/s^2)^2", cov);
            fprintf(stderr,
                    "[A35] ACCEL validation per-axis rms=[%.6f %.6f %.6f] "
                    "max=[%.6f %.6f %.6f] (m/s^2)\n",
                    static_cast<double>(rmsAxis[0]), static_cast<double>(rmsAxis[1]),
                    static_cast<double>(rmsAxis[2]), static_cast<double>(maxAxisErr[0]),
                    static_cast<double>(maxAxisErr[1]), static_cast<double>(maxAxisErr[2]));
            fprintf(stderr, "[A35] ACCEL check: max_err=%.6f rms_err=%.6f (m/s^2)\n",
                    static_cast<double>(maxErr), static_cast<double>(rmsErr));

            for (i = 0U; i < 3U; i++) {
                for (uint8_t j = 0U; j < 3U; j++) {
                    c.fAccScale[i * 3U + j] = Tnew[i * 3U + j];
                }
                c.fAccBias[i] = bNew[i];
            }
            FinishSensorCalibration(true, false);
            break;
        }

        case PH_MAG_START:
            PublishSensorCalibrationText("[cal] calibration started: 2 mag");
            m_sensorCalPhase = PH_MAG_PENDING;
            break;

        case PH_MAG_PENDING:
            if (m_sensorCalFaceMask == 0U) {
                PublishSensorCalibrationText("[cal] pending: back left right up down");
            }
            m_sensorCalPhase = PH_MAG_WAIT;
            break;

        case PH_MAG_WAIT:
            if (!haveImu || !CalStill(imu, kMagGyroMax)) {
                m_sensorCalRestCount = 0U;
                memset(m_sensorCalRestAccSum, 0, sizeof(m_sensorCalRestAccSum));
                break;
            }
            m_sensorCalRestCount++;
            for (i = 0U; i < 3U; i++) { m_sensorCalRestAccSum[i] += imu.fAcc[i]; }
            if (m_sensorCalRestCount >= kMagRestTicks) {
                PublishSensorCalibrationText("[cal] detected rest position, hold still...");
                m_sensorCalPhase = PH_MAG_FACE;
            }
            break;

        case PH_MAG_FACE: {
            float mean[3], norm;
            uint8_t side;
            const float inv = 1.0f / static_cast<float>(kMagRestTicks);
            for (i = 0U; i < 3U; i++) { mean[i] = m_sensorCalRestAccSum[i] * inv; }
            m_sensorCalRestCount = 0U;
            memset(m_sensorCalRestAccSum, 0, sizeof(m_sensorCalRestAccSum));
            side = CalDetectFace(mean);
            if ((m_sensorCalFaceMask & static_cast<uint8_t>(1U << side)) != 0U) {
                PublishSensorCalibrationText("[cal] hold vehicle still on a pending side");
                m_sensorCalPhase = PH_MAG_WAIT;
                break;
            }
            norm = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
            if (norm < 1.0f) { FinishSensorCalibration(false, false, "mag face accel norm invalid"); break; }
            for (i = 0U; i < 3U; i++) { m_sensorCalFaceNormal[i] = mean[i] / norm; }
            m_sensorCalTurnDeg = 0.0f;
            m_sensorCalSlot = 0U;
            memset(m_sensorCalSampleMagSum, 0, sizeof(m_sensorCalSampleMagSum));
            snprintf(text, sizeof(text), "[cal] %s orientation detected", kSide[side]);
            PublishSensorCalibrationText(text);
            m_sensorCalFace = side;
            m_sensorCalPhase = PH_MAG_ROTATE;
            break;
        }

        case PH_MAG_ROTATE:
            PublishSensorCalibrationText("[cal] Rotate vehicle");
            m_sensorCalTurnDeg = 0.0f;
            m_sensorCalSlot = 0U;
            memset(m_sensorCalSampleMagSum, 0, sizeof(m_sensorCalSampleMagSum));
            m_sensorCalPhase = PH_MAG_SAMPLE;
            break;

        case PH_MAG_SAMPLE: {
            if (!haveImu) { FinishSensorCalibration(false, false, "mag IMU read failed"); break; }
            if (!haveMag) { FinishSensorCalibration(false, false, "mag read failed"); break; }
            float accNorm = sqrtf(imu.fAcc[0] * imu.fAcc[0] + imu.fAcc[1] * imu.fAcc[1] +
                                  imu.fAcc[2] * imu.fAcc[2]);
            if (accNorm < 1.0f) {
                PublishSensorCalibrationText("[cal] detected motion, hold still...");
                m_sensorCalTurnDeg = 0.0f; m_sensorCalSlot = 0U;
                m_sensorCalPhase = PH_MAG_WAIT;
                break;
            }
            const float dot = (imu.fAcc[0] * m_sensorCalFaceNormal[0] +
                               imu.fAcc[1] * m_sensorCalFaceNormal[1] +
                               imu.fAcc[2] * m_sensorCalFaceNormal[2]) / accNorm;
            if (dot < kMagFaceAlign) {
                PublishSensorCalibrationText("[cal] detected motion, hold still...");
                m_sensorCalTurnDeg = 0.0f; m_sensorCalSlot = 0U;
                m_sensorCalPhase = PH_MAG_WAIT;
                break;
            }
            const float step = (imu.fGyro[0] * m_sensorCalFaceNormal[0] +
                                imu.fGyro[1] * m_sensorCalFaceNormal[1] +
                                imu.fGyro[2] * m_sensorCalFaceNormal[2]) * 0.05f * kRadToDeg;
            m_sensorCalTurnDeg += step;
            const uint8_t next = static_cast<uint8_t>(m_sensorCalSlot + 1U);
            if ((next <= kMagSamples) &&
                (fabsf(m_sensorCalTurnDeg) >= static_cast<float>(next) * kMagSlotDeg)) {
                m_sensorCalSampleMagSum[0] += mag.fMag.x;
                m_sensorCalSampleMagSum[1] += mag.fMag.y;
                m_sensorCalSampleMagSum[2] += mag.fMag.z;
                m_sensorCalSlot = next;
                const uint16_t sampleIndex =
                    static_cast<uint16_t>(static_cast<uint16_t>(m_sensorCalFace) * kMagSamples +
                                          static_cast<uint16_t>(next - 1U));
                if ((sampleIndex < 96U) && (m_sensorCalMagSampleCount < 96U)) {
                    m_sensorCalMagSamples[sampleIndex][0] = mag.fMag.x;
                    m_sensorCalMagSamples[sampleIndex][1] = mag.fMag.y;
                    m_sensorCalMagSamples[sampleIndex][2] = mag.fMag.z;
                    m_sensorCalMagSampleCount++;
                }
                snprintf(text, sizeof(text), "[cal] %s side calibration: progress <%u>",
                         kSide[m_sensorCalFace],
                         static_cast<unsigned>((m_sensorCalSlot * 100U) / kMagSamples));
                PublishSensorCalibrationText(text);
                if (m_sensorCalSlot >= kMagSamples) {
                    const float inv = 1.0f / static_cast<float>(kMagSamples);
                    for (i = 0U; i < 3U; i++) {
                        m_sensorCalFaceMag[m_sensorCalFace][i] = m_sensorCalSampleMagSum[i] * inv;
                    }
                    m_sensorCalPhase = PH_MAG_SIDE_DONE;
                }
            }
            break;
        }

        case PH_MAG_SIDE_DONE:
            snprintf(text, sizeof(text), "[cal] %s side done, rotate to a different side",
                     kSide[m_sensorCalFace]);
            PublishSensorCalibrationText(text);
            m_sensorCalFaceMask |= static_cast<uint8_t>(1U << m_sensorCalFace);
            m_sensorCalFaceCount++;
            m_sensorCalFace = 0xFFU;
            m_sensorCalPhase = PH_MAG_PROGRESS;
            break;

        case PH_MAG_PROGRESS:
            snprintf(text, sizeof(text), "[cal] progress <%u>",
                     static_cast<unsigned>((m_sensorCalFaceCount * 100U) / 6U));
            PublishSensorCalibrationText(text);
            m_sensorCalPhase = (m_sensorCalFaceMask == 0x3FU) ? PH_MAG_FINISH : PH_MAG_PENDING_MORE;
            break;

        case PH_MAG_PENDING_MORE:
            PublishSensorCalibrationText("[cal] pending: ...");
            m_sensorCalPhase = PH_MAG_WAIT;
            break;

        case PH_MAG_FINISH: {
            float bias[3], scale[3], meanRadius, maxErr, rmsErr;
            TMagCalib& c = m_sensorCalib.sIST8310;

            fprintf(stderr, "[A35] MAG fit input: samples=%u\n",
                    static_cast<unsigned>(m_sensorCalMagSampleCount));

            bool fitOk = CalFitMagEllipsoid(m_sensorCalMagSamples,
                                            m_sensorCalMagSampleCount,
                                            bias, scale,
                                            &meanRadius, &maxErr, &rmsErr);
            const char* fitMode = "ellipsoid";
            if (!fitOk) {
                fprintf(stderr, "[A35] MAG ellipsoid fit failed, trying sphere fallback\n");
                fitOk = CalFitMagSphere(m_sensorCalMagSamples,
                                        m_sensorCalMagSampleCount,
                                        bias, scale,
                                        &meanRadius, &maxErr, &rmsErr);
                fitMode = "sphere";
            }
            if (!fitOk) {
                fprintf(stderr, "[A35] MAG fit failed: samples=%u\n",
                        static_cast<unsigned>(m_sensorCalMagSampleCount));
                FinishSensorCalibration(false, false, "mag fit failed");
                break;
            }

            bool biasBad = false;
            bool scaleBad = false;
            for (i = 0U; i < 3U; i++) {
                if (fabsf(bias[i]) > kMagOffMax) {
                    biasBad = true;
                }
                if (scale[i] < kMagScaleMin || scale[i] > kMagScaleMax) {
                    scaleBad = true;
                    fprintf(stderr,
                            "[A35] MAG diag gate FAIL: %c=%.6f allowed=[%.2f,%.2f]\n",
                            "XYZ"[i], static_cast<double>(scale[i]),
                            static_cast<double>(kMagScaleMin),
                            static_cast<double>(kMagScaleMax));
                }
            }

            fprintf(stderr, "[A35] MAG fit mode: %s\n", fitMode);
            CalPrint3("MAG fit bias", bias);
            CalPrint3("MAG fit scale", scale);
            fprintf(stderr,
                    "[A35] MAG fit check: samples=%u radius=%.6f "
                    "max_err=%.6f rms_err=%.6f\n",
                    static_cast<unsigned>(m_sensorCalMagSampleCount),
                    static_cast<double>(meanRadius),
                    static_cast<double>(maxErr),
                    static_cast<double>(rmsErr));
            fprintf(stderr,
                    "[A35] MAG diag gate: X=%.6f Y=%.6f Z=%.6f allowed=[%.2f,%.2f]\n",
                    static_cast<double>(scale[0]), static_cast<double>(scale[1]),
                    static_cast<double>(scale[2]), static_cast<double>(kMagScaleMin),
                    static_cast<double>(kMagScaleMax));
            if (biasBad || scaleBad) {
                if (biasBad) {
                    fprintf(stderr,
                            "[A35] MAG bias gate FAIL: |bias|=[%.6f %.6f %.6f] limit=%.1f\n",
                            static_cast<double>(fabsf(bias[0])),
                            static_cast<double>(fabsf(bias[1])),
                            static_cast<double>(fabsf(bias[2])),
                            static_cast<double>(kMagOffMax));
                }
                FinishSensorCalibration(false, false,
                                        scaleBad ? "mag diag scale out of range" : "mag bias out of range");
                break;
            }

            for (i = 0U; i < 3U; i++) {
                for (uint8_t j = 0U; j < 3U; j++) {
                    c.fMagScale[i * 3U + j] = (i == j) ? scale[i] : 0.0f;
                }
                c.fMagBias[i] = bias[i];
            }
            CalPrint3x3("MAG final 3x3 matrix", c.fMagScale);
            FinishSensorCalibration(true, false);
            break;
        }

        default:
            FinishSensorCalibration(false, false, "invalid calibration state");
            break;
    }
}
