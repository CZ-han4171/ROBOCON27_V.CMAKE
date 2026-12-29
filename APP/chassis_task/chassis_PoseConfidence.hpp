/**
 * @file chassis_PoseConfidence.hpp
 * @author CZhan
 * @brief 六维底盘定位。场地信息由 IFieldModel 提供，默认不启用场地观测。
 *
 * 同一 chassisTask 内依次写入新样本、调用 Update、读取 GetChassisData。
 * sensors、field 必须比解算器活得久，建议都静态分配。跨任务传输仍用 Topic。
 * 单位 m、s、rad，时间戳为下位机统一时基的 us。仅 LidarPose::yaw 沿用协议的 deg。
 *
 * static LocalizationSensors sensors;
 * static RC2027Field field;
 * static ChassisLocalization localization(sensors);
 * 初始化一次：localization.BindFieldModel(field); localization.Init(param, initial);
 * 仅新帧到达时：sensors.imu.Update(imu); sensors.lidar.Update(lidar, sample_us);
 * 每周期：localization.Update(); chassis_data_pub_cmd = localization.GetChassisData();
 * 旧的积分/雷达直接覆盖/IMU 直接覆盖不应再写入这份融合结果。
 */
#pragma once

#include "chassis_types.hpp"
#include "bsp_dwt.h"
#include "topic_pool.hpp"
#include "host_msgs.hpp"
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

struct PoseConfidence {
    // 本次 Update 的接受评分。无新帧时评分清零，通信状态另看 online。
    float x{}, y{}, yaw{};
    bool online{}, available{};
    float vx{}, vy{}, w{};
};

inline float CalcConfidence(float error, float good, float bad) {
    if (!std::isfinite(error) || !std::isfinite(good) || !std::isfinite(bad) || bad <= good)
        return 0.0f;
    return std::clamp((bad - std::fabs(error)) / (bad - good), 0.0f, 1.0f);
}

// 数据源只记录事实。每个读取者独立消费序号，不清除其他读取者的更新标记。
template<class T>
struct SensorData {
    T data{};
    uint64_t timestamp_us{};   // 采集时刻。无采集时间戳时用接收时刻近似
    uint64_t receive_us{};
    uint32_t seq{};
    bool initialized{};

    void Update(const T& value) {
        const auto now = DWT_GetTimeline_us();
        Store(value, now, now);
    }
    void Update(const T& value, uint64_t sample_us) {
        Store(value, sample_us, DWT_GetTimeline_us());
    }

    float GetAge(uint64_t now) const {
        return initialized && now >= timestamp_us
            ? static_cast<float>(now - timestamp_us) * 1e-6f
            : std::numeric_limits<float>::infinity();
    }
    bool IsTimeout(uint64_t now, float seconds) const {
        return !initialized || now < receive_us ||
               !(static_cast<float>(now - receive_us) * 1e-6f < seconds);
    }

private:
    void Store(const T& value, uint64_t sample, uint64_t now) {
        if (sample > now || (initialized && sample < timestamp_us && now >= receive_us)) return;
        data = value;
        timestamp_us = sample;
        receive_us = now;
        initialized = true;
        ++seq;
    }
};

template<class T>
class SensorReader {
public:
    explicit SensorReader(const SensorData<T>& source) : source_(source) {}
    void Refresh(uint64_t now) {
        now_ = now;
        updated_ = source_.initialized && source_.seq != last_seq_;
        last_seq_ = source_.seq;  // 被拒绝的帧也只评估一次
    }
    const T& GetData() const { return source_.data; }
    bool IsUpdated() const { return updated_; }
    float GetAge() const { return source_.GetAge(now_); }
    bool IsTimeout(float timeout) const { return source_.IsTimeout(now_, timeout); }
private:
    const SensorData<T>& source_;
    uint64_t now_{};
    uint32_t last_seq_{};
    bool updated_{};
};

enum class OdometrySource : uint8_t { None, OmniWheel, LiftWheel };
struct OdometryData {
    OdometrySource source{OdometrySource::None};
    float vx_body{}, vy_body{}, w{};   // 正运动学的车体系速度，未旋转、未积分
    float wheel_residual{};           // ||轮线速度 - A * 车体速度||，m/s
    float contact_quality{1.0f};
};

struct LidarData {
    LidarPose pose{};
    float match_quality{1.0f};         // 当前 USB 协议没有质量字段，默认不额外降权
    LidarData() = default;
    LidarData(const LidarPose& p, float quality = 1.0f) : pose(p), match_quality(quality) {}
};

struct DT35Data {
    float distance{};
    bool valid{};
};

enum class PhotogateID : uint8_t { FrontUp, HindUp, FrontDown, HindDown };
enum class PhotogateEdge : uint8_t { Rising, Falling };
struct PhotogateEvent {
    PhotogateID id{};
    PhotogateEdge edge{};
};

// 同一周期不同光电门可同时触发。每个通道只保存最近一次已消抖事件。
struct PhotogateInputs {
    std::array<SensorData<PhotogateEvent>, 4> channels{};
    void Update(PhotogateEvent e) {
        const auto i = static_cast<size_t>(e.id);
        if (i < channels.size()) channels[i].Update(e);
    }
    void Update(PhotogateEvent e, uint64_t sample_us) {
        const auto i = static_cast<size_t>(e.id);
        if (i < channels.size()) channels[i].Update(e, sample_us);
    }
};

struct TerrainData {
    std::optional<uint16_t> level;    // 空表示层级未知，不假定层数和编号
    bool is_top{}, is_climbing{};
    LiftState lift_state{LiftState::Collapse};
    LiftControl lift_mode{LiftControl::COLLAPSE};
};

struct LocalizationSensors {
    SensorData<OdometryData> odom;
    SensorData<pub_imu_data> imu;
    SensorData<LidarData> lidar;
    SensorData<DT35Data> dt35;
    PhotogateInputs photogate;
    TerrainData terrain{};
};

using StateCovariance = Eigen::Matrix<float, 6, 6>;
struct RobotState {
    Chassis_data data{};              // x,y,yaw,vx,vy,w。平移速度使用场地坐标系
    StateCovariance covariance = StateCovariance::Identity();
    uint64_t timestamp{};             // us
};

struct WallSegment {
    float x1{}, y1{}, x2{}, y2{};
};
struct EdgeConstraint {
    float x1{}, y1{}, x2{}, y2{};
    float sigma{};                    // 边缘定位标准差，必须为正
};

class IFieldModel {
public:
    virtual ~IFieldModel() = default;
    // 按采集时刻确认目标、可见性、遮挡、触发顺序等。无法唯一确定时返回空。
    virtual std::optional<WallSegment> GetDT35Wall(
        const RobotState&, const DT35Data&, const TerrainData&, uint64_t) const {
        return std::nullopt;
    }
    virtual std::optional<EdgeConstraint> GetPhotogateConstraint(
        const RobotState&, const PhotogateEvent&, const TerrainData&, uint64_t) const {
        return std::nullopt;
    }
};

// 空场地示例：没有墙面、台阶或任何默认坐标。以后只需覆盖需要的接口。
class RC2027Field : public IFieldModel {};

// 以下为调试初值，需按实车噪声、安装位置和采样频率标定。
struct LocalizationParam {
    struct Motion {
        float q_x{1.0f}, q_y{1.0f}, q_w{2.0f}; // 连续白噪声加速度谱密度
        float max_dt{0.1f};                  // 长时间停调度后不能沿用旧速度外推
    } motion;
    struct Odometry {
        float sigma_vx{0.08f}, sigma_vy{0.08f}, sigma_w{0.12f};
        float sigma_lift{0.12f};
        float residual_good{0.05f}, residual_bad{0.40f};
        float timeout{0.05f};
    } odom;
    struct Imu {
        float sigma_yaw{0.025f}, sigma_w{0.04f};
        float yaw_offset{};                  // 场地航向 = 原始航向 + offset
        float timeout{0.05f};
    } imu;
    struct Lidar {
        float sigma_x{0.03f}, sigma_y{0.03f}, sigma_yaw{0.05f};
        float timeout{0.15f};
        bool use_yaw{true};
    } lidar;
    struct Laser {
        float offset_x{}, offset_y{}, install_yaw{};
        float sigma{0.02f}, timeout{0.10f};
        float min_distance{}, max_distance{std::numeric_limits<float>::infinity()};
        float min_normal_cos{0.9f};           // |光线方向 · 墙法线|
    } dt35;
    struct Gate {
        struct Offset { float x{}, y{}; };
        std::array<Offset, 4> offsets{};      // 按 PhotogateID 排列
        float timeout{0.05f};
    } photogate;
    struct Recovery {
        uint16_t confirmations{3};
        float min_quality{0.7f};
        float agreement_sigma{3.0f};
        float max_gap{0.2f};
        float lost_after{0.5f};
    } recovery;
    float nis_limit{10.828f};                // 每个标量观测单独门控
};

enum class LocalizationMode : uint8_t {
    Initializing, Normal, Degraded, PredictionSuspect, Relocalizing, Lost
};

struct LocalizationConfidence {
    PoseConfidence odom, imu, lidar, dt35, photogate;
};

struct MeasurementQuality {
    float self_confidence{}, innovation_score{}, nis{}, innovation{};
    bool accepted{};
};

struct LocalizationDebug {
    float dt{};
    std::array<MeasurementQuality, 3> odom{};   // vx_body, vy_body, w
    std::array<MeasurementQuality, 2> imu{};    // yaw, gyro_z
    std::array<MeasurementQuality, 3> lidar{};  // x, y, yaw
    MeasurementQuality dt35{};
    std::array<MeasurementQuality, 4> photogate{};
    uint32_t recovery_count{};
    bool numerical_fault{};
};

// 固定维度六维 EKF。R 按独立标量近似，保留完整状态协方差和跨轴的 H。
// 各观测共用同一线性化点。先统一门控，再顺序融合，避免每次求大矩阵的逆。
namespace chassis_localization {
enum Axis { X, Y, Yaw, Vx, Vy, W };
using Vector = Eigen::Matrix<float, 6, 1>;

inline float Wrap(float a) { return std::remainder(a, 6.28318530718f); }
inline Vector Values(const Chassis_data& d) {
    Vector v;
    v << d.x, d.y, d.yaw, d.vx, d.vy, d.w;
    return v;
}

struct Observation {
    Vector h = Vector::Zero();        // H 的转置
    float variance{};
    MeasurementQuality quality{};

    void Set(float innovation, float sigma, float confidence, float delay_var = 0.0f) {
        if (!std::isfinite(innovation) || !std::isfinite(sigma) || sigma <= 0 ||
            !std::isfinite(confidence) || confidence <= 0 || !h.allFinite()) return;
        confidence = std::min(confidence, 1.0f);
        const float r = sigma * sigma / confidence + delay_var;
        if (!std::isfinite(r) || r <= 0) return;
        quality.self_confidence = confidence;
        quality.innovation = innovation;
        variance = r;
    }
    void Evaluate(const StateCovariance& p, float limit) {
        if (variance <= 0) return;
        const float s = h.dot(p * h) + variance;
        quality.accepted = false;
        if (!(s > 0) || !std::isfinite(s)) return;
        const float r = quality.innovation / std::sqrt(s);
        quality.nis = r * r;
        const float cutoff = std::sqrt(limit);
        quality.innovation_score = CalcConfidence(r, std::min(2.0f, cutoff * 0.8f), cutoff);
        quality.accepted = std::isfinite(quality.nis) && quality.nis <= limit;
    }
};

class KalmanFilter6D {
public:
    static void Predict(RobotState& state, float dt, const LocalizationParam::Motion& m) {
        auto& d = state.data;
        d.x += d.vx * dt;
        d.y += d.vy * dt;
        d.yaw = Wrap(d.yaw + d.w * dt);

        // P = F P Fᵀ + Q。直接对前三行/列消元，避免 6x6 临时矩阵。
        auto& p = state.covariance;
        for (int i = 0; i < 3; ++i) p.row(i) += dt * p.row(i + 3);
        for (int i = 0; i < 3; ++i) p.col(i) += dt * p.col(i + 3);
        const float q[] = {m.q_x, m.q_y, m.q_w};
        for (int i = 0; i < 3; ++i) {
            const float v = q[i] * dt;
            p(i, i) += v * dt * dt / 3.0f;
            p(i, i + 3) += v * dt * 0.5f;
            p(i + 3, i) = p(i, i + 3);
            p(i + 3, i + 3) += v;
        }
    }

    // delta 始终相对于公共预测值。残差扣除本轮此前观测已经修正的部分。
    bool Correct(const Observation& obs, Vector& delta, StateCovariance& p) {
        const auto& h = obs.h;
        const Vector ph = p * h;
        const float s = h.dot(ph) + obs.variance;
        if (!(s > 0) || !std::isfinite(s)) return false;
        const Vector k = ph / s;
        delta += k * (obs.quality.innovation - h.dot(delta));

        // Joseph 形式：B = (I-KH)P，P = B(I-KH)ᵀ + KRKᵀ。
        scratch_ = p;
        scratch_.noalias() -= k * ph.transpose();
        const Vector bh = scratch_ * h;
        for (int j = 0; j < 6; ++j) {
            for (int i = 0; i <= j; ++i) {
                const float v = scratch_(i, j) - bh(i) * k(j) + obs.variance * k(i) * k(j);
                p(i, j) = p(j, i) = v;
            }
        }
        return true;
    }

    static bool Valid(const RobotState& state) {
        const auto& p = state.covariance;
        return Values(state.data).allFinite() && p.allFinite() &&
               p.diagonal().minCoeff() >= 0 && p.isApprox(p.transpose(), 1e-5f);
    }
private:
    StateCovariance scratch_;  // 跟随解算器静态分配
};

struct Segment {
    float x{}, y{}, nx{}, ny{}, length{};
    template<class Line>
    bool Init(const Line& l) {
        x = l.x1;
        y = l.y1;
        const float dx = l.x2 - x, dy = l.y2 - y;
        length = std::sqrt(dx * dx + dy * dy);
        if (!std::isfinite(length) || length < 1e-5f) return false;
        nx = -dy / length;
        ny = dx / length;
        return true;
    }
    bool Contains(float px, float py) const {
        const float along = ny * (px - x) - nx * (py - y);
        return along >= 0 && along <= length;
    }
};
} // namespace chassis_localization

class ChassisLocalization {
    using Observation = chassis_localization::Observation;
    using Vector = chassis_localization::Vector;
    using Filter = chassis_localization::KalmanFilter6D;
    using Axis = chassis_localization::Axis;
    enum Slot : size_t { OdomX, OdomY, OdomW, ImuYaw, Gyro, LidarX, LidarY, LidarYaw,
                         Laser, Gate0, Gate1, Gate2, Gate3, Count };

public:
    explicit ChassisLocalization(const LocalizationSensors& sensors)
        : sensors_(sensors), odom_(sensors.odom), imu_(sensors.imu),
          lidar_(sensors.lidar), laser_(sensors.dt35) {}
    ChassisLocalization(LocalizationSensors&&) = delete;

    void BindFieldModel(const IFieldModel& field) { field_ = &field; }
    void BindFieldModel(IFieldModel&&) = delete;
    void UnbindFieldModel() { field_ = nullptr; }

    // initial.data 需与雷达场地坐标系对齐。timestamp 为 0 表示从现在开始。
    void Init(const LocalizationParam& param, const RobotState& initial) {
        param_ = param;
        Reset(initial);
    }
    void Reset(const RobotState& initial) {
        state_ = initial;
        if (!state_.timestamp) state_.timestamp = DWT_GetTimeline_us();
        state_.data.yaw = chassis_localization::Wrap(state_.data.yaw);
        predict_ = state_;
        confidence_ = {};
        debug_ = {};
        pending_ = {};
        recent_ = {};
        last_good_us_ = state_.timestamp;
        ready_ = Filter::Valid(state_) && param_.motion.q_x >= 0 &&
                 param_.motion.q_y >= 0 && param_.motion.q_w >= 0 &&
                 param_.motion.max_dt > 0 && param_.nis_limit > 0;
        mode_ = ready_ ? LocalizationMode::Initializing : LocalizationMode::Lost;
        // 重置前已缓存的测量属于旧状态，不能再次参与校正。
        RefreshSensors(state_.timestamp);
    }

    void Update() { Update(DWT_GetTimeline_us()); }
    void Update(uint64_t now_us) {
        if (!ready_) return;
        if (now_us < state_.timestamp) {
            mode_ = LocalizationMode::Lost;    // 时钟复位，等待外部 Reset
            ready_ = false;
            return;
        }
        debug_.dt = static_cast<float>(now_us - state_.timestamp) * 1e-6f;
        if (debug_.dt > param_.motion.max_dt) {
            mode_ = LocalizationMode::Lost;
            ready_ = false;
            return;
        }
        RefreshSensors(now_us);
        for (auto& m : obs_) m = Observation{};
        predict_ = state_;
        predict_.timestamp = now_us;
        Filter::Predict(predict_, debug_.dt, param_.motion);
        EvaluateOdometry();
        EvaluateIMU();
        EvaluateLidar();
        EvaluateDT35();
        EvaluatePhotogate();
        GateObservations();
        const bool recovering = CheckRecovery();
        if (recovering) GateObservations();
        Fusion(recovering);
    }

    Chassis_data GetChassisData() const { return state_.data; }
    const RobotState& GetState() const { return state_; }
    const RobotState& GetPredictState() const { return predict_; }
    const LocalizationConfidence& GetConfidence() const { return confidence_; }
    const LocalizationDebug& GetDebugData() const { return debug_; }
    LocalizationMode GetMode() const { return mode_; }

private:
    const LocalizationSensors& sensors_;
    const IFieldModel* field_{};
    SensorReader<OdometryData> odom_;
    SensorReader<pub_imu_data> imu_;
    SensorReader<LidarData> lidar_;
    SensorReader<DT35Data> laser_;
    std::array<uint32_t, 4> gate_seq_{};
    std::array<bool, 4> gate_new_{};
    LocalizationParam param_{};
    RobotState state_{}, predict_{}, working_{};
    Filter filter_;
    std::array<Observation, Count> obs_{};
    LocalizationConfidence confidence_{};
    LocalizationDebug debug_{};
    LocalizationMode mode_{LocalizationMode::Initializing};
    uint64_t last_good_us_{};
    bool ready_{};
    // 数据包到达只证明链路在线。Normal 要求三种主要来源近期都有有效观测。
    struct Recent {
        uint64_t time{};
        bool valid{};
        bool Check(bool accepted, uint64_t now, float timeout) {
            if (accepted) {
                valid = true;
                time = now;
            }
            return valid && (now - time) * 1e-6f < timeout;
        }
    };
    struct { Recent odom, imu, lidar; } recent_{};

    void RefreshSensors(uint64_t now) {
        odom_.Refresh(now);
        imu_.Refresh(now);
        lidar_.Refresh(now);
        laser_.Refresh(now);
        for (size_t i = 0; i < gate_seq_.size(); ++i) {
            const auto& g = sensors_.photogate.channels[i];
            gate_new_[i] = g.initialized && gate_seq_[i] != g.seq;
            gate_seq_[i] = g.seq;
        }
    }

    template<class T>
    static bool Fresh(const SensorReader<T>& r, float timeout, PoseConfidence& c) {
        c = {};
        c.online = !r.IsTimeout(timeout);
        return c.online && r.IsUpdated() && r.GetAge() < timeout;
    }

    // 对较短的采集延迟，在统一预测点按匀速回推测量时刻，同时给 H 补上速度项。
    // 这是近似补偿，不重放历史。超过各传感器的 timeout 直接拒绝。
    Chassis_data AtSample(float age) const {
        auto d = predict_.data;
        d.x -= d.vx * age;
        d.y -= d.vy * age;
        d.yaw = chassis_localization::Wrap(d.yaw - d.w * age);
        return d;
    }
    void SetPoseObservation(Observation& o, float age, float error, float sigma, float c) {
        const auto& q = param_.motion;
        const float a = o.h(Axis::X), b = o.h(Axis::Y), t = o.h(Axis::Yaw);
        o.h(Axis::Vx) = -age * a;
        o.h(Axis::Vy) = -age * b;
        o.h(Axis::W) = -age * t;
        const float delay = (a*a*q.q_x + b*b*q.q_y + t*t*q.q_w) * age * age * age / 3.0f;
        o.Set(error, sigma, c, delay);
    }

    void EvaluateOdometry() {
        const auto& p = param_.odom;
        if (!Fresh(odom_, p.timeout, confidence_.odom)) return;
        const auto& z = odom_.GetData();
        const bool omni = z.source == OdometrySource::OmniWheel;
        if (!omni && z.source != OdometrySource::LiftWheel) return;
        float quality = z.contact_quality;
        if (omni)
            quality *= CalcConfidence(z.wheel_residual, p.residual_good, p.residual_bad);

        const float age = odom_.GetAge();
        const auto d = AtSample(age);
        const float c = std::cos(d.yaw), s = std::sin(d.yaw);
        const float u = c*d.vx + s*d.vy, v = -s*d.vx + c*d.vy;
        const auto& q = param_.motion;
        auto& x = obs_[OdomX];
        x.h << 0, 0, v, c, s, -age*v;
        x.Set(z.vx_body - u, omni ? p.sigma_vx : p.sigma_lift, quality,
              age * (c*c*q.q_x + s*s*q.q_y));
        if (!omni) return;   // 升降轮不提供侧向速度或角速度，不能补两个零观测
        auto& y = obs_[OdomY];
        y.h << 0, 0, -u, -s, c, age*u;
        y.Set(z.vy_body - v, p.sigma_vy, quality, age * (s*s*q.q_x + c*c*q.q_y));
        obs_[OdomW].h(Axis::W) = 1;
        obs_[OdomW].Set(z.w - d.w, p.sigma_w, quality, q.q_w * age);
    }

    void EvaluateIMU() {
        const auto& p = param_.imu;
        if (!Fresh(imu_, p.timeout, confidence_.imu)) return;
        const auto& z = imu_.GetData();
        const float age = imu_.GetAge();
        const auto d = AtSample(age);
        obs_[ImuYaw].h(Axis::Yaw) = 1;
        SetPoseObservation(obs_[ImuYaw], age,
            chassis_localization::Wrap(z.yaw_rad + p.yaw_offset - d.yaw), p.sigma_yaw, 1);
        if (z.gyro_updated) {
            obs_[Gyro].h(Axis::W) = 1;
            obs_[Gyro].Set(z.gyro_z_rad_s - d.w, p.sigma_w, 1, param_.motion.q_w * age);
        }
    }

    void EvaluateLidar() {
        const auto& p = param_.lidar;
        if (!Fresh(lidar_, p.timeout, confidence_.lidar)) return;
        const auto& z = lidar_.GetData();
        const float age = lidar_.GetAge();
        const auto d = AtSample(age);
        obs_[LidarX].h(Axis::X) = obs_[LidarY].h(Axis::Y) = 1;
        SetPoseObservation(obs_[LidarX], age, z.pose.x - d.x, p.sigma_x, z.match_quality);
        SetPoseObservation(obs_[LidarY], age, z.pose.y - d.y, p.sigma_y, z.match_quality);
        if (p.use_yaw) {
            obs_[LidarYaw].h(Axis::Yaw) = 1;
            const float error = chassis_localization::Wrap(z.pose.yaw * 0.01745329252f - d.yaw);
            SetPoseObservation(obs_[LidarYaw], age, error, p.sigma_yaw, z.match_quality);
        }
    }

    // 线段使用场地坐标，传感器安装偏移使用车体坐标。
    void EvaluateDT35() {
        const auto& p = param_.dt35;
        const auto& t = sensors_.terrain;
        if (!Fresh(laser_, p.timeout, confidence_.dt35) || !field_ ||
            !t.level || t.is_top || t.is_climbing || t.lift_state == LiftState::Running) return;
        const auto& z = laser_.GetData();
        if (!z.valid || !std::isfinite(z.distance) || z.distance <= 0 ||
            z.distance < p.min_distance || z.distance > p.max_distance) return;
        const auto line = field_->GetDT35Wall(predict_, z, t, sensors_.dt35.timestamp_us);
        chassis_localization::Segment wall;
        if (!line || !wall.Init(*line)) return;

        const float age = laser_.GetAge();
        const auto d = AtSample(age);
        const float c = std::cos(d.yaw), s = std::sin(d.yaw);
        const float rx = c*p.offset_x - s*p.offset_y;
        const float ry = s*p.offset_x + c*p.offset_y;
        const float ux = std::cos(d.yaw + p.install_yaw), uy = std::sin(d.yaw + p.install_yaw);
        const float proj = wall.nx*ux + wall.ny*uy;
        if (std::fabs(proj) < std::max(p.min_normal_cos, 1e-4f)) return;
        // 射线起点为机器人中心 + r，命中距离 d = n·(墙上点 - 起点) / (n·u)。
        const float distance = (wall.nx*(wall.x - d.x - rx) + wall.ny*(wall.y - d.y - ry)) / proj;
        if (!(distance > 0) || distance < p.min_distance || distance > p.max_distance ||
            !wall.Contains(d.x + rx + distance*ux, d.y + ry + distance*uy)) return;

        auto& o = obs_[Laser];
        o.h(Axis::X) = -wall.nx / proj;
        o.h(Axis::Y) = -wall.ny / proj;
        o.h(Axis::Yaw) = (wall.nx*(ry + distance*uy) - wall.ny*(rx + distance*ux)) / proj;
        SetPoseObservation(o, age, z.distance - distance, p.sigma, 1);
    }

    void EvaluatePhotogate() {
        confidence_.photogate = {};
        const auto& p = param_.photogate;
        for (size_t i = 0; i < gate_new_.size(); ++i) {
            const auto& g = sensors_.photogate.channels[i];
            if (!gate_new_[i] || g.IsTimeout(predict_.timestamp, p.timeout)) continue;
            // 事件只有发生时才有数据，静默不能推断硬件掉线。
            confidence_.photogate.online = true;
            const float age = g.GetAge(predict_.timestamp);
            if (!field_ || age >= p.timeout) continue;
            const auto line = field_->GetPhotogateConstraint(
                predict_, g.data, sensors_.terrain, g.timestamp_us);
            chassis_localization::Segment edge;
            if (!line || !edge.Init(*line)) continue;
            const auto d = AtSample(age);
            const auto& r = p.offsets[i];
            const float c = std::cos(d.yaw), s = std::sin(d.yaw);
            const float rx = c*r.x - s*r.y, ry = s*r.x + c*r.y;
            if (!edge.Contains(d.x + rx, d.y + ry)) continue;
            auto& o = obs_[Gate0 + i];
            o.h(Axis::X) = edge.nx;
            o.h(Axis::Y) = edge.ny;
            o.h(Axis::Yaw) = -edge.nx*ry + edge.ny*rx;
            const float error = edge.nx*(edge.x - d.x - rx) + edge.ny*(edge.y - d.y - ry);
            SetPoseObservation(o, age, error, line->sigma, 1);
        }
    }

    void GateObservations() {
        for (auto& m : obs_) m.Evaluate(predict_.covariance, param_.nis_limit);
    }

    // 只有恢复模块比较不同来源。两路独立、高质量的被拒观测必须持续指向同一修正。
    // 不将缓存的新息作为新测量融合；配对后立即清除，避免一帧证据被反复计数。
    struct Evidence {
        float delta{}, variance{};
        uint64_t time{};
        bool valid{};
    };
    struct Pending {
        Evidence pair[2]{};
        uint64_t last_vote{};
        uint16_t votes{};
    };
    std::array<Pending, 6> pending_{};

    void Record(Axis axis, int side, const Observation& o, float sensitivity = 1.0f) {
        auto& e = pending_[axis].pair[side];
        const auto& q = o.quality;
        if (o.variance <= 0) return;
        if (q.accepted || q.self_confidence < param_.recovery.min_quality) {
            e = {};
            pending_[axis].votes = 0;
            return;
        }
        e = {q.innovation / sensitivity, o.variance / (sensitivity*sensitivity),
             predict_.timestamp, true};
    }

    bool CheckRecovery() {
        Record(Axis::W, 0, obs_[OdomW]);
        Record(Axis::W, 1, obs_[Gyro]);
        Record(Axis::Yaw, 0, obs_[ImuYaw]);
        Record(Axis::Yaw, 1, obs_[LidarYaw]);
        Record(Axis::X, 0, obs_[LidarX]);
        Record(Axis::Y, 0, obs_[LidarY]);
        for (size_t i = Laser; i < Count; ++i) {
            const auto& m = obs_[i];
            // 恢复只使用近似单轴、对航向不敏感的场地观测，斜墙仍可正常融合。
            if (m.variance <= 0 || std::fabs(m.h(Axis::Yaw)) > 0.1f) continue;
            if (std::fabs(m.h(Axis::Y)) < 1e-4f)
                Record(Axis::X, 1, m, m.h(Axis::X));
            else if (std::fabs(m.h(Axis::X)) < 1e-4f)
                Record(Axis::Y, 1, m, m.h(Axis::Y));
        }
        const auto now = predict_.timestamp;
        const auto& cfg = param_.recovery;
        bool retry = false;
        for (const auto axis : {Axis::X, Axis::Y, Axis::Yaw, Axis::W}) {
            auto& p = pending_[axis];
            if ((now - p.last_vote) * 1e-6f > cfg.max_gap) p.votes = 0;
            auto& a = p.pair[0];
            auto& b = p.pair[1];
            if (!a.valid || !b.valid) continue;
            a.valid = b.valid = false;
            const float diff = axis == Axis::Yaw ? chassis_localization::Wrap(a.delta - b.delta)
                                                 : a.delta - b.delta;
            if ((now - std::min(a.time, b.time)) * 1e-6f > cfg.max_gap ||
                std::fabs(diff) > cfg.agreement_sigma * std::sqrt(a.variance + b.variance)) {
                p.votes = 0;
                continue;
            }
            p.last_vote = now;
            if (++p.votes < cfg.confirmations) continue;
            // 只扩大有独立证据的方向的方差。重新门控当前帧，不直接覆盖状态。
            const float e = std::max(std::fabs(a.delta), std::fabs(b.delta));
            predict_.covariance(axis, axis) += e * e;
            p = {};
            retry = true;
        }
        if (retry) ++debug_.recovery_count;
        return retry;
    }

    void Report() {
        auto score = [&](size_t i, PoseConfidence& c) {
            const auto& m = obs_[i];
            c.available |= m.variance > 0;
            return m.quality.accepted ? m.quality.self_confidence * m.quality.innovation_score : 0.0f;
        };
        auto& o = confidence_.odom;
        o.vx = score(OdomX, o);
        o.vy = score(OdomY, o);
        o.w = score(OdomW, o);
        auto& imu = confidence_.imu;
        imu.yaw = score(ImuYaw, imu);
        imu.w = score(Gyro, imu);
        auto& l = confidence_.lidar;
        l.x = score(LidarX, l);
        l.y = score(LidarY, l);
        l.yaw = score(LidarYaw, l);
        for (size_t i = Laser; i < Count; ++i) {
            auto& c = i == Laser ? confidence_.dt35 : confidence_.photogate;
            const float v = score(i, c);
            const auto& h = obs_[i].h;
            const float n = std::sqrt(h(Axis::X)*h(Axis::X) + h(Axis::Y)*h(Axis::Y));
            if (n > 0) {
                c.x = std::max(c.x, v * std::fabs(h(Axis::X)) / n);
                c.y = std::max(c.y, v * std::fabs(h(Axis::Y)) / n);
            }
        }
        for (size_t i = 0; i < 3; ++i) {
            debug_.odom[i] = obs_[OdomX + i].quality;
            debug_.lidar[i] = obs_[LidarX + i].quality;
        }
        for (size_t i = 0; i < 2; ++i) debug_.imu[i] = obs_[ImuYaw + i].quality;
        debug_.dt35 = obs_[Laser].quality;
        for (size_t i = 0; i < 4; ++i) debug_.photogate[i] = obs_[Gate0 + i].quality;
    }

    void Fusion(bool recovering) {
        Report();
        working_ = predict_;
        Vector delta = Vector::Zero();
        bool corrected = false;
        for (const auto& m : obs_) {
            if (!m.quality.accepted) continue;
            if (!filter_.Correct(m, delta, working_.covariance)) {
                Fail();
                return;
            }
            corrected = true;
        }
        auto& d = working_.data;
        d.x += delta(Axis::X);
        d.y += delta(Axis::Y);
        d.yaw = chassis_localization::Wrap(d.yaw + delta(Axis::Yaw));
        d.vx += delta(Axis::Vx);
        d.vy += delta(Axis::Vy);
        d.w += delta(Axis::W);
        if (!Filter::Valid(working_)) {
            Fail();
            return;
        }
        Commit(corrected, recovering);
    }

    void Fail() {
        debug_.numerical_fault = true;
        mode_ = LocalizationMode::Lost;
        ready_ = false;  // 保留最后一个正常状态，等待 Reset
    }

    void Commit(bool corrected, bool recovering) {
        state_ = working_;
        const auto now = state_.timestamp;
        if (corrected) last_good_us_ = now;
        const bool odom_ok = recent_.odom.Check(debug_.odom[0].accepted, now, param_.odom.timeout);
        const bool imu_ok = recent_.imu.Check(debug_.imu[0].accepted, now, param_.imu.timeout);
        const bool lidar_ok = recent_.lidar.Check(
            debug_.lidar[0].accepted && debug_.lidar[1].accepted, now, param_.lidar.timeout);
        const bool suspect = std::any_of(pending_.begin(), pending_.end(),
            [](const Pending& p) { return p.votes > 0; });
        if (recovering) mode_ = LocalizationMode::Relocalizing;
        else if (suspect) mode_ = LocalizationMode::PredictionSuspect;
        else if ((state_.timestamp - last_good_us_) * 1e-6f > param_.recovery.lost_after)
            mode_ = LocalizationMode::Lost;
        else if (odom_ok && imu_ok && lidar_ok)
            mode_ = LocalizationMode::Normal;
        else mode_ = LocalizationMode::Degraded;
    }
};
