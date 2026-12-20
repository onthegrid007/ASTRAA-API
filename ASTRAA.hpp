// BSD 3-Clause License, see LICENSE
// Copyright (c) 2026, Peter Ferranti
// All rights reserved
// ASTRAA Network Table API
#ifndef ASTRAA_API_HPP_
#define ASTRAA_API_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#if __has_include(<wpi/nt/NetworkTableInstance.hpp>) && __has_include(<wpi/math/geometry/Pose3d.hpp>) && !defined(ASTRAA_USE_2026_SDK)
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableEntry.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/math/geometry/Translation3d.hpp>
#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/Quaternion.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
namespace ASTRAA {
    namespace nt = ::wpi::nt;
    namespace frc = ::wpi::math;
    namespace units = ::wpi::units;
}
#else
#include <networktables/NetworkTableInstance.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableEntry.h>
#include <networktables/DoubleArrayTopic.h>
#include <ntcore_cpp.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Transform3d.h>
#include <frc/geometry/Translation3d.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Quaternion.h>
#include <units/angle.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>
#endif

namespace ASTRAA {
    // First value in each snapshot, only the major changes the layout
    struct Protocol {
        static inline constexpr int Major{1};
        static inline constexpr int Minor{0};
        static inline constexpr int Patch{0};
        static inline constexpr const char* Version{"1.0.0"};
        // Number of doubles in each atomic NT packet, including the schema version.
        static inline constexpr int PoseSnapshotLength{26};
        static inline constexpr int VisionMeasurementLength{20};
        static inline constexpr int CameraPoseSnapshotLength{14};
        static inline constexpr int TagSnapshotLength{22};
    };

    struct Velocity3d {
        units::meters_per_second_t x{}, y{}, z{};
    };

    enum class PoseSource { None, Vision, VisionIMU, IMU, Prediction, Calibrating };
    enum class CalibrationMode { Automatic, Reference, KnownPose };
    enum class SaveAction { Revert = -1, Save = 1 };
    enum class CrosshairAction { Delete = -1, Hide = 1, Show = 2 };

    // Field origin from the selected tag map
    // X forward, Y left and Z up
    struct RobotPose {
        frc::Pose3d pose{};
        double sequence{};
        bool hasEstimate{}, reliable{};
        PoseSource source{PoseSource::None};
        double timestampMS{-1}, lastVisionTimestampMS{-1};
        double poseAgeMS{-1}, visionAgeMS{-1}, transportAgeMS{};
        Velocity3d velocity{};
        double uncertaintyM{}, uncertaintyDeg{};
        std::size_t cameraCount{}, tagCount{};
    };

    // Camera result before prediction or IMU updates
    struct VisionMeasurement {
        frc::Pose3d pose{};
        std::uint32_t sessionHigh{}, sessionLow{};
        std::uint64_t sequence{};
        double timestampMS{}, ageMS{}, transportAgeMS{};
        double uncertaintyM{}, uncertaintyDeg{};
        std::size_t cameraCount{}, tagCount{};

        // Same clock as the drivetrain estimator
        units::second_t captureTimestamp(units::second_t now) const {
            return now - units::second_t{ageMS / 1000.0};
        }
    };

    // One per estimator, not one per loop
    struct VisionMeasurementTracker {
        std::uint32_t sessionHigh{}, sessionLow{};
        std::uint64_t sequence{};
    };

    struct CameraFieldPose {
        frc::Pose3d pose{};
        double timestampMS{}, ageMS{};
        std::size_t tagCount{};
    };

    struct CameraInfo {
        std::string name, type, pipelineName, optimizationName, streamURL;
        frc::Transform3d robotToCamera{};
        double captureFPS{}, fps{}, limitFPS{};
        std::size_t visibleTags{}, totalVisibleTags{};
        bool connected{}, streaming{}, calibrating{}, enableTagDetection{}, useInGlobalPoseEstimate{}, imuEnabled{};
    };

    struct Tag {
        std::string family;
        int id{};
        double timestampMS{}, transportAgeMS{}, accuracy{};
        int hamming{};
        bool poseValid{};
        double poseError{};
        // Backend display values only, not a field pose
        std::array<double, 3> relativePosition{}, approxOrientation{};
        std::array<double, 2> center{};
        std::array<double, 8> perimeter{};
    };

    struct CalibrationStatus {
        bool active{};
        std::string status, commandStatus, error;
        double requiredSamples{};
    };

    struct OptimizationValues {
        double contrast{}, brightness{}, sharpnessBlur{}, sharpness{};
    };

    class Client {
        public:
        // Use ServerUUID from astraa.config, not the team number
        explicit Client(std::uint64_t serverUUID,
                        nt::NetworkTableInstance instance = nt::NetworkTableInstance::GetDefault()) :
            m_instance(instance),
            m_globals(instance.GetTable("ASTRAA-GLOBALS-TABLE#" + std::to_string(serverUUID))),
            m_cameras(instance.GetTable("ASTRAA-CAMERA-TABLE#" + std::to_string(serverUUID))),
            m_pipelines(instance.GetTable("ASTRAA-PIPELINE-TABLE#" + std::to_string(serverUUID))),
            m_pose(instance.GetTable("ASTRAA-POSE-TABLE#" + std::to_string(serverUUID))),
            m_tags(instance.GetTable("ASTRAA-TAG-TABLE#" + std::to_string(serverUUID))),
            m_robotPacket(m_pose->GetDoubleArrayTopic("poseSnapshot").GetEntry(std::span<double>{})),
            m_visionPacket(m_pose->GetDoubleArrayTopic("visionMeasurement").GetEntry(std::span<double>{})) {}

        bool connected() const { return m_instance.IsConnected(); }

        // Connected to NT doesn't mean this particular server is alive
        std::string serverVersion() const {
            return m_globals->GetString("apiVersionString", "");
        }

        bool ready(double maxAgeMS = 500) const {
            if (!connected() || m_globals->GetNumber("apiVersion", 0) != Protocol::Major) return false;
            const auto heartbeat{m_globals->GetEntry("serverHeartbeatMS")};
            return fresh(heartbeat.GetLastChange(), maxAgeMS).has_value();
        }

        std::vector<std::string> cameraNames() const { return names("cameraNames"); }
        std::vector<std::string> pipelineNames() const { return names("pipelineNames"); }
        std::vector<std::string> loadedPipelineNames() const { return names("loadedPipelineNames"); }
        std::vector<std::string> optimizationNames() const { return names("optimizationNames"); }
        std::vector<std::string> visibleTags() const { return names("visibleTagKeys"); }

        // Live estimate including IMU updates, not odometry input
        std::optional<RobotPose> getRobotPose(double maxAgeMS = 500) const {
            if (!ready(maxAgeMS)) return {};
            double age{};
            const auto v{snapshot(m_robotPacket, Protocol::PoseSnapshotLength, maxAgeMS, age)};
            if (v.empty() || (v[2] != 0 && v[2] != 1) || (v[3] != 0 && v[3] != 1) ||
                !count(v[4]) || v[4] > 5 || !count(v[24]) || !count(v[25])) return {};
            RobotPose result{};
            result.sequence = v[1];
            result.hasEstimate = v[2] != 0;
            result.reliable = result.hasEstimate && v[3] != 0;
            result.source = static_cast<PoseSource>(static_cast<int>(v[4]));
            result.timestampMS = v[5];
            result.lastVisionTimestampMS = v[6];
            result.poseAgeMS = result.hasEstimate ? v[7] + age : -1;
            result.visionAgeMS = result.hasEstimate ? v[8] + age : -1;
            result.transportAgeMS = age;
            if (!readPose(v, 9, result.pose)) return {};
            result.velocity = {units::meters_per_second_t{v[19]}, units::meters_per_second_t{v[20]},
                units::meters_per_second_t{v[21]}};
            result.uncertaintyM = v[22];
            result.uncertaintyDeg = v[23];
            result.cameraCount = static_cast<std::size_t>(v[24]);
            result.tagCount = static_cast<std::size_t>(v[25]);
            return result;
        }

        // Top down field pose for dashboards
        std::optional<frc::Pose2d> getRobotPose2d(double maxAgeMS = 250) const {
            const auto result{getRobotPose(maxAgeMS)};
            if (!result || !result->reliable || result->poseAgeMS < 0 || result->poseAgeMS > maxAgeMS) return {};
            return result->pose.ToPose2d();
        }

        // Latest accepted frame, possibly the same one as last loop
        std::optional<VisionMeasurement> getVisionMeasurement(double maxAgeMS = 250) const {
            if (!ready()) return {};
            double age{};
            const auto v{snapshot(m_visionPacket, Protocol::VisionMeasurementLength, maxAgeMS, age)};
            if (v.empty() ||
                v[1] < 0 || v[1] > 4294967295.0 || std::floor(v[1]) != v[1] ||
                v[2] < 0 || v[2] > 4294967295.0 || std::floor(v[2]) != v[2] ||
                v[3] < 1 || v[3] > 9007199254740991.0 || std::floor(v[3]) != v[3] ||
                v[4] < 0 || v[5] < 0 || v[5] + age > maxAgeMS ||
                v[16] < 0 || v[17] < 0 || !count(v[18]) || !count(v[19]) ||
                v[18] == 0 || v[19] == 0) return {};
            VisionMeasurement result{};
            result.sessionHigh = static_cast<std::uint32_t>(v[1]);
            result.sessionLow = static_cast<std::uint32_t>(v[2]);
            result.sequence = static_cast<std::uint64_t>(v[3]);
            result.timestampMS = v[4];
            result.ageMS = v[5] + age;
            result.transportAgeMS = age;
            if (!readPose(v, 6, result.pose)) return {};
            result.uncertaintyM = v[16];
            result.uncertaintyDeg = v[17];
            result.cameraCount = static_cast<std::size_t>(v[18]);
            result.tagCount = static_cast<std::size_t>(v[19]);
            return result;
        }

        // Skip duplicates and allow a fresh sequence after a restart
        std::optional<VisionMeasurement> getNewVisionMeasurement(VisionMeasurementTracker& cursor, double maxAgeMS = 250) const {
            const auto result{getVisionMeasurement(maxAgeMS)};
            if (!result || (result->sessionHigh == cursor.sessionHigh && result->sessionLow == cursor.sessionLow &&
                result->sequence <= cursor.sequence)) return {};
            cursor = {result->sessionHigh, result->sessionLow, result->sequence};
            return result;
        }

        std::vector<std::string> contributingCameras() const {
            return ready() ? m_pose->GetStringArray("contributingCameras", std::vector<std::string>{}) : std::vector<std::string>{};
        }
        std::vector<std::string> contributingTags() const {
            return ready() ? m_pose->GetStringArray("contributingTags", std::vector<std::string>{}) : std::vector<std::string>{};
        }
        std::string imuCamera() const { return ready() ? m_pose->GetString("imuCamera", "") : ""; }

        // Camera relative to the robot
        std::optional<CameraInfo> getCamera(const std::string& name) const {
            if (!contains(cameraNames(), name)) return {};
            auto t{m_cameras->GetSubTable(name)};
            if (!t->GetBoolean("connected", false)) return {};
            const auto p{t->GetNumberArray("position", std::vector<double>{})};
            const auto r{t->GetNumberArray("rotation", std::vector<double>{})};
            if (p.size() != 3 || r.size() != 3 || !finite(p) || !finite(r)) return {};
            CameraInfo result{};
            result.name = name;
            result.robotToCamera = frc::Transform3d{
                frc::Translation3d{units::meter_t{p[0]}, units::meter_t{p[1]}, units::meter_t{p[2]}},
                frc::Rotation3d{units::degree_t{r[0]}, units::degree_t{r[1]}, units::degree_t{r[2]}}};
            result.type = t->GetString("type", "");
            result.pipelineName = t->GetString("pipelineName", "");
            result.optimizationName = t->GetString("optimizationName", "");
            result.streamURL = t->GetString("streamURL", "");
            result.connected = true;
            result.streaming = t->GetBoolean("streaming", false);
            result.calibrating = t->GetBoolean("calibrating", false);
            result.enableTagDetection = t->GetBoolean("enableTagDetection", false);
            result.useInGlobalPoseEstimate = t->GetBoolean("useInGlobalPoseEstimate", false);
            result.imuEnabled = t->GetBoolean("imuEnabled", false);
            result.captureFPS = t->GetNumber("captureFPS", 0);
            result.fps = t->GetNumber("fps", 0);
            result.limitFPS = t->GetNumber("limitFPS", 0);
            const double visible{t->GetNumber("visibleTags", 0)}, total{t->GetNumber("totalVisibleTags", 0)};
            if (count(visible)) result.visibleTags = static_cast<std::size_t>(visible);
            if (count(total)) result.totalVisibleTags = static_cast<std::size_t>(total);
            return result;
        }

        // Camera relative to the field
        std::optional<CameraFieldPose> getCameraFieldPose(const std::string& name, double maxAgeMS = 250) const {
            if (!contains(cameraNames(), name)) return {};
            double age{};
            const auto v{snapshot(m_cameras->GetSubTable(name), "fieldPoseSnapshot", Protocol::CameraPoseSnapshotLength, maxAgeMS, age)};
            if (v.empty() || !count(v[13]) || v[2] < 0 || v[2] + age > maxAgeMS) return {};
            CameraFieldPose result{};
            result.timestampMS = v[1];
            result.ageMS = v[2] + age;
            if (!readPose(v, 3, result.pose)) return {};
            result.tagCount = static_cast<std::size_t>(v[13]);
            return result;
        }

        // Same ID can show up in multiple families
        std::optional<Tag> getTag(const std::string& family, int id, double maxAgeMS = 1000) const {
            if (!contains(visibleTags(), family + ":" + std::to_string(id))) return {};
            auto t{m_tags->GetSubTable(family)->GetSubTable(std::to_string(id))};
            if (!t->GetBoolean("visible", false)) return {};
            double age{};
            const auto v{snapshot(t, "tagSnapshot", Protocol::TagSnapshotLength, maxAgeMS, age)};
            if (v.empty() || !count(v[3]) || v[3] > std::numeric_limits<int>::max()) return {};
            Tag result{};
            result.family = family;
            result.id = id;
            result.timestampMS = v[1];
            result.transportAgeMS = age;
            result.accuracy = v[2];
            result.hamming = static_cast<int>(v[3]);
            result.poseValid = v[4] != 0;
            result.poseError = v[5];
            result.relativePosition = {v[6], v[7], v[8]};
            result.approxOrientation = {v[9], v[10], v[11]};
            result.center = {v[12], v[13]};
            std::copy_n(v.begin() + 14, 8, result.perimeter.begin());
            return result;
        }

        std::optional<CalibrationStatus> getCalibrationStatus() const {
            if (!ready()) return {};
            return CalibrationStatus{m_pose->GetBoolean("calibrating", false), m_pose->GetString("calibrationStatus", ""),
                m_pose->GetString("calibrationCommandStatus", ""), m_pose->GetString("calibrationError", ""),
                m_pose->GetNumber("calibrationRequiredSamples", 0)};
        }

        double calibrationSamples(const std::string& camera) const {
            return ready() ? m_pose->GetSubTable("calibrationSamples")->GetNumber(camera, 0) : 0;
        }

        // Local NT write accepted, not a server acknowledgement
        bool setCameraPipeline(const std::string& camera, const std::string& pipeline) const {
            return contains(cameraNames(), camera) && contains(pipelineNames(), pipeline) &&
                m_cameras->GetSubTable(camera)->PutString("setPipelineName", pipeline);
        }
        bool setCameraOptimization(const std::string& camera, const std::string& name) const {
            return contains(cameraNames(), camera) && contains(optimizationNames(), name) &&
                m_cameras->GetSubTable(camera)->PutString("setOptimizationName", name);
        }
        bool setCameraPose(const std::string& camera, const frc::Transform3d& robotToCamera) const {
            const auto values{encode(robotToCamera.Translation(), robotToCamera.Rotation())};
            return contains(cameraNames(), camera) && finite(values) && values[2] >= 0 &&
                m_cameras->GetSubTable(camera)->PutNumberArray("setPose", values);
        }
        // Processing only, zero for unlimited
        bool setLimitFPS(const std::string& camera, double fps) const {
            return contains(cameraNames(), camera) && std::isfinite(fps) && fps >= 0 && fps <= 1000 &&
                m_cameras->GetSubTable(camera)->PutNumber("limitFPS", fps);
        }
        bool enableTagDetection(const std::string& camera, bool enable) const {
            return contains(cameraNames(), camera) && m_cameras->GetSubTable(camera)->PutBoolean("enableTagDetection", enable);
        }
        bool useInGlobalPoseEstimate(const std::string& camera, bool enable) const {
            return contains(cameraNames(), camera) && m_cameras->GetSubTable(camera)->PutBoolean("useInGlobalPoseEstimate", enable);
        }
        bool enableIMU(const std::string& camera, bool enable) const {
            const auto info{getCamera(camera)};
            return info && info->type == "DAICAM" && m_cameras->GetSubTable(camera)->PutBoolean("enableIMU", enable);
        }
        bool calibrateIntrinsics(const std::string& camera) const {
            const auto info{getCamera(camera)};
            return info && info->type == "USBCAM" && m_cameras->GetSubTable(camera)->PutBoolean("calibrate", true);
        }
        bool clampToGround(bool enable) const { return ready() && m_pose->PutBoolean("clampToGround", enable); }

        // Blank camera for all cameras, reference or known pose for one
        bool startCalibration(CalibrationMode mode = CalibrationMode::Automatic,
                              const std::string& camera = "", const std::string& reference = "",
                              const std::optional<frc::Pose3d>& knownRobotPose = {}) const {
            if (!ready() || (!camera.empty() && !contains(cameraNames(), camera)) ||
                (!reference.empty() && !contains(cameraNames(), reference)) ||
                (!camera.empty() && mode == CalibrationMode::Automatic) ||
                (mode == CalibrationMode::KnownPose && (!knownRobotPose || !finite(encode(knownRobotPose->Translation(), knownRobotPose->Rotation()))))) return false;
            if (!m_pose->GetString("calibrationCommand", "").empty()) return false;
            const char* modeName{mode == CalibrationMode::Automatic ? "automatic" :
                mode == CalibrationMode::Reference ? "reference" : "knownPose"};
            if (!m_pose->PutString("calibrationMode", modeName) ||
                !m_pose->PutString("calibrationCamera", camera) ||
                !m_pose->PutString("referenceCamera", reference)) return false;
            std::vector<double> known;
            if (mode == CalibrationMode::KnownPose) {
                const auto v{encode(knownRobotPose->Translation(), knownRobotPose->Rotation())};
                known.assign(v.begin(), v.end());
            }
            return m_pose->PutNumberArray("knownRobotPose", known) &&
                m_pose->PutString("calibrationCommand", camera.empty() ? "startAll" : "startCamera");
        }
        bool cancelCalibration() const { return calibrationCommand("cancel"); }
        bool revertCalibration() const { return calibrationCommand("revert"); }

        // Replace the active detector families together
        bool setFamilies(const std::string& pipeline, const std::vector<std::string>& families) const {
            if (!contains(loadedPipelineNames(), pipeline) || families.empty()) return false;
            auto t{m_pipelines->GetSubTable(pipeline)};
            const auto supported{t->GetStringArray("supportedFamilies", std::vector<std::string>{})};
            for (const auto& f : families) if (!contains(supported, f)) return false;
            return t->PutStringArray("families", families);
        }
        bool setTargetTag(const std::string& pipeline, const std::string& family, int id) const {
            if (!contains(loadedPipelineNames(), pipeline) || id < -1 || id > 65535) return false;
            auto t{m_pipelines->GetSubTable(pipeline)};
            return contains(t->GetStringArray("families", std::vector<std::string>{}), family) &&
                t->PutString("targetTagFamily", family) && t->PutNumber("targetTag", id);
        }
        bool setTargetTagFlashIntervalMS(const std::string& pipeline, std::uint32_t ms) const {
            return contains(loadedPipelineNames(), pipeline) &&
                m_pipelines->GetSubTable(pipeline)->PutNumber("targetTagFlashIntervalMS", ms);
        }
        bool saveOrRevertPipeline(const std::string& pipeline, SaveAction action) const {
            return contains(loadedPipelineNames(), pipeline) &&
                m_pipelines->GetSubTable(pipeline)->PutNumber("saveRevert", static_cast<int>(action));
        }
        bool crosshair(const std::string& pipeline, const std::string& name, CrosshairAction action) const {
            return contains(loadedPipelineNames(), pipeline) &&
                m_pipelines->GetSubTable(pipeline)->GetSubTable("crosshairCommands")->PutNumber(name, static_cast<int>(action));
        }

        bool autoOptimize(const std::string& name, bool enable) const {
            return contains(optimizationNames(), name) && optimization(name)->PutString("autoCommand", enable ? "on" : "off");
        }
        bool persistAutoOptimize(const std::string& name, bool enable) const {
            return contains(optimizationNames(), name) && optimization(name)->PutString("persistCommand", enable ? "on" : "off");
        }
        // Write all four values before triggering the update
        bool setOptimizationValues(const std::string& name, const OptimizationValues& values) const {
            if (!contains(optimizationNames(), name) || !finite(std::array<double, 4>{values.contrast, values.brightness,
                values.sharpnessBlur, values.sharpness})) return false;
            auto t{optimization(name)};
            if (t->GetBoolean("manualControlsLocked", true) || t->GetBoolean("applyManual", false)) return false;
            return t->PutNumber("setContrast", values.contrast) && t->PutNumber("setBrightness", values.brightness) &&
                t->PutNumber("setSharpnessBlur", values.sharpnessBlur) && t->PutNumber("setSharpness", values.sharpness) &&
                t->PutBoolean("applyManual", true);
        }

        // Pixel offsets in displayed image coordinates. No ID selects the nearest center.
        struct Aim {double dx{},dy{};int id{};std::string family;};
        std::optional<Aim> getCrosshairOffset(const std::string& camera,const std::string& pipeline,
            const std::string& crosshair,const std::string& family="",std::optional<int> id={},double maxAgeMS=250) const {
            if(!ready() || (id && family.empty()))return {};
            auto table=m_cameras->GetSubTable(camera);
            if(!table->GetBoolean("enableTagDetection",false) || table->GetString("pipelineName","")!=pipeline)return {};
            auto entry=table->GetEntry("aimSnapshot");
            auto stamp=entry.GetLastChange();
            auto v=table->GetNumberArray("aimSnapshot",std::vector<double>{});
            if(entry.GetLastChange()!=stamp || !fresh(stamp,maxAgeMS) || v.size()<8 || v[0]!=1 ||
               !finite(v) || v[v.size()-2]!=-1)return {};
            std::size_t i=3;
            auto name=[&](std::string& s){
                if(i>=v.size()||!count(v[i]))return false;
                auto n=static_cast<std::size_t>(v[i++]);
                if(n>v.size()-i)return false;
                while(n--){if(!count(v[i])||v[i]>255)return false;s+=static_cast<char>(static_cast<unsigned char>(v[i++]));}
                return true;
            };
            std::string active;
            if(!name(active)||active!=pipeline||i>=v.size()||!count(v[i]))return {};
            const auto n=static_cast<std::size_t>(v[i++]),first=i;
            if(n>(v.size()-i)/4)return {};
            i+=4*n;
            constexpr const char* families[]={"TAG36H11","TAG16H5","TAG25H9","TAG36H10","TAGCIRCLE21H7",
                "TAGCIRCLE49H12","TAGCUSTOM48H12","TAGSTANDARD41H12","TAGSTANDARD52H13"};
            while(i<v.size()-2){
                std::string key;
                if(!name(key)||i+4>v.size())return {};
                const double x=v[i++],y=v[i++];
                if(key!=crosshair)continue;
                std::optional<Aim> best;
                for(auto j=first;j<first+4*n;j+=4){
                    if(!count(v[j]) || v[j]>=9 || !count(v[j+1]))return {};
                    auto f=families[static_cast<int>(v[j])];
                    if((!family.empty() && f!=family)||(id && *id!=v[j+1]))continue;
                    Aim a{v[j+2]-x,v[j+3]-y,static_cast<int>(v[j+1]),f};
                    if(!best || std::hypot(a.dx,a.dy)<std::hypot(best->dx,best->dy))best=a;
                }
                return best;
            }
            return {};
        }
        bool sendHeading(double fieldDegrees) const {
            return connected() && std::isfinite(fieldDegrees) && m_pose->PutNumber("headingDegrees",fieldDegrees);
        }

        std::string meshStatus() const {return ready()?m_pose->GetString("meshStatus","disabled"):"offline";}
        std::string coordinator() const {return ready()?m_pose->GetString("meshCoordinator",""):"";}

        // Use field axes, metres and metres per second. No vision-corrected wheel inputs.
        bool sendRobotMotion(const frc::Rotation3d& orientation,const Velocity3d& velocity,
                             const frc::Translation3d& wheelPosition) const {
            const auto q=orientation.GetQuaternion();
            const std::array<double,11> values{1.0,q.W(),q.X(),q.Y(),q.Z(),velocity.x.value(),
                velocity.y.value(),velocity.z.value(),wheelPosition.X().value(),
                wheelPosition.Y().value(),wheelPosition.Z().value()};
            return connected() && finite(values) && m_pose->PutNumberArray("robotMotion",values);
        }

        // Direct table access for anything not wrapped above
        auto globalsTable() const { return m_globals; }
        auto cameraTable(const std::string& name) const { return m_cameras->GetSubTable(name); }
        auto pipelineTable(const std::string& name) const { return m_pipelines->GetSubTable(name); }
        auto poseTable() const { return m_pose; }
        auto optimizationTable(const std::string& name) const { return optimization(name); }

        private:
        using Table = std::shared_ptr<nt::NetworkTable>;
        nt::NetworkTableInstance m_instance;
        Table m_globals, m_cameras, m_pipelines, m_pose, m_tags;

        // Keep both subscriptions open between loops
        nt::DoubleArrayEntry m_robotPacket, m_visionPacket;

        // Payload and local timestamp from the same update
        static std::vector<double> snapshot(const nt::DoubleArrayEntry& entry, std::size_t size,
                                            double maxAgeMS, double& age) {
            auto packet{entry.GetAtomic()};
            const auto elapsed{fresh(packet.time, maxAgeMS)};
            if (!elapsed || packet.value.size() != size || packet.value[0] != Protocol::Major ||
                !finite(packet.value)) return {};
            age = *elapsed;
            return std::move(packet.value);
        }

        // NT sends XYZ, roll pitch yaw then WXYZ
        // Use the quaternion directly, no round trip through Euler angles
        static bool readPose(const std::vector<double>& v, std::size_t i, frc::Pose3d& pose) {
            const frc::Quaternion q{v[i+6], v[i+7], v[i+8], v[i+9]};
            const double norm{q.Norm()};
            if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.02) return false;
            pose = frc::Pose3d{
                frc::Translation3d{units::meter_t{v[i]}, units::meter_t{v[i+1]}, units::meter_t{v[i+2]}},
                frc::Rotation3d{q}};
            return true;
        }

        // Camera config uses meters and degrees
        static std::array<double, 6> encode(const frc::Translation3d& p, const frc::Rotation3d& r) {
            return {p.X().value(), p.Y().value(), p.Z().value(), units::degree_t{r.X()}.value(),
                units::degree_t{r.Y()}.value(), units::degree_t{r.Z()}.value()};
        }

        template<typename T> static bool finite(const T& values) {
            return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
        }
        static bool count(double v) { return std::isfinite(v) && v >= 0 && v <= 1000000 && std::floor(v) == v; }
        static bool contains(const std::vector<std::string>& values, const std::string& value) {
            return std::find(values.begin(), values.end(), value) != values.end();
        }
        static std::optional<double> fresh(std::int64_t stamp, double maxAgeMS) {
            if (stamp <= 0 || !std::isfinite(maxAgeMS) || maxAgeMS < 0) return {};
            // NT timestamps in local microseconds, not server uptime
            const double age{static_cast<double>(nt::Now() - stamp) / 1000.0};
            if (age < -50 || age > maxAgeMS) return {};
            return std::max(0.0, age);
        }
        // Skip the packet if NT updated it during the read
        static std::vector<double> snapshot(const Table& table, const char* key, std::size_t size,
                                            double maxAgeMS, double& age) {
            const auto entry{table->GetEntry(key)};
            const auto stamp{entry.GetLastChange()};
            auto values{table->GetNumberArray(key, std::vector<double>{})};
            if (entry.GetLastChange() != stamp || values.size() != size ||
                values[0] != Protocol::Major || !finite(values)) return {};
            const auto elapsed{fresh(stamp, maxAgeMS)};
            if (!elapsed) return {};
            age = *elapsed;
            return values;
        }
        std::vector<std::string> names(const char* key) const {
            return ready() ? m_globals->GetStringArray(key, std::vector<std::string>{}) : std::vector<std::string>{};
        }
        Table optimization(const std::string& name) const { return m_globals->GetSubTable("Optimizations")->GetSubTable(name); }
        bool calibrationCommand(const char* command) const {
            return ready() && m_pose->GetString("calibrationCommand", "").empty() &&
                m_pose->PutString("calibrationCommand", command);
        }
    };
}
#endif
