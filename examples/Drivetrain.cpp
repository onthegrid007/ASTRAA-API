// BSD 3-Clause License, see LICENSE
// Copyright (c) 2026, Peter Ferranti
// All rights reserved

// Official 2026 SDK. Update the pose estimator once in your existing drivetrain loop.
#include <cstdint>

#include <frc/Timer.h>
#include <frc/estimator/SwerveDrivePoseEstimator.h>
#include <frc/kinematics/SwerveModulePosition.h>
#include <wpi/array.h>
#include "ASTRAA.hpp"

namespace Example {
    class Drivetrain {
        using Modules=wpi::array<frc::SwerveModulePosition,4>;
        public:
        Drivetrain(frc::SwerveDrivePoseEstimator<4>& estimator, std::uint64_t uuid) :
            m_estimator(estimator),m_vision(uuid) {}

        bool publishHeading{false};
        void Periodic(const frc::Rotation2d& yaw, const Modules& positions) {
            m_estimator.Update(yaw,positions);
            if(publishHeading)m_vision.sendHeading(m_estimator.GetEstimatedPosition().Rotation().Degrees().value());
            // One combined vision observation, no IMU predictions
            const auto measurement{m_vision.getNewVisionMeasurement(m_tracker, 250.0)};
            if (!measurement) return;

            // Example gates, tune these for your robot
            if (measurement->uncertaintyM > 0.5 || measurement->uncertaintyDeg > 20.0) return;

            const auto captured{measurement->captureTimestamp(frc::Timer::GetFPGATimestamp())};
            if (captured < units::second_t{0}) return;

            // Use the estimator's configured vision noise
            m_estimator.AddVisionMeasurement(measurement->pose.ToPose2d(), captured);
        }

        private:
        frc::SwerveDrivePoseEstimator<4>& m_estimator;
        ASTRAA::Client m_vision;
        ASTRAA::VisionMeasurementTracker m_tracker{};
    };
}
