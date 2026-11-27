// Copyright (c) 2024 Maslow CNC. All rights reserved.
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file with
// following exception: it may not be used for any reason by MakerMade or anyone with a business or personal connection to MakerMade

#pragma once

#include <algorithm>
#include <cmath>

/**
 * Coordinate the four READY_TO_CUT belt servos as one Cartesian actuator.
 *
 * Four measured belt lengths over-constrain the three Cartesian degrees of
 * freedom. Driving every raw belt error independently therefore turns small
 * frame, belt-stretch, and calibration residuals into a four-motor tug of war.
 * This helper projects the four raw errors onto the locally reachable XYZ
 * subspace and applies one common output scale so no motor clips independently.
 */
class ReadyMotionCoordinator {
public:
    static constexpr int BeltCount = 4;
    static constexpr int CartesianDimensions = 3;

    struct Result {
        bool   valid = false;
        int    rank = 0;
        double rawError[BeltCount] = {};
        double projectedError[BeltCount] = {};
        double residual[BeltCount] = {};
        double duty[BeltCount] = {};
        double rawRms = 0.0;
        double projectedRms = 0.0;
        double residualRms = 0.0;
        double retainedRatio = 1.0;
        double commonScale = 1.0;
    };

    static Result compute(const double actual[BeltCount], const double target[BeltCount],
                          const double jacobian[BeltCount][CartesianDimensions],
                          double kp = 300.0, double maxPwm = 1023.0,
                          double deadbandMm = 0.02) {
        Result result;
        if (!(std::isfinite(kp) && kp > 0.0 && std::isfinite(maxPwm) && maxPwm > 0.0)) return result;

        for (int belt = 0; belt < BeltCount; ++belt) {
            if (!(std::isfinite(actual[belt]) && std::isfinite(target[belt]))) return result;
            result.rawError[belt] = target[belt] - actual[belt];
        }

        // Modified Gram-Schmidt gives an orthonormal basis for the columns of
        // the local belt-length Jacobian. It remains well behaved when fixed-Z
        // kinematics reduce the reachable subspace from three dimensions to two.
        double basis[CartesianDimensions][BeltCount] = {};
        for (int dimension = 0; dimension < CartesianDimensions; ++dimension) {
            double candidate[BeltCount] = {};
            for (int belt = 0; belt < BeltCount; ++belt) {
                if (!std::isfinite(jacobian[belt][dimension])) return result;
                candidate[belt] = jacobian[belt][dimension];
            }

            for (int existing = 0; existing < result.rank; ++existing) {
                double component = 0.0;
                for (int belt = 0; belt < BeltCount; ++belt) component += candidate[belt] * basis[existing][belt];
                for (int belt = 0; belt < BeltCount; ++belt) candidate[belt] -= component * basis[existing][belt];
            }

            double normSquared = 0.0;
            for (double value : candidate) normSquared += value * value;
            if (normSquared <= 1e-12) continue;

            const double inverseNorm = 1.0 / std::sqrt(normSquared);
            for (int belt = 0; belt < BeltCount; ++belt) basis[result.rank][belt] = candidate[belt] * inverseNorm;
            ++result.rank;
        }
        if (result.rank < 2) return result;

        for (int vector = 0; vector < result.rank; ++vector) {
            double component = 0.0;
            for (int belt = 0; belt < BeltCount; ++belt) component += result.rawError[belt] * basis[vector][belt];
            for (int belt = 0; belt < BeltCount; ++belt) result.projectedError[belt] += component * basis[vector][belt];
        }

        double rawSquared = 0.0;
        double projectedSquared = 0.0;
        double residualSquared = 0.0;
        double largestUnscaledDuty = 0.0;
        for (int belt = 0; belt < BeltCount; ++belt) {
            result.residual[belt] = result.rawError[belt] - result.projectedError[belt];
            rawSquared += result.rawError[belt] * result.rawError[belt];
            projectedSquared += result.projectedError[belt] * result.projectedError[belt];
            residualSquared += result.residual[belt] * result.residual[belt];
            if (std::fabs(result.projectedError[belt]) <= deadbandMm) result.projectedError[belt] = 0.0;
            largestUnscaledDuty = std::max(largestUnscaledDuty, std::fabs(kp * result.projectedError[belt]));
        }

        result.rawRms = std::sqrt(rawSquared / BeltCount);
        result.projectedRms = std::sqrt(projectedSquared / BeltCount);
        result.residualRms = std::sqrt(residualSquared / BeltCount);
        if (rawSquared > 1e-12) result.retainedRatio = std::sqrt(projectedSquared / rawSquared);

        // Diagnostic only: report how much a global limit would have scaled the
        // outputs. This value is logged but no longer applied to the duty cycle.
        if (largestUnscaledDuty > maxPwm) result.commonScale = maxPwm / largestUnscaledDuty;

        // Per-belt clamping replaces the old global commonScale. A single diverging
        // belt (e.g. a TR/BL anchor residual that a fixed-Z planner can never reach)
        // used to scale ALL four motors down to ~5% via one shared factor, stalling
        // the whole machine. Clamping each belt independently keeps healthy axes at
        // full authority while the diverging belt simply saturates on its own.
        for (int belt = 0; belt < BeltCount; ++belt) {
            const double unscaledDuty = kp * result.projectedError[belt];
            result.duty[belt] = std::clamp(unscaledDuty, -maxPwm, maxPwm);
        }
        result.valid = true;
        return result;
    }
};
