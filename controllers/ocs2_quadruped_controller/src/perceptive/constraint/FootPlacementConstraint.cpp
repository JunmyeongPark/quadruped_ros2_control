//
// Created by biao on 3/21/25.
//

#include "ocs2_quadruped_controller/perceptive/constraint/FootPlacementConstraint.h"
#include "ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedPrecomputation.h"
#include "ocs2_quadruped_controller/perceptive/interface/PerceptiveLeggedReferenceManager.h"

namespace ocs2::legged_robot
{
    FootPlacementConstraint::FootPlacementConstraint(const SwitchedModelReferenceManager& referenceManager,
                                                     const EndEffectorKinematics<scalar_t>& endEffectorKinematics,
                                                     size_t contactPointIndex,
                                                     size_t numVertices)
        : StateConstraint(ConstraintOrder::Linear),
          referenceManagerPtr_(&referenceManager),
          endEffectorKinematicsPtr_(endEffectorKinematics.clone()),
          contactPointIndex_(contactPointIndex),
          numVertices_(numVertices)
    {
    }

    FootPlacementConstraint::FootPlacementConstraint(const FootPlacementConstraint& rhs)
        : StateConstraint(ConstraintOrder::Linear),
          referenceManagerPtr_(rhs.referenceManagerPtr_),
          endEffectorKinematicsPtr_(rhs.endEffectorKinematicsPtr_->clone()),
          contactPointIndex_(rhs.contactPointIndex_),
          numVertices_(rhs.numVertices_)
    {
    }

    bool FootPlacementConstraint::isActive(scalar_t time) const
    {
        return dynamic_cast<const PerceptiveLeggedReferenceManager&>(*referenceManagerPtr_).getFootPlacementFlags(time)[
            contactPointIndex_];
    }

    // vector_t FootPlacementConstraint::getValue(scalar_t /*time*/, const vector_t& state,
    //                                            const PreComputation& preComp) const
    // {
    //     const auto param = cast<PerceptiveLeggedPrecomputation>(preComp).getFootPlacementConParameters()[
    //         contactPointIndex_];
    //     // This constraint is constructed with a single-foot kinematics object.
    //     return param.a * endEffectorKinematicsPtr_->getPosition(state).front() + param.b;
    // }

    // added
    vector_t FootPlacementConstraint::getValue(scalar_t /*time*/, const vector_t& state,
                                           const PreComputation& preComp) const
    {
        const auto param = cast<PerceptiveLeggedPrecomputation>(preComp).getFootPlacementConParameters()[
            contactPointIndex_];

        // This constraint is constructed with a single-foot kinematics object.
        const auto footPos = endEffectorKinematicsPtr_->getPosition(state).front();
        const auto slack = param.a * footPos + param.b;

        // 현재 발이 polygon 밖에 있으면, 이번 사이클에서는 constraint를 사실상 비활성화
        constexpr scalar_t kOutsideTolerance = -1e-4;
        if (slack.minCoeff() < kOutsideTolerance)
        {
            return vector_t::Ones(numVertices_);
        }

        return slack;
    }
    // ended


    // VectorFunctionLinearApproximation FootPlacementConstraint::getLinearApproximation(
    //     scalar_t /*time*/, const vector_t& state,
    //     const PreComputation& preComp) const
    // {
    //     VectorFunctionLinearApproximation approx = VectorFunctionLinearApproximation::Zero(
    //         numVertices_, state.size(), 0);
    //     const auto param = cast<PerceptiveLeggedPrecomputation>(preComp).getFootPlacementConParameters()[
    //         contactPointIndex_];

    //     // This constraint is constructed with a single-foot kinematics object.
    //     const auto positionApprox = endEffectorKinematicsPtr_->getPositionLinearApproximation(state).front();
    //     approx.f = param.a * positionApprox.f + param.b;
    //     approx.dfdx = param.a * positionApprox.dfdx;
    //     return approx;
    // }

    // added
    VectorFunctionLinearApproximation FootPlacementConstraint::getLinearApproximation(
        scalar_t /*time*/, const vector_t& state,
        const PreComputation& preComp) const
    {
        VectorFunctionLinearApproximation approx = VectorFunctionLinearApproximation::Zero(
            numVertices_, state.size(), 0);

        const auto param = cast<PerceptiveLeggedPrecomputation>(preComp).getFootPlacementConParameters()[
            contactPointIndex_];

        // This constraint is constructed with a single-foot kinematics object.
        const auto positionApprox = endEffectorKinematicsPtr_->getPositionLinearApproximation(state).front();
        const auto slack = param.a * positionApprox.f + param.b;

        // 현재 발이 polygon 밖이면, 이번 linearization에서는 constraint를 안전하게 무시
        constexpr scalar_t kOutsideTolerance = -1e-4;
        if (slack.minCoeff() < kOutsideTolerance)
        {
            approx.f = vector_t::Ones(numVertices_);
            approx.dfdx.setZero();
            return approx;
        }

        approx.f = slack;
        approx.dfdx = param.a * positionApprox.dfdx;
        return approx;
    }
    // ended
    
} // namespace legged
