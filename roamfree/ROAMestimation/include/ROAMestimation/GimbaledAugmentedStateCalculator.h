/*
Copyright (c) 2013-2016 Politecnico di Milano.
All rights reserved. This program and the accompanying materials
are made available under the terms of the GNU Lesser Public License v3
which accompanies this distribution, and is available at
https://www.gnu.org/licenses/lgpl.html

Contributors:
    Davide A. Cucci (davide.cucci@epfl.ch)
    Davide Tateo (davide.tateo@polimi.it)
    Simon Gilgien (simon.gilgien@epfl.ch)
*/

#ifndef GIMBALEDAUGMENTEDSTATECALCULATOR_H_
#define GIMBALEDAUGMENTEDSTATECALCULATOR_H_

#include "AugmentedStateCalculator.h"

namespace ROAMestimation
{

class GimbaledAugmentedStateCalculator: public AugmentedStateCalculator
{
protected:
  const Eigen::VectorXd &qgimbal;
  const Eigen::VectorXd &qg0;

public:
        GimbaledAugmentedStateCalculator(std::vector<ParameterTemporaries> &params,
					 Eigen::VectorXd &x, const bool* usedComponents) :
	        AugmentedStateCalculator(params, x, usedComponents),
		qgimbal(params[3].value),
	        qg0(params[4].value)
        {
	}

	inline virtual bool calculate(const Eigen::VectorXd& x2) override
	{

		if (_usedComponents[POSITION])
		{
			Eigen::VectorBlock<Eigen::VectorXd> &&part = _x.segment(0, 3);

#     include "generated/BackwardGimbaledAugmentedStateEstimator_v7_POSE.cppready"
		}
		if (_usedComponents[ORIENTATION])
		{
			Eigen::VectorBlock<Eigen::VectorXd> &&part = _x.segment(3, 4);

#     include "generated/BackwardGimbaledAugmentedStateEstimator_v7_Q.cppready"
		}

		return true;
	}

	inline virtual bool calculate(const Eigen::VectorXd& x1, const Eigen::VectorXd& x2,
				const double& Dt12) override
	{
		calculate(x2);

		if (_usedComponents[LINEARVELOCITY])
		{
			Eigen::VectorBlock<Eigen::VectorXd> &&part = _x.segment(7, 3);

#     include "generated/BackwardGimbaledAugmentedStateEstimator_v7_V.cppready"
		}
		if (_usedComponents[ANGULARVELOCITY])
		{
			Eigen::VectorBlock<Eigen::VectorXd> &&part = _x.segment(10, 3);

#     include "generated/BackwardGimbaledAugmentedStateEstimator_v7_W.cppready"
		}

		assert(!_usedComponents[DELTA_POSITION]);
		assert(!_usedComponents[DELTA_ORIENTATION]);
		assert(!_usedComponents[PREVIOUS_ORIENTATION]);

		return true;

	}

	inline virtual bool calculate(const Eigen::VectorXd& x0, const Eigen::VectorXd& x1,
				const Eigen::VectorXd& x2, const double &Dt01,
				const double& Dt12) override
	{
	        assert(false);
		return false; // To make the compiler happy
	}
};

}

#endif /* GIMBALEDAUGMENTEDSTATECALCULATOR_H_ */
