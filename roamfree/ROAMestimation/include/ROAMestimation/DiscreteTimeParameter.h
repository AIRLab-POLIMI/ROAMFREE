/*
 Copyright (c) 2013-2016 Politecnico di Milano.
 All rights reserved. This program and the accompanying materials
 are made available under the terms of the GNU Lesser Public License v3
 which accompanies this distribution, and is available at
 https://www.gnu.org/licenses/lgpl.html

 Contributors:
 Davide A. Cucci (davide.cucci@epfl.ch)
 Simon Gilgien (simon.gilgien@epfl.ch)
 */

/*
 * DiscreteTimeParameter.h
 *
 *  Created on: Oct 22, 2026
 *      Author: simon
 */

#ifndef ROAMESTIMATION_DISCRETETIMEPARAMETER_H_
#define ROAMESTIMATION_DISCRETETIMEPARAMETER_H_

#include "g2o/core/optimizable_graph.h"

#include "ParameterVerticesManager.h"

namespace g2o {
class AutoIDSparseOptimizer;
}

namespace ROAMestimation {

class DiscreteTimeParameter: public ParameterVerticesManager {
  /* DiscreteTimeParameter
   * Introduce a parameter at some specified, discrete times
   * Trying to query/use the parameter at any other time will result in a crash
   */
  public:
    DiscreteTimeParameter(g2o::AutoIDSparseOptimizer *opt, ParameterTypes typ,
			  const std::string &name,
			  const std::map<double, Eigen::VectorXd> &initValues);

    virtual ~DiscreteTimeParameter() {}

    virtual std::map<double, g2o::OptimizableGraph::Vertex *>::const_iterator getVertices(
        double tstamp) const override;

    virtual bool updateVertexSet(double mintstamp, double maxtstamp) override;

    virtual bool getValueAt(double tstamp, Eigen::VectorXd &ret) const override;

    virtual void resizeJacobianMatrix(Eigen::MatrixXd &ret);

    virtual bool getJacobianAt(double tstamp, int j,
        Eigen::MatrixXd &ret) const override;

    inline virtual int getWindowSize() const override {
      return 1;
    }

    virtual void prepareForPoseRemoval(double mintstamp, double maxtstamp) override;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
}
;

} /* namespace ROAMestimation */

#endif /* ROAMESTIMATION_DISCRETETIMEPARAMETER_H_ */
