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
 * LinearlyInterpolatedEuclideanParameter.cpp
 *
 *  Created on: Oct 22, 2026
 *      Author: simon
 */

#include "DiscreteTimeParameter.h"

#include "ROAMutils/StringUtils.h"

namespace ROAMestimation {

DiscreteTimeParameter::DiscreteTimeParameter(
    g2o::AutoIDSparseOptimizer *opt, ParameterTypes typ, const std::string &name,
    const std::map<double, Eigen::VectorXd> &initValues)
    : ParameterVerticesManager(opt, typ, name) {
    for (auto it : initValues) {
      newVertex(it.first, it.second);
    }
    if (_v.size() == 0) {
        std::cerr << "[ERROR] DiscreteTimeParameter must be initialized with at least one "
                     "value (name="
                  << name << ")" << std::endl;
        exit(1);
    }
}

std::map<double, g2o::OptimizableGraph::Vertex*>::const_iterator DiscreteTimeParameter::getVertices(
    double tstamp) const {
  return _v.find(tstamp);
}

bool DiscreteTimeParameter::updateVertexSet(double mintstamp, double maxtstamp) {
  return true;
}

void DiscreteTimeParameter::prepareForPoseRemoval(
    double mintstamp, double maxtstamp) {
}

bool DiscreteTimeParameter::getValueAt(double tstamp,
    Eigen::VectorXd& ret) const {

  ret = Eigen::Map<Eigen::VectorXd>(_v.at(tstamp)->accessEstimateData(), parameterEstimateDimension());
  return true;
}

void DiscreteTimeParameter::resizeJacobianMatrix(Eigen::MatrixXd &ret) {
  ret.resize(1, 1); // Should be identity with correct size, but a scalar also works
}

bool DiscreteTimeParameter::getJacobianAt(double tstamp, int j, Eigen::MatrixXd& ret) const {

  assert(j == 0);

  ret(0, 0) = 1.0;

  return false; // this does NOT depend on the value of the parameter vertices

}

} /* namespace ROAMestimation */
