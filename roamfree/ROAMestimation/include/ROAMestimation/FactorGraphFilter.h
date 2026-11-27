/*
 Copyright (c) 2013-2016 Politecnico di Milano.
 All rights reserved. This program and the accompanying materials
 are made available under the terms of the GNU Lesser Public License v3
 which accompanies this distribution, and is available at
 https://www.gnu.org/licenses/lgpl.html

 Contributors:
 Davide A. Cucci (davide.cucci@epfl.ch)
 */

/*
 * FactorGraphFilter.h
 *
 *  Created on: Mar 12, 2014
 *      Author: davide
 */

#ifndef FACTORGRAPHFILTER_H_
#define FACTORGRAPHFILTER_H_

#include <string>
#include <vector>
#include <boost/function.hpp>
#include <boost/shared_ptr.hpp>

#include <Eigen/Dense>

#include "Enums.h"
#include "interfaceTypes.h"
#include "EstimationStats.h"

namespace g2o {
    class HyperGraphAction;
}

namespace ROAMestimation {

class FactorGraphFilter {

  public:

    /* --------------------------- SOLVER LEVEL METHODS ---------------------------- */

    /**
     *  \brief Set the solver method, i.e. GaussNewton, LevenbergMarquardt
     */
    virtual void setSolverMethod(SolverMethod method) = 0;

    /**
     *  \brief Set the threshold for early stopping estimation if chi2 does not improve more than
     */
    virtual void setChi2Threshold(double threshold) = 0;

    /**
     *  \brief set initial pose estimate and timestamp
     *
     * A call to this method is required before any addSequentialMeasurement call can be issued.
     * Conversely, it is not required if only addMeasurement methods are issued, since the
     * control of the pose window is left to the user
     *
     * @param x0 the initial pose estimate
     * @param t the timestamp the first pose refers to
     */
    virtual PoseVertexWrapper_Ptr setInitialPose(const Eigen::VectorXd &x0,
        double t) = 0;

    /**
     *  \brief set dead reckoning mode (defaults on)
     *
     * In dead reckoning mode, it is assumed that no complete information on the position/orientation
     * of the robot w.r.t. world is available, given the provided set of sensors. In this case,
     * a prior with unitary information is maintained on the oldest available pose and the computed
     * covariance for the pose estimates becomes relative.
     *
     * @param deadReckoning mode to be set.	 *
     */
    virtual void setDeadReckoning(bool deadReckoning) = 0;

    /**
     *  \brief enables logging
     *
     * Maintain log files of every meaningful quantity, such as, readings, error function values, pose estimates
     * in the provided folder. This could slow down the pose tracking loop. It is suggested to use a RAM
     * location such as /tmp/roamfree, as long as sufficient memory is available
     *
     * @param folder the folder where the log files are stored. No '/' at the end of the path
     */
    virtual void setLowLevelLogging(bool lowLevelLogging, std::string folder =
        "/tmp/roamfree") = 0;

    /**
     *  \brief writes factor graph to a text file
     *
     * Produces a human-readable representation of the graph structure. Useful in debug.
     */
    virtual void setWriteGraph(bool writeGraph) = 0;

    /**
     *  \brief writes Hessian id map
     *
     * Writes the structure of the hessian matrix in a file, namely, vertex ids
     * and corresponding columns. Useful in debug
     */
    virtual void setWriteHessianStructure(bool writeHessianStructure) = 0;

    /**
     *  \brief gets the current window length
     *
     * returns the difference between the timestamp of the newest pose and the one of the oldest
     */
    virtual double getWindowLenght() = 0;

    /**
     *  \brief gets the chi2 (meaningful only after an estimation)
     */
    virtual double getChi2() = 0;

    /**
     *  \brief gets a collection of statistics containing the grouped chi2s of all active edges
     */
    virtual std::map<std::string, EstimationStats> getEstimationStats() = 0;

    /**
     *  \brief writes the final hessian matrix to a file
     */
    virtual void writeFinalHessian() = 0;

    /**
     *  \brief registers an action to be run after each iteration of the optimization
     */

    virtual bool addPostIterationAction(g2o::HyperGraphAction* action) = 0;


    /* --------------------------- SENSOR LEVEL METHODS ---------------------------- */

    /**
     *  \brief Confiugres a logical sensor.
     *
     * This method tells the FactorGraphFilter to configure a new logical sensor
     *
     * @param name the name of the sensor. It is the sensor unique reference.
     * @param type the sensor measurement domain
     * @param isMaster the master sensor is the one which triggers new pose vertices to be added to the graph.
     * @param isSequential if the filter has to handle the vertex which incoming measurements are related to.
     */
    virtual bool addSensor(const std::string &name, MeasTypes type,
        bool isMaster, bool isSequential) = 0;

    /**
     *  \brief set the transofrmation from robot to sensor frame
     *
     * @param sensor the name of the sensor
     * @param s the transformation in the form [x, ty, tz, qw, qx, qy, qz]
     *
     * @return true on success
     */
    virtual bool setSensorFrame(const std::string &sensor,
        const Eigen::VectorXd &s) = 0;

    /**
     *  \brief set the transformation from body to sensor frame for a gimbaled sensor
     *
     * The angles compose as: q_g0 = q_{g0}^b, q_gimbal = q_g^{g0}, s[3:7] = q_s^g
     * s[0:3] = x_{bs}^g
     * where b is the body frame, g0 is the base of the gimbal, g is the moving part of the gimbal,
     * and s is the sensor frame. If q_g0 and q_gimbal are the identity, this is equivalent to the
     * non-gimbaled case.
     *
     * The b, g0, and g frames are assumed to have the same origin.
     *
     * @param sensor the name of the sensor
     * @param s the static transfomation in the form [tx, ty, tz, qw, qx, qy, qz]
     * @param q_gimbal the gimbal angles for every timestamp where a sensor measurement is present
     *                 in the form tstamp -> [qw, qx, qy, qz].
     * @param q_g0 the quaternion for the boresight between body and gimbal base
     *
     * @return true on success
     */
    virtual bool setGimbaledSensorFrame(const std::string &sensor, const Eigen::VectorXd &s,
	const std::map<double, Eigen::VectorXd> &q_gimbal, const Eigen::VectorXd &q_g0) = 0;

    /*
     *  \brief allows to share frame parameters between sensors
     *
     *  @param from the name and the sensor donor (the one that already has the parameter defined)
     *  @param to the sensor receiver
     */
    virtual bool shareSensorFrame(const std::string &from,
        const std::string &to) = 0;

    /*
     *  \brief allows to share one parameter among multiple sensors (e.g. camera calibration matrices)
     *
     *  @param from the name and the sensor donor (the one that already has the parameter defined)
     *  @param to the sensor receiver
     */
    virtual bool shareParameter(const std::string &from,
        const std::string &to) = 0;

    /**
     *  \brief Toggles robust kernel.
     *
     * Set or unset a robust window for the selected sensor. this affects all the measurement added post to this action
     *
     * @param sensor the target sensor
     * @param enabled if the robust kernel has to be enabled or disabled
     * @param huberWidth the width of the Huber window. Meaningful only if enabled == true. Roughly, if err > sigma * huberWidth, it is scaled so that its influence is linear and no longer squared.
     */
    virtual bool setRobustKernel(const std::string &sensor, bool enabled,
        double huberWidth) = 0;

    /* --------------------------- PARAMETER LEVEL METHODS ---------------------------- */

    /**
     *  \brief adds a time-invariant parameter.
     *
     * This adds a parameter to be used by some sensor error function. This parameter is supposed to be independent with respect to time.
     *
     * @param type parameter domain
     * @param name the name of this parameter. It is its unique reference. It *has* to be <sensor-name>_<param-name> as specified in the sensor error function.
     * @param t allows to specify a timestamp for the parameter (e.g., time of creation for landmarks)
     * @param x0 initial guess
     * @param isFixed specifies if the parameter is fixed to its initial guess or if its value has to be tracked.
     */
    virtual ParameterWrapper_Ptr addConstantParameter(ParameterTypes type,
        const std::string &name, double t, const Eigen::VectorXd &x0,
        bool isFixed) = 0;
    virtual ParameterWrapper_Ptr addConstantParameter(ParameterTypes type,
        const std::string &name, const Eigen::VectorXd &x0, bool isFixed) = 0;
    virtual ParameterWrapper_Ptr addConstantParameter(const std::string &name,
        double x0, bool isFixed) = 0;

    /**
     *  \brief makes a parameter vertex out of a pose vertex
     *
     * A parameter can be made out of a pose vertex. The underneath vertex in the pose graph is not duplicated. Fundamental for edges such as FramedHomogeneousPoint
     *
     * @param pose the pose vertex out of which a parameter has to be created
     * @param name the name of this paramete. It is its unique reference. It *has* to be <sensor-name>_<param-name> as specified in the sensor error function.
     */

    virtual ParameterWrapper_Ptr poseVertexAsParameter(
        PoseVertexWrapper_Ptr pose, const std::string &name) = 0;

    /**
     *  \brief adds a limited bandwith parameter.
     *
     * This adds a parameter to be used by some sensor error function.
     *
     * Its value depends on time and for each t it is computed convolving its discrete samples with a Lanczos window
     *
     * @param name the name of this parameter. It is its unique reference. It *has* to be <sensor-name>_<param-name> as specified in the sensor error function.
     * @param x0 initial guess
     * @param isFixed specifies if the parameter is fixed to its initial guess or if its value has to be tracked.
     * @param bandwidth the highest frequency at which the parameter is supposed to change, in Hertz.
     * @param a is the order of the Lanczos window employed to interpolate the pose vertices. a = 2 or a = 3 is a good choice
     */
    virtual ParameterWrapper_Ptr addLimitedBandwithParameter(
        ParameterTypes type, const std::string &name, const Eigen::VectorXd &x0,
        bool isFixed, double bandwidth, int a) = 0;
    virtual ParameterWrapper_Ptr addLimitedBandwithParameter(
        const std::string &name, double x0, bool isFixed, double bandwidth,
        int a) = 0;

    /**
     *  \brief add a linearly interpolated Euclidean parameter
     *
     *  This adds a parameter to be used by some sensor error function.
     *
     * Its value depends on time and for each t it is computed interpolating between the two samples for which the timestamp is nearest wrt t
     *
     * @param name the name of this parameter. It is its unique reference. It *has* to be <sensor-name>_<param-name> as specified in the sensor error function.
     * @param x0 initial guess
     * @param isFixed specifies if the parameter is fixed to its initial guess or if its value has to be tracked.
     * @param spacing the time spacing between samples
     */

    virtual ParameterWrapper_Ptr addLinearlyInterpolatedParameter(
        ParameterTypes type, const std::string &name, const Eigen::VectorXd &x0,
        bool isFixed, double spacing) = 0;
    virtual ParameterWrapper_Ptr addLinearlyInterpolatedParameter(
        const std::string &name, double x0, bool isFixed, double spacing) = 0;


    /**
     *  \brief add a discrete-time parameter
     *  This adds a parameter to be used by some sensor error function.
     *
     *  Its value is only defined at times where an initial estimate is defined, and trying to
     *  access it at another time will crash the program.
     *
     *  @param type the type of parameter
     *  @param name the name of this parameter. It is it unique reference. It *has* to be <sensor-name>_<param-name> as specified in the sensor error function.
     *  @param x0 initial guess at every time where the parameter is defined (tstamp -> value)
     *  @param isFixed specifies if the parameter is fixed to its initial guess or if it has to be estimatd.
     */
    virtual ParameterWrapper_Ptr addDiscreteTimeParameter(
        ParameterTypes type, const std::string &name, const std::map<double, Eigen::VectorXd> &x0,
	bool isFixed) = 0;

    /**
     *
     * \brief add a parameter blender
     *
     * A parameter blender is a parameter whose value is the sum of the
     * ones passed in constructor. It is a virtual parameter, in the sense that
     * no extra vertices are cretaed and it inherits the properties of the
     * existing parameters it blends.
     *
     * @param type the type of the parameter, must match each one in toblend
     * @param name the name of this parameter.
     * @oaram toblend vector of parameters to be blended.
     */

    virtual ParameterWrapper_Ptr addParameterBlender(ParameterTypes type,
        const std::string &name, ParameterWrapperVector_Ptr toblend) = 0;

    /**
     *   \brief parameter getter
     *
     * Returns a parameter wrapper given the parameter name
     *
     * @param name the name of the parameter to retrieve
     *
     * @return a ParameterWrapper_Ptr in case of success, null pointer in case of failure.
     */
    virtual ParameterWrapper_Ptr getParameterByName(
        const std::string &name) = 0;

    /* --------------------------- POSES AND EDGES LEVEL METHODS ---------------------- */

    /**
     * \brief adds a new pose node at time t.
     *
     * This method may fail if there exist a pose vertex whose timestamp is nearer than 1e-6s
     * with respect to the provided one. Poses which are too near in time may lead to an ill
     * conditioned hessian matrix.
     *
     * @param t the pose timestamp
     *
     * @return a wrapper to the created pose or NULL in case of failure.
     */
    virtual PoseVertexWrapper_Ptr addPose(double t) = 0;

    /**
     * \brief add an extra pose which interpolates between the two nearest ones
     *
     * A new pose is added with timestamp t which lies between the two nearest
     * existing pose vertices based on the difference of timestamps.
     *
     * @param t the new pose timestamp
     * @param delayParameter a constant Euclidean1D parameter that is added to t in computing the linear interpolating pose
     * @param pseudoObsCov the covariance of the pseudo-observation constraining the interpolating pose value
     *
     * @return a wrapper to the created pose or NULL in case of failure.
     */
    virtual PoseVertexWrapper_Ptr addInterpolatingPose(double t, ParameterWrapper_Ptr delayParameter, const Eigen::MatrixXd &pseudoObsCov) = 0;

    /**
     *  \brief Adds a measurement.
     *
     * This is a low level method to feed the FactorGraphFilter with sensor readings. The edge of maximum order
     * is directed from v0 to v1 to v2, so v0 is the oldest vertex.
     *
     * @param sensorName the name of the sensor this reading comes from.
     * @param timestamp the timestamp of the sensor reading
     * @param z the sensor reading
     * @param cov the covariance matrix associated to this reading
     * @param v2 first vertex (i.e. newest)
     * @param v1 second vertex, NULL if the measurement type is of order 0
     * @param v0 third vertex (i.e. oldes) NULL if the measurement type is of order 0 or 1
     *
     * @return a wrapper to the created edge, or NULL in case of failure.
     */
    virtual MeasurementEdgeWrapper_Ptr addMeasurement(
        const std::string& sensorName, double timestamp,
        const Eigen::VectorXd &z, const Eigen::MatrixXd &cov,
        PoseVertexWrapper_Ptr v2, PoseVertexWrapper_Ptr v1 =
            PoseVertexWrapper_Ptr(), PoseVertexWrapper_Ptr v0 =
            PoseVertexWrapper_Ptr()) = 0;

    /**
     *  \brief Removes a previously added measurement
     *
     * @param edge the measurement to be removed
     *
     * @return true if the measurement was succesfully found and removed
     */
    virtual bool removeMeasurement(MeasurementEdgeWrapper_Ptr edge) = 0;

    /**
     *  \brief Adds a measurement for a sequential sensor.
     *
     * This method manages the poses which have to be connected by the provided measurement
     *
     * @param sensorName the name of the sensor this reading comes from.
     * @param timestamp the timestamp of the sensor reading
     * @param z the sensor reading
     * @param cov the covariance matrix associated to this reading
     *
     * @return a wrapper to the created edge, or NULL in case of failure.
     */
    virtual MeasurementEdgeWrapperVector_Ptr addSequentialMeasurement(
        const std::string& sensorName, double timestamp,
        const Eigen::VectorXd &z, const Eigen::MatrixXd &cov) = 0;

    /**
     *  \brief Handles the queue of deferred measurements
     *
     * When non master measurements are added, it might be that the corresponding poses
     * are not available in the graph (i.e., they are newer with resepct to the newest pose)
     *
     * This method is to be called when new poses are manually added to the graph
     */
    virtual MeasurementEdgeWrapperVector_Ptr handleDeferredMeasurements() = 0;

    /**
     *  \brief Marginalize the supplied nodes
     *
     * The nodes provided are removed from the graph and an equivalent
     * linear constraint is added over their markov blanket.
     *
     * After this call the referenced nodes will be deleted, thus the
     * supplied PoseVertexWrapper pointers will be invalid.
     */
    virtual bool marginalizeNodes(std::vector<PoseVertexWrapper *> &nodes) = 0;

    /**
     * \brief Marginalize old nodes
     *
     * The oldest nodes in the pose window are marginalized so that the overall
     * pose window length is lower than l seconds
     *
     * @param l the lenght of the resulting pose window
     */
    virtual bool marginalizeOldNodes(double l) = 0;

    /**
     * \ brief Forget old nodes
     *
     * The oldest nodes in the pose window are removed and the involved edges removed
     * so thast the overall window length is lower than l seconds
     *
     * @param l the lenght of the resulting pose window
     */
    virtual bool forgetOldNodes(double l) = 0;

    /**
     * \brief Set the trajectory estimate
     *
     * This overload takes a function returning the pose estimate for every timestep
     *
     * @param trajectory a function returning the pose estimate for every timestep;
     */
    virtual void setTrajectoryEstimate(boost::function<Eigen::VectorXd (double, const Eigen::VectorXd*)> trajectoryFunc) = 0;

    /**
     * \brief Set the trajectory estimate
     *
     * This overload takes a map from timestamps to pose estimates. This will be interpolated if a pose is not provided
     * closer than 1e-6 second from the required timestamp
     *
     * @param trajectory a function returning the pose estimate for every timestep;
     * @return success
     */
    virtual bool setTrajectoryEstimate(std::map<double, Eigen::VectorXd>) = 0;

    /**
     * \brief Fix or unfix all poses
     *
     * All poses in the graph will be fixed or unfixed. Note that this does not affect
     * subsequent poses (they will be unfixed by default).
     *
     * @param fixed whether to fix or unfix the poses
     */
    virtual void setAllPosesFixed(bool fixed) = 0;
    /* --------------------------- PRIOR CONTROL METHODS ------------------------------ */

    /**
     *  \brief adds a prior on a pose vertex
     *
     * Adds a constraint specifying prior knowledge on the value of a pose vertex
     *
     * @param type the prior edge type
     * @param pose the pose vertex wrapper
     * @param x0 the mean of the gaussian prior
     * @param cov the covariance of the gaussian prior
     */
    virtual MeasurementEdgeWrapper_Ptr addPriorOnPose(
        PoseVertexWrapper_Ptr pose, const Eigen::VectorXd &x0,
        const Eigen::MatrixXd &cov) = 0;

    /**
     *  \brief add a prior edge on a constant parameter
     *
     * Adds a constraint specifying prior knowledge on the value of a constant parameter
     *
     * @param type the prior edge type
     * @param param the wrapper for the target parameter
     * @param x0 the mean of the gaussian prior
     * @param cov the covariance of the gaussian prior
     */
    virtual MeasurementEdgeWrapper_Ptr addPriorOnConstantParameter(
        PriorEdgeTypes type, const std::string &name, const Eigen::VectorXd &x0,
        const Eigen::MatrixXd &cov) = 0;

    /**
     *  \brief add a prior edge on a time varying parameter
     *
     * Adds a constraint specifying prior knowledge on the value of a constant parameter
     * at a given timestamp
     *
     * @param type the prior edge type
     * @param param the wrapper for the target parameter
     * @param t the timestamp at which the prior knowledge is availale (nearest vertex will be selected)
     * @param x0 the mean of the gaussian prior
     * @param cov the covariance of the gaussian prior
     */
    virtual MeasurementEdgeWrapper_Ptr addPriorOnTimeVaryingParameter(
        PriorEdgeTypes type, const std::string &name, double t,
        const Eigen::VectorXd &x0, const Eigen::MatrixXd &cov) = 0;

    /* --------------------------- POSES GETTERS -------------------------------------- */

    /**
     * \brief returns the pose whose timestamp is nearer with respect to t
     *
     * @param t the searched timestamp
     * @param onlyBefore set to true if you require the returned pose to be prior w.r.t. t
     *
     * @return a wrapper to the pose vertex found, or NULL if there are no poses in the graph
     */
    virtual PoseVertexWrapper_Ptr getNearestPoseByTimestamp(double t,
        bool onlyBefore = false) = 0;

    /**
     * \brief returns the two pose whose timestamp is nearer with respect to t
     *
     * @param t the searched timestamp
     *
     * @return a pair of wrappers to the pose vertex found, or NULL if there are no poses in the graph
     */
    virtual std::pair<PoseVertexWrapper_Ptr,PoseVertexWrapper_Ptr> getNearestTwoPoseByTimestamp(double t) = 0;

    /**
     *  \brief perform a spatial query
     *
     * @param sample the sample pose
     * @param d the maximum distance
     *
     * @return a vector composed of all the Poses for which the flag keepSpatialIndex was enabled
     * that lie within d from sample.
     *
     * TODO: For now, the metric is 2D Euclidean and does not take into account the orientation
     */
    virtual PoseVertexWrapperVector_Ptr getNeighbourPosesByDistance(
        PoseVertexWrapper_Ptr sample, double d) = 0;

    /**
     * \brief get the newest pose available
     *
     * @return a wrapper to the newest pose available.
     */
    virtual PoseVertexWrapper_Ptr getNewestPose() = 0;

    /**
     * \brief get the oldest pose available
     *
     * @return a wrapper to the oldest pose available.
     */
    virtual PoseVertexWrapper_Ptr getOldestPose() = 0;

    /**
     * \brief get the N-th pose starting from the newest, if N is set to zero the most recent pose is returned
     *
     * @param n the pose count starting from the most recent
     *
     * @return a wrapper to the oldest pose available.
     */
    virtual PoseVertexWrapper_Ptr getNthPose(int n) = 0;

    /**
     * \brief get the N-th pose starting from the oldest, if N is set to zero the oldest pose is returned
     *
     * @param n the pose count starting from the oldest
     *
     * @return a wrapper to the oldest pose available.
     */
    virtual PoseVertexWrapper_Ptr getNthOldestPose(int n) = 0;

    /* --------------------------- ESTIMATION CONTROL METHODS ------------------------- */

    /**
     *  \brief runs the estimation considering all the available pose vertices
     *
     * according to their 'fixed' property
     *
     * @param nIterations the number of Gauss-Newton/Levenberg-Marquardt iteration to perform.
     * @param includeFixedPoses whether to include edges from fixed poses (e.g. to estimate auxilliary parameters)
     */
    virtual bool estimate(int nIterations, bool includeFixedPoses=false) = 0;

    /**
     *  \brief runs the estimations considering the markov blanket of the provided pose vector
     *
     * all the poses, parameters and landmarks involved in any edge incident in the provided
     * poses will be included in estimation, according to its 'fixed' property.
     *
     * @param poses the pose vertices to be included in the estimation
     * @param nIterations the number of Gauss-Newton/Levenberg-Marquardt iteration to perform.
     */
    virtual bool estimate(PoseVertexWrapperVector poses, int nIterations) = 0;

    /**
     *  \brief compytes the cross correlation covariances between the parameters
     */

    virtual void computeCrossCovariances() = 0;

    virtual ~FactorGraphFilter() {
    }
};

}

#endif /* FACTORGRAPHFILTER_H_ */
