// File:          non_linear_controller.cpp
// Date:
// Description:
// Author:
// Modifications:

// You may need to add webots include files such as
// <webots/DistanceSensor.hpp>, <webots/Motor.hpp>, etc.
// and/or to add some other includes
#include <cmath>
#include <cstdlib>

#include <webots/Accelerometer.hpp>
#include <webots/Gyro.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Robot.hpp>
#include <webots/Supervisor.hpp>

#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/src/Core/ArithmeticSequence.h>
#include <eigen3/Eigen/src/Core/Matrix.h>

#include <fstream>
#include <iostream>
#include <limits>
#include <math.h>
#include <random>
#include <string>

#include "spline.h"

// All the webots classes are defined in the "webots" namespace
using namespace webots;

// This is the main program of your controller.
// It creates an instance of your Robot instance, launches its
// function(s) and destroys it at the end of the execution.
// Note that only one instance of Robot should be created in
// a controller program.
// The arguments of the main function can be specified by the
// "controllerArgs" field of the Robot node

#define ACCELEROMETER_ID 0
#define GYROSCOPE_ID 1

#define NUM_STATES 5
#define NUM_CONTROL 2
#define NUM_SENSORS 2

#define WHEEL_RADIUS (0.07874f)
#define WHEEL_DISTANCE (0.175 * 2.0)

#define FULL_STATE
// #define PURE_PURSUIT_ONLY
// #define RUN_OPEN_LOOP

// SNR 20dB -> 0.0171
const float controlStd = 0.0;
const float targetLinearV = 0.25;

// X must be increasing
const std::vector<double> pathPointsX = {0.1, 0.4, 1.2, 1.8, 2.0,
                                         2.1, 2.5, 3.0, 4.0};
const std::vector<double> pathPointsY = {0.1, 0.7,  0.6,  1.1, 0.9,
                                         0.5, -0.2, -1.0, 0.0};
const float splineResolution = 0.1;

typedef enum WHEELS_t
{
    LEFT_W = 0,
    RIGHT_W,
    N_WHEELS
} WHEELS_t;

typedef enum AXIS_t
{
    X = 0,
    Y,
    Z,
    N_AXIS
} AXIS_t;

typedef enum SENSOR_TYPE_t
{
    IMU = 1,
    ENCODER
} SENSOR_TYPE_t;

struct SENSOR_CONFIG_t
{
    struct ACCELEROMETER_t
    {
        const int axis = 3;
        const int sensors = 1;
    } accelerometer;
    struct GYROSCOPE_t
    {
        const int axis = 3;
        const int sensors = 1;
    } gyroscope;
    struct ENCODER_t
    {
        const int axis = 1;
        const int sensors = 2;
    } encoder;
} SensorConfig;

typedef Eigen::Matrix<double, 2, 1> Control_t;
typedef Eigen::Matrix<double, 5, 1> States_t;
typedef Eigen::Matrix<double, 3, 1> ControlStates_t;
typedef Eigen::Matrix<double, 5, 5> A_t;
typedef Eigen::Matrix<double, 5, 2> B_t;
typedef Eigen::Matrix<double, 5, 5> P_t;
typedef Eigen::Matrix<double, 5, 5> Q_t;

typedef Eigen::Matrix<double, 5, 2> Footprint_t;

#ifdef FULL_STATE
typedef Eigen::Matrix<double, 7, 1> Sensor_t;
typedef Eigen::Matrix<double, 7, 5> H_t;
typedef Eigen::Matrix<double, 7, 7> R_t;
typedef Eigen::Matrix<double, 5, 7> K_t;
#else
typedef Eigen::Matrix<double, 2, 1> Sensor_t;
typedef Eigen::Matrix<double, 2, 5> H_t;
typedef Eigen::Matrix<double, 2, 2> R_t;
typedef Eigen::Matrix<double, 5, 2> K_t;
#endif

class Sensor
{
public:
    Sensor(Accelerometer* _acc, Gyro* _gyro, int _timeStep, bool _log = false)
    {
        type = IMU;
        accelerometer = _acc;
        accelerometer->enable(_timeStep);
        gyroscope = _gyro;
        gyroscope->enable(_timeStep);

        logData = _log;
        firstData = true;
        wheelDistance = WHEEL_DISTANCE;
        wheelRadius = WHEEL_RADIUS;
        d = theta = vx = vy = v = w = 0;
    }

    Sensor(PositionSensor* _left, PositionSensor* _right, int _timeStep,
           bool _log = false)
    {
        type = ENCODER;
        encoders[LEFT_W] = _left;
        encoders[RIGHT_W] = _right;
        encoders[LEFT_W]->enable(_timeStep);
        encoders[RIGHT_W]->enable(_timeStep);
        logData = _log;
        firstData = true;
        wheelDistance = WHEEL_DISTANCE;
        wheelRadius = WHEEL_RADIUS;
        vx = vy = d = theta = v = w = 0;
    }

    ~Sensor()
    {
    }

    void update(unsigned long _t)
    {
        switch (type)
        {
        case IMU: {
            readings[ACCELEROMETER_ID] = accelerometer->getValues();
            readings[GYROSCOPE_ID] = gyroscope->getValues();

            const float dt = accelerometer->getSamplingPeriod() / 1e3;
            v += (readings[ACCELEROMETER_ID][X] + accNoise(generator)) * dt;
            w = readings[GYROSCOPE_ID][Z] + gyroNoise(generator);
            // std::cout << "Vimu(v, w) = (" << v << ", " << w << ")\n";
        }
        break;
        case ENCODER: {
            double dw[N_WHEELS];
            for (int i = LEFT_W; i < N_WHEELS; i++)
            {
                readingsV[i] = encoders[i]->getValue();
                dw[i] = (readingsV[i] - prevReadingsV[i]) /
                        (encoders[i]->getSamplingPeriod() / 1e3);
                prevReadingsV[i] = readingsV[i];
            }
            v = wheelRadius * (dw[RIGHT_W] + dw[LEFT_W]) / 2;
            w = wheelRadius * (dw[RIGHT_W] - dw[LEFT_W]) / wheelDistance;

            d = wheelRadius * (readingsV[RIGHT_W] + readingsV[LEFT_W]) / 2;
            theta = wheelRadius * (readingsV[RIGHT_W] - readingsV[LEFT_W]) /
                    wheelDistance;
            // std::cout << "Pose(x, y, theta)_enc = (" << d*cos(theta) << ","
            // << d*sin(theta) << "," << theta * 180/M_PI << ")\n";
            // std::cout << "Venc(v, w) = (" << v << ", " << w << ")\n";
        }
        break;
        }

        if (logData)
        {
            updateLog(_t);
        }
    }

    void updateIntegral(float _v)
    {
        v = _v;
    }

    Sensor_t getReading()
    {
        Sensor_t reading;
#ifdef FULL_STATE
        if (type == IMU)
        {
            reading << 0, 0, 0, v, w, 0, 0;
        }
        else if (type == ENCODER)
        {
            reading << 0, 0, 0, 0, 0, v, w;
        }
#else
        reading << v, w;
#endif // FULL_STATE
        return reading;
    }

private:
    SENSOR_TYPE_t type;
    float wheelDistance;
    float wheelRadius;
    Accelerometer* accelerometer;
    Gyro* gyroscope;
    PositionSensor* encoders[N_WHEELS];
    const double* readings[2]; /**< ACC + GYRO */
    double readingsV[N_WHEELS] = {0, 0};
    double prevReadingsV[N_WHEELS] = {0, 0};
    double v;
    double w;
    std::default_random_engine generator;
    std::normal_distribution<double> accNoise{0, 0.055726};   // Experimental
    std::normal_distribution<double> gyroNoise{0, 0.0204092}; // Experimental

    double d;
    double theta;

    double vx;
    double vy;

    bool logData;
    bool firstData;

    std::string sensorName()
    {
        switch (type)
        {
        case IMU:
            return "imu";
            break;
        case ENCODER:
            return "encoders";
            break;
        }
        return "undefined";
    }

    void updateLog(unsigned long _timestamp)
    {
        std::string filename = "data/sensor_" + sensorName() + ".csv";
        std::ofstream file;
        if (firstData)
        {
            firstData = false;
            file = std::ofstream(filename, std::ofstream::out);
            file << "t,v,w\n";
        }
        else
        {
            file = std::ofstream(filename,
                                 std::ofstream::out | std::ofstream::app);
        }

        file << _timestamp / 1000.f << "," << v << "," << w << "\n";

        file.close();
    }
};

class EKF
{
public:
    EKF(Sensor* _encoder, Sensor* _imu, int _dt, Node* _robot)
    {
        dt = _dt / 1000.0;
        encoder = _encoder;
        imu = _imu;
        firstData = 0;

        // clang-format off
        A << 1.0, 0.0, 0.0,  dt, 0.0, // cos(θ) t
             0.0, 1.0, 0.0,  dt, 0.0, // sin(θ) t
             0.0, 0.0, 1.0, 0.0,  dt,
             0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 0.0;

        // Aj << 0, 0, 0, dt, 0, //-sin(θ) ω t
        //       0, 0, 0, dt, 0, // cos(θ) ω t
        //       0, 0, 0,  0, 0,
        //       0, 0, 0,  0, 0,
        //       0, 0, 0,  0, 0;

        Aj << 1, 0, dt, dt, 0, //1, 0, -sin(θ) ω t, cos(θ)t, 0
              0, 1, dt, dt, 0, //0, 1,  cos(θ) ω t, sin(θ)t, 0
              0, 0, 1,   0, dt,//0, 0,            1,        0, t
              0, 0, 0,   0, 0,
              0, 0, 0,   0, 0;


        const double theta = atan2(_robot->getOrientation()[3], _robot->getOrientation()[0]);
        x << _robot->getPosition()[X], // x
             _robot->getPosition()[Y], // y
             theta,                    // θ
             0, // v
             0; // ω
        xModel = xEnc = xImu = x;

        B << 0.0, 0.0,
             0.0, 0.0,
             0.0, 0.0,
             1.0, 0.0,
             0.0, 1.0;

        u << 0, // uv
             0; // uw

#ifdef FULL_STATE
        H << 1.0, 0.0, 0.0, 0.0, 0.0, // IMU[x]
             0.0, 1.0, 0.0, 0.0, 0.0, // IMU[y]
             0.0, 0.0, 1.0, 0.0, 0.0, // IMU[θ]
             0.0, 0.0, 0.0, 1.0, 0.0, // IMU[v]
             0.0, 0.0, 0.0, 0.0, 1.0, // IMU[ω]
             0.0, 0.0, 0.0, 1.0, 0.0, // ENCODER[v]
             0.0, 0.0, 0.0, 0.0, 1.0; // ENCODER[ω]
#else
        H << 0.0, 0.0, 0.0, 1.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 1.0;
#endif

        Q << 1e-6,    0,    0,    0,    0,
                0, 1e-6,    0,    0,    0,
                0,    0, 1e-4,    0,    0,
                0,    0,    0, 1e-4,    0,
                0,    0,    0,    0, 1e-5;
        P = Q; //*1e15;
        K.setZero();

#ifdef FULL_STATE
        R << 1e-3,    0,    0,        0,        0,    0,    0, // IMU[x]     
                0, 1e-3,    0,        0,        0,    0,    0, // IMU[y]     
                0,    0, 1e-2,        0,        0,    0,    0, // IMU[θ]     
                0,    0,    0, 3.105e-5,        0,    0,    0, // IMU[v]     
                0,    0,    0,        0, 4.165e-4,    0,    0, // IMU[ω]     
                0,    0,    0,        0,        0, 4e-5,    0, // ENCODER[v] 
                0,    0,    0,        0,        0,    0, 4e-5; // ENCODER[ω] 
#else
        Renc << 3.105e-5,        0,
                       0, 4.165e-4;
        Rimu << 4e-5,    0,
                   0, 4e-5;
#endif

        I = Eigen::MatrixXd::Identity(5, 5);
        // clang-format on
    }

    States_t run(double _v, double _w, unsigned long _timestamp)
    {
        encoder->update(_timestamp);
        imu->update(_timestamp);

        predict(_v, _w, _timestamp);
        update(_timestamp);

        static int i = 0;

        // Iguala a integral da IMU ao EKF à cada 10 amostras
        if (i++ > 10)
        {
            imu->updateIntegral(x(3, 0));
            i = 0;
        }
        logData(x, _timestamp, "ekf");

        return x;
    }

    States_t getX() const
    {
        return x;
    }

    ~EKF()
    {
    }

private:
    Sensor* encoder;
    Sensor* imu;
    float dt;
    int firstData;

    A_t A, Aj;
    States_t x, xEnc, xImu, xModel;
    Control_t u;
    P_t P;
    B_t B;
    Q_t Q;

    K_t K;
    Sensor_t z;
    H_t H;
    R_t Renc, Rimu, R;
    Eigen::Matrix<double, 5, 5> I;

    void predict(double _v, double _w, unsigned long _t)
    {
        u << _v, _w;
        A(0, 3) = cos(x(2, 0)) * dt;
        A(1, 3) = sin(x(2, 0)) * dt;
        // Aj(0, 3) = -sin(x(2, 0)) * x(4, 0) * dt;
        // Aj(1, 3) = cos(x(2, 0)) * x(4, 0) * dt;

        Aj(0, 2) = -sin(x(2, 0)) * x(4, 0) * dt; // Certo ?
        Aj(1, 2) = cos(x(2, 0)) * x(4, 0) * dt;
        Aj(0, 3) = cos(x(2, 0)) * dt;
        Aj(1, 3) = sin(x(2, 0)) * dt;

        x = A * x + B * u;

        // Predição só com o modelo matemático, sem fusão
        A(0, 3) = cos(xModel(2, 0)) * dt;
        A(1, 3) = sin(xModel(2, 0)) * dt;
        xModel = A * xModel + B * u;
        logData(xModel, _t, "math_model");

        P = Aj * P * Aj.transpose() + Q;
    }
    void update(unsigned long _t)
    {
#ifdef FULL_STATE
        updateSensor(imu->getReading() + encoder->getReading(), xImu, R,
                     "imu_ext_model", _t);
#else
        updateSensor(imu->getReading(), xImu, Rimu, "imu_model", _t);
        updateSensor(encoder->getReading(), xEnc, Renc, "encoder_model", _t);
#endif // FULL_STATE
    }

    void updateSensor(Sensor_t _z, States_t& _xSensor, R_t& _R,
                      std::string _name, unsigned long _t)
    {
        z = _z;
        // Predição só com os dados do sensor
        A(0, 3) = cos(_xSensor(2, 0)) * dt;
        A(1, 3) = sin(_xSensor(2, 0)) * dt;

#ifdef FULL_STATE
        // Atualização dos estados da IMU:
        // x_imu, y_imu, theta_imu
        _xSensor = A * _xSensor + B * z(Eigen::seq(3, 4), 0);
        z(Eigen::seq(0, 2), 0) = _xSensor(Eigen::seq(0, 2), 0);
#else
        _xSensor = A * _xSensor + B * z;
#endif // FULL_STATE

        K = P * H.transpose() * (H * P * H.transpose() + _R).inverse();
        x = x + K * (z - H * x);
        P = (I - K * H) * P;

        logData(_xSensor, _t, _name);
    }

    void logData(States_t& _state, unsigned long _timestamp, std::string _name)
    {
        std::string filename = "data/" + _name + ".csv";
        std::ofstream file;
        if (firstData < 4)
        {
            firstData++;
            file = std::ofstream(filename, std::ofstream::out);
            file << "t,x,y,theta,v,w\n";
        }
        else
        {
            file = std::ofstream(filename,
                                 std::ofstream::out | std::ofstream::app);
        }

        double theta = _state(2, 0);
        // while (theta > 2.0 * M_PI)
        //     theta -= 2 * M_PI;
        // while (theta < -2.0 * M_PI)
        //     theta += 2 * M_PI;

        // clang-format off
        file << _timestamp / 1000.f << "," << 
                _state(0, 0) << ", " << 
                _state(1, 0) << ", " << 
                       theta << ", " << 
                _state(3, 0) << ", " << 
                _state(4, 0) << "\n";
        // clang-format on

        file.close();
    }
};

class SMC
{
public:
    SMC(Motor* _left, Motor* _right, EKF* _ekf, float _dt)
    {
        leftMotor = _left;
        rightMotor = _right;
        ekf = _ekf;
        wheelRadius = WHEEL_RADIUS;
        wheelDistance = WHEEL_DISTANCE;

        leftMotor->setPosition(std::numeric_limits<double>::infinity());
        rightMotor->setPosition(std::numeric_limits<double>::infinity());

        dt = _dt / 1000.0;

        controlStream = std::ofstream("data/control.csv", std::ofstream::out),
        trajectoryStream =
            std::ofstream("data/trajectory.csv", std::ofstream::out);
        controlStream << "t,v,w,xe,ye,thetae,sigma1,sigma2,p1x,p1y,p2x,p2y,p3x,"
                         "p3y,p4x,p4y,p5x,p5y\n";
        trajectoryStream
            << "t,x,y,theta,v,w,p1x,p1y,p2x,p2y,p3x,p3y,p4x,p4y,p5x,p5y\n";

        state.setZero();

        // size 0.45 0.35 0.22
        const float width = 0.45 / 2, depth = 0.35 / 2;
        //                X             Y
        // clang-format off
        footprint << -width/2.f,  depth/2.f,
                      width/2.f,  depth/2.f,
                      width/2.f+0.1,      0, // Frente
                      width/2.f, -depth/2.f,
                     -width/2.f, -depth/2.f;
        // clang-format on

        splinePath.set_points(pathPointsX, pathPointsY,
                              tk::spline::spline_type::cspline);

        auto pathStream = std::ofstream("data/path.csv", std::ofstream::out);
        pathStream << "x,y\n";

        double y, theta;
        for (double x = pathPointsX.at(0); x < *(pathPointsX.end() - 1);
             x += splineResolution)
        {
            y = splinePath(x);
            pathX.push_back(x);
            pathY.push_back(y);

            pathStream << x << "," << y << "\n";
        }
        pathStream.close();

        theta = atan2(pathY.at(0), pathX.at(0));

        // referenceState << pathX.at(0), pathY.at(0), theta;
        state = ekf->getX();
        referenceState << state(0, 0), state(1, 0), state(2, 0);

        pathIndex = 0;
        uv1.reserve(30);
        uv2.reserve(30);
    }
    ~SMC()
    {
        controlStream.close();
        trajectoryStream.close();
    }

    void setMotorCommand(float _v, float _w, unsigned long _timestamp)
    {
        Control_t u = computeU(_v, _w, _timestamp);

        state = ekf->run(saturate(u(0, 0), 1.0), saturate(u(1, 0), 2.0),
                         _timestamp);

        // u = u * 0.8;
        u(0, 0) += controlNoise(generator);
        u(1, 0) += controlNoise(generator);

        float v1 = u(0, 0) - u(1, 0) * wheelDistance / 2,
              v2 = u(0, 0) + u(1, 0) * wheelDistance / 2;

        // uv1.insert(uv1.begin(), v1);
        // uv2.insert(uv2.begin(), v2);
        // while (uv1.size() > 30)
        // {
        //     uv1.pop_back();
        // }
        // while (uv2.size() > 30)
        // {
        //     uv2.pop_back();
        // }
        //
        // if (uv1.size() == 30)
        // {
        //     leftMotor->setVelocity(saturate(*uv1.end() / wheelRadius, 10));
        //     rightMotor->setVelocity(saturate(*uv2.end() / wheelRadius, 10));
        // }
        leftMotor->setVelocity(saturate(v1 / wheelRadius, 10));
        rightMotor->setVelocity(saturate(v2 / wheelRadius, 10));
    }

    float maxV() const
    {
        return 10 * wheelRadius;
    }

    float getWheelDistance() const
    {
        return wheelDistance;
    }

    float getWheelRadius() const
    {
        return wheelRadius;
    }

private:
    Motor* leftMotor;
    Motor* rightMotor;
    EKF* ekf;
    float wheelRadius;
    float wheelDistance;
    std::default_random_engine generator;
    std::normal_distribution<double> controlNoise{0, controlStd}; // (µ, 𝞂)

    States_t state;
    Footprint_t footprint;
    ControlStates_t referenceState;
    float dt;
    float eta1 = 5.0;
    float eta2 = 10.0;
    static constexpr float c1 = 0.7;
    static constexpr float phi1 = 0.05;
    static constexpr float phi2 = 0.01;

    std::vector<float> uv1, uv2;

    tk::spline splinePath;
    std::vector<double> pathX, pathY;
    size_t pathIndex;

    std::ofstream controlStream, trajectoryStream;

    float saturate(float _val, float _max)
    {
        return fmax(fmin(_val, _max), -_max);
    }

    float purePursuit(float& _v, ControlStates_t& _state)
    {
        float w;
        const double x = _state(0, 0), y = _state(1, 0), theta = _state(2, 0);
        float dist = sqrt(pow(x - pathX.at(pathIndex), 2) +
                          pow(y - pathY.at(pathIndex), 2));

        if (pathIndex == pathX.size() - 1 && dist < 5e-3)
        {
            _v = w = 0;
        }
        else
        {
            double alpha = atan2(pathY.at(pathIndex) - y + 1e-6,
                                 pathX.at(pathIndex) - x + 1e-6) -
                           theta;
            if (isnan(alpha))
                alpha = 0;

            double kappa = 2.0 * sin(alpha) / dist;
            if (isnan(kappa))
                kappa = 0;

            if (dist < 0.1)
            {
                pathIndex++;
                pathIndex = std::min(pathIndex, pathX.size() - 1);
            }

            w = kappa * _v;
        }

        return w;
    }

    Control_t computeU(float _v, float _w, unsigned long _timestamp)
    {
        Control_t uRef, u, switching;
        ControlStates_t reference;
        Eigen::Matrix2d E;
        Eigen::Matrix<double, NUM_CONTROL, 3> Jn;
        Eigen::Matrix<double, 3, 2> referenceModel;

#ifndef RUN_OPEN_LOOP
        _w = purePursuit(_v, referenceState);
#endif // !RUN_OPEN_LOOP
       // clang-format off
        uRef << _v, _w;
        const double theta = referenceState(2, 0);
        referenceModel << cos(theta), 0.0,
                          sin(theta), 0.0,
                                 0.0, 1.0;
        // clang-format on

        referenceState += (referenceModel * uRef) * dt;
        reference =
            T(state(2, 0)) * (referenceState - state(Eigen::seq(0, 2), 0));

        double xe = reference(0, 0), ye = reference(1, 0), te = reference(2, 0);
        double sigma1 = c1 * te + atan(ye), sigma2 = xe;

        // clang-format off
        Jn << 0.0, 1.0/(1.0 + ye*ye),  c1,
              1.0, 0.0              , 0.0; 

        // E <<  0.0, -(c1 + xe/(1+ye*ye)),
        //      -1.0, ye;
        // Manual Inv
        E <<  ye, (c1 + xe/(1+ye*ye)),
             1.0, 0.0;
        E = E / -(c1 + xe/(1+ye*ye));

        switching << eta1 * saturate(sigma1, phi1),
                     eta2 * saturate(sigma2, phi2);
        reference << _v * cos(te),
                     _v * sin(te),
                     _w;
        // clang-format on

        // u = -E.inverse() * (Jn * reference + switching);
        u = -E * (Jn * reference + switching);

        ControlStates_t cState = state(Eigen::seq(0, 2), 0);
#ifdef PURE_PURSUIT_ONLY
        u << _v, purePursuit(_v, cState);
        sigma1 = sigma2 = xe = ye = te = 0;
#endif // PURE_PURSUIT_ONLY
#ifdef RUN_OPEN_LOOP
        u << _v, _w;
        sigma1 = sigma2 = xe = ye = te = 0;
#endif // RUN_OPEN_LOOP

        // clang-format off
        Footprint_t auxFp = getCurrentFootprint(cState);
        controlStream << _timestamp / 1000.f << "," << u(0, 0) << ", "
                      << u(1, 0) << "," << xe << "," << ye << "," << te << ","
                      << sigma1 << "," << sigma2 << "," 
                      << auxFp(0, 0) << "," << auxFp(0, 1) << "," 
                      << auxFp(1, 0) << "," << auxFp(1, 1) << "," 
                      << auxFp(2, 0) << "," << auxFp(2, 1) << ","
                      << auxFp(3, 0) << "," << auxFp(3, 1) << ","
                      << auxFp(4, 0) << "," << auxFp(4, 1) << "\n";

        auxFp = getCurrentFootprint(referenceState);
        trajectoryStream << _timestamp / 1000.0 << "," 
                         << referenceState(0, 0) << "," 
                         << referenceState(1, 0) << ","
                         << referenceState(2, 0) << "," 
                         << _v << "," << _w << "," 
                         << auxFp(0, 0) << "," << auxFp(0, 1) << ","
                         << auxFp(1, 0) << "," << auxFp(1, 1) << ","
                         << auxFp(2, 0) << "," << auxFp(2, 1) << ","
                         << auxFp(3, 0) << "," << auxFp(3, 1) << ","
                         << auxFp(4, 0) << "," << auxFp(4, 1) << "\n";
        // clang-format on
        trajectoryStream.flush();
        controlStream.flush();

        return u;
    }

    Eigen::Matrix3d T(double _theta)
    {
        Eigen::Matrix3d rotation;
        // clang-format off
        rotation <<  cos(_theta), sin(_theta), 0.0,
                    -sin(_theta), cos(_theta), 0.0,
                             0.0,         0.0, 1.0;
        // clang-format on
        return rotation;
    }

    Eigen::Matrix2d rotate(double _theta)
    {
        Eigen::Matrix2d rot;
        _theta = 0;
        return rot;
    }

    Footprint_t getCurrentFootprint(ControlStates_t _pose)
    {
        Footprint_t rotatedFootprint;
        Eigen::Matrix2d rotation;

        // clang-format off
        rotation << cos(_pose(2,0)), -sin(_pose(2,0)),
                    sin(_pose(2,0)),  cos(_pose(2,0));
        // clang-format on
        Eigen::Matrix<double, 2, 1> xy = _pose(Eigen::seq(0, 1), 0);

        for (int n = 0; n < footprint.rows(); n++)
        {
            rotatedFootprint.row(n) =
                ((rotation * footprint.row(n).transpose()) + xy).transpose();
        }
        return rotatedFootprint;
    }
};

bool firstData = true;
void logGroundTruth(const double* _position, const double* _orientation,
                    const double* _velocity, unsigned long _timestamp)
{
    std::string filename = "data/groundTruth.csv";
    std::ofstream file;
    if (firstData)
    {
        firstData = false;
        file = std::ofstream(filename, std::ofstream::out);
        file << "t,x,y,theta,v,w\n";
    }
    else
    {
        file = std::ofstream(filename, std::ofstream::out | std::ofstream::app);
    }

    //     | ux vx wx |
    // R = | uy vy wy |
    //     | uz vz wz |
    //
    //     | 0 1 2 | 11 12 13
    // R = | 3 4 5 | 21 22 23
    //     | 6 7 8 | 31 32 33
    double theta = atan2(_orientation[3], _orientation[0]);

    // 0  1  2  3  4  5
    // vx vy vw wx wy wz
    double vx = _velocity[0], vy = _velocity[1];
    double v = sqrt(vx * vx + vy * vy), w = _velocity[5];

    // Eigen::Matrix3d R;
    // R << _orientation[0], _orientation[1], _orientation[2],
    //      _orientation[3], _orientation[4], _orientation[5],
    // _orientation[6], _orientation[7], _orientation[8];
    // std::cout << "theta = " << atan2(_orientation[3], _orientation[0])  <<
    // "\n";
    // << " | R =\n " << R << "\n";

    // clang-format off
    file << _timestamp / 1000.f << "," << 
            _position[X] << ", " << 
            _position[Y] << ", " << 
            theta << ", " << 
            v << ", " << 
            w << "\n";
    // clang-format on

    file.close();
}

int main(int argc, char** argv)
{
    Supervisor* robot = new Supervisor();
    Node* robotNode = robot->getSelf();
    int timeStep = (int)robot->getBasicTimeStep();
    unsigned long t = 0;

    Sensor sensors[2] = {Sensor(robot->getAccelerometer("accelerometer"),
                                robot->getGyro("gyro"), timeStep, true),
                         Sensor(robot->getPositionSensor("left wheel sensor"),
                                robot->getPositionSensor("right wheel sensor"),
                                timeStep, true)};

    EKF ekf(&sensors[1], &sensors[0], timeStep, robotNode);
    SMC controller(robot->getMotor("left wheel motor"),
                   robot->getMotor("right wheel motor"), &ekf, timeStep);

    float v = 0, w = 0.2;
    std::cout << "=== Config ===\n";
#ifdef PURE_PURSUIT_ONLY
    std::cout << "Pure Pursuit Only\n";
#endif
#ifdef RUN_OPEN_LOOP
    std::cout << "Open Loop\nv = " << targetLinearV << ", w = " << w << "\n";
#endif
#ifndef PURE_PURSUIT_ONLY
    std::cout << "SMC\nv = " << targetLinearV << "\n";
#endif
    std::cout << "Control Noise σ = " << controlStd << "\n";

    while (robot->step(timeStep) != -1)
    {
        t += timeStep;
        // Espera um segundo para iniciar
        if (t < 1 * 1000)
        {
            v = w = 0.0;
        }
        else if (t < 1.01 * 1000)
        {
            v = targetLinearV;
            w = 0.2;
        }

        logGroundTruth(robotNode->getPosition(), robotNode->getOrientation(),
                       robotNode->getVelocity(), t);
        controller.setMotorCommand(v, w, t);
    };

    delete robot;
    return 0;
}
