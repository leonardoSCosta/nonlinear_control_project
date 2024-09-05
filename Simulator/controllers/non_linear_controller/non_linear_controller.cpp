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
#define MAX_SIM_TIME (20000)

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

#define ACCELEROMETER_ID 0
#define GYROSCOPE_ID 1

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

#define NUM_STATES 5
#define NUM_CONTROL 2
#define NUM_SENSORS 2

#define WHEEL_RADIUS (0.07874f)
#define WHEEL_DISTANCE (0.175 * 2.0)

typedef Eigen::Matrix<double, 2, 1> Control_t;
typedef Eigen::Matrix<double, 5, 1> States_t;
typedef Eigen::Matrix<double, 3, 1> ControlStates_t;
typedef Eigen::Matrix<double, 5, 5> A_t;
typedef Eigen::Matrix<double, 5, 2> B_t;
typedef Eigen::Matrix<double, 5, 5> P_t;
typedef Eigen::Matrix<double, 5, 5> Q_t;

#define FULL_STATE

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
    std::normal_distribution<double> accNoise{0, 1e0};
    std::normal_distribution<double> gyroNoise{0, 1e-2};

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
            file << "v,w\n";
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

        Aj << 0, 0, 0, dt, 0, //-sin(θ) ω t
              0, 0, 0, dt, 0, // cos(θ) ω t
              0, 0, 0,  0, 0,
              0, 0, 0,  0, 0,
              0, 0, 0,  0, 0;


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

        Q << 1e-5,    0,    0,    0,    0,
                0, 1e-5,    0,    0,    0,
                0,    0, 1e-4,    0,    0,
                0,    0,    0, 1e-4,    0,
                0,    0,    0,    0, 1e-5;
        P = Q; //*1e15;
        K.setZero();

#ifdef FULL_STATE
        R << 1e-4,    0,    0,    0,    0,    0,    0, // IMU[x]     
                0, 1e-4,    0,    0,    0,    0,    0, // IMU[y]     
                0,    0, 1e-4,    0,    0,    0,    0, // IMU[θ]     
                0,    0,    0, 1e-3,    0,    0,    0, // IMU[v]     
                0,    0,    0,    0, 2e-5,    0,    0, // IMU[ω]     
                0,    0,    0,    0,    0, 2e-4,    0, // ENCODER[v] 
                0,    0,    0,    0,    0,    0, 1e-3; // ENCODER[ω] 
#else
        Renc << 2e-4, 0,
                0   , 1e-3;
        Rimu << 1e-3, 0,
                0   , 2e-5;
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

        // if (_timestamp % 500 == 0)
        {
            imu->updateIntegral(x(3, 0));
        }
        logData(x, _timestamp, "ekf");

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
        Aj(0, 3) = -sin(x(2, 0)) * x(4, 0) * dt;
        Aj(1, 3) = cos(x(2, 0)) * x(4, 0) * dt;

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
        controlStream << "t,v,w,xe,ye,thetae,sigma1,sigma2\n";
        trajectoryStream << "t,x,y,theta,v,w\n";
        state.setZero();

        std::vector<double> X = {0.1, 0.4, 1.2, 1.8, 2.0}; // must be increasing
        std::vector<double> Y = {0.1, 0.7, 0.6, 1.1, 0.9};
        splinePath.set_points(X, Y, tk::spline::spline_type::cspline);

        auto pathStream = std::ofstream("data/path.csv", std::ofstream::out);
        pathStream << "x,y\n";

        double y;
        for (double x = X.at(0); x < *(X.end() - 1); x += 0.1)
        {
            y = splinePath(x);
            pathX.push_back(x);
            pathY.push_back(y);
            pathStream << x << "," << y << "\n";
        }
        pathStream.close();
        referenceState << pathX.at(0), pathY.at(0),
            atan2(pathY.at(0), pathX.at(0));
        pathIndex = 0;
    }
    ~SMC()
    {
        controlStream.close();
        trajectoryStream.close();
    }

    void setMotorCommand(float _v, float _w, unsigned long _timestamp)
    {
        Control_t u = computeU(_v, _w, _timestamp);
        // u << _v, _w;
        state = ekf->run(saturate(u(0, 0), 0.5), saturate(u(1, 0), 1.0),
                         _timestamp);

        u(0, 0) += controlNoise(generator);
        u(1, 0) += controlNoise(generator);

        float v1 = u(0, 0) - u(1, 0) * wheelDistance / 2,
              v2 = u(0, 0) + u(1, 0) * wheelDistance / 2;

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
    bool firstData;
    std::default_random_engine generator;
    std::normal_distribution<double> controlNoise{0, 1e-2};

    // float phi = 0.01;                /**< $\phi$ */
    // static constexpr float k = 1;    /**< $k$ */
    // static constexpr float beta = 0; /**< $\beta$ */
    // float l = 0.2;                   /**< $l$ */
    // float thetaE;                    /**< $\theta_e$ */
    // float c;
    // float d;
    // float vx, u, dt;
    States_t state;
    ControlStates_t referenceState;
    float dt;
    float eta1 = 15.2;
    float eta2 = 10.1;
    static constexpr float epsilon = 2.0;
    static constexpr float c1 = 1.0;
    static constexpr float phi1 = 0.05;
    static constexpr float phi2 = 0.01;

    tk::spline splinePath;
    std::vector<double> pathX, pathY;
    size_t pathIndex;

    std::ofstream controlStream, trajectoryStream;

    float saturate(float _val, float _max)
    {
        return fmax(fmin(_val, _max), -_max);
    }

    Control_t computeU(float _v, float _w, unsigned long _timestamp)
    {
        Control_t uRef, u, switching;
        ControlStates_t reference;
        Eigen::Matrix2d E;
        Eigen::Matrix<double, NUM_CONTROL, 3> Jn;
        Eigen::Matrix<double, 3, 2> referenceModel;

        const double x = referenceState(0, 0), y = referenceState(1, 0),
                     theta = referenceState(2, 0);

        double alpha = atan2(pathY.at(pathIndex) - y + 1e-6,
                             pathX.at(pathIndex) - x + 1e-6) -
                       theta;
        if (isnan(alpha))
            alpha = 0;

        float dist = sqrt(pow(x - pathX.at(pathIndex), 2) +
                          pow(y - pathY.at(pathIndex), 2));
        double kappa = 2.0 * sin(alpha) / dist;
        if (isnan(kappa))
            kappa = 0;

        std::cout << "(Alpha, Kappa) = (" << alpha << ", " << kappa << ")\n";
        _w = kappa * _v;

        // clang-format off
        if (pathIndex == pathX.size() - 1)
        {
            _v = _w = 0;
        }
        uRef << _v,
                _w;
        referenceModel << cos(theta), 0.0,
                          sin(theta), 0.0,
                                 0.0, 1.0;
        // clang-format on

        referenceState += (referenceModel * uRef) * dt;

        // float dist =
        //     (referenceState(Eigen::seq(0, 1), 0) - state(Eigen::seq(0, 1),
        //     0))
        //         .norm();
        if (dist < 0.1)
        {
            pathIndex++;
            pathIndex = std::min(pathIndex, pathX.size() - 1);
        }


        // double theta = referenceState(2, 0);
        // while (theta > M_PI)
        //     theta -= 2*M_PI;
        // while (theta < M_PI)
        //     theta += 2*M_PI;

        trajectoryStream << _timestamp / 1000.0 << "," << referenceState(0, 0)
                         << "," << referenceState(1, 0) << ","
                         << referenceState(2, 0) << "," << _v << "," << _w
                         << "\n";
        trajectoryStream.flush();

        reference =
            T(state(2, 0)) * (referenceState - state(Eigen::seq(0, 2), 0));

        const double xe = reference(0, 0), ye = reference(1, 0),
                     te = reference(2, 0);
        const double sigma1 = c1 * te + atan(ye), sigma2 = xe;

        // clang-format off
        Jn << 0.0, 1.0/(1.0 + ye*ye),  c1,
              1.0, 0.0              , 0.0; 

        E <<  0.0, -(c1 + xe/(1+ye*ye)),
             -1.0, ye;

        switching << eta1 * saturate(sigma1, phi1),
                     eta2 * saturate(sigma2, phi2);
        // clang-format on

        reference << _v * cos(te), _v * sin(te), _w;

        u = -E.inverse() * (Jn * reference + switching);

        controlStream << _timestamp / 1000.f << "," << u(0, 0) << ", "
                      << u(1, 0) << "," << xe << "," << ye << "," << te << ","
                      << sigma1 << "," << sigma2 << "\n";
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
    // while (theta > 2.0 * M_PI)
    //     theta -= 2.0 * M_PI;
    // while (theta < 2.0 * M_PI)
    //     theta += 2.0 * M_PI;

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
    std::cout << "Timestep = " << timeStep << "\n";

    unsigned long t = 0, tSwitch = 0;

    Sensor sensors[2] = {Sensor(robot->getAccelerometer("accelerometer"),
                                robot->getGyro("gyro"), timeStep, true),
                         Sensor(robot->getPositionSensor("left wheel sensor"),
                                robot->getPositionSensor("right wheel sensor"),
                                timeStep, true)};

    EKF ekf(&sensors[1], &sensors[0], timeStep, robotNode);

    SMC controller(robot->getMotor("left wheel motor"),
                   robot->getMotor("right wheel motor"), &ekf, timeStep);

    float v = 0, w = 0;
    std::default_random_engine generator;
    std::uniform_real_distribution<double> controlV{0, 0.5};
    std::uniform_real_distribution<double> controlW{-1, 1};

    // std::vector<double> X = {0.1, 0.4, 1.2, 1.8, 2.0}; // must be increasing
    // std::vector<double> Y = {0.1, 0.7, 0.6, 1.1, 0.9};
    // default cubic spline (C^2) with natural boundary conditions (f''=0)
    // tk::spline s(X, Y); // X needs to be strictly increasing
    // std::cout << "Spline\nx,y\n";
    // for(float x = 0.1; x <= 2.0; x += 0.01)
    // {
    //     std::cout << x << "," << s(x) << "\n";
    // }
    // std::cout << "==========\n";

    while (robot->step(timeStep) != -1)
    {
        t += timeStep;
        if (t < 1 * 1000)
        {
            v = w = 0.0;
        }
        else if (t < 1.01 * 1000)
        {
            v = 0.25, w = 0.5;
        }

        if (t % 3000 == 0 && t > tSwitch + 1000)
        {
            tSwitch = t;
            w = -w;
            // v = controlV(generator);
            // w = controlW(generator);
        }

        logGroundTruth(robotNode->getPosition(), robotNode->getOrientation(),
                       robotNode->getVelocity(), t);
        controller.setMotorCommand(v, w, t);
    };

    delete robot;
    return 0;
}
