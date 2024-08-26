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
#include <eigen3/Eigen/src/Core/Matrix.h>

#include <fstream>
#include <iostream>
#include <limits>
#include <math.h>
#include <random>
#include <string>

// All the webots classes are defined in the "webots" namespace
using namespace webots;

// This is the main program of your controller.
// It creates an instance of your Robot instance, launches its
// function(s) and destroys it at the end of the execution.
// Note that only one instance of Robot should be created in
// a controller program.
// The arguments of the main function can be specified by the
// "controllerArgs" field of the Robot node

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

typedef Eigen::Matrix<double, 2, 1> Sensor_t;
typedef Eigen::Matrix<double, 2, 1> Control_t;
typedef Eigen::Matrix<double, 5, 1> States_t;
typedef Eigen::Matrix<double, 5, 5> A_t;
typedef Eigen::Matrix<double, 5, 2> B_t;
typedef Eigen::Matrix<double, 2, 5> H_t;
typedef Eigen::Matrix<double, 5, 5> P_t;
typedef Eigen::Matrix<double, 5, 5> Q_t;
typedef Eigen::Matrix<double, 2, 2> R_t;
typedef Eigen::Matrix<double, 5, 2> K_t;

class Sensor
{
public:
    Sensor(Accelerometer* _acc, Gyro* _gyro, int _timeStep, float _L, float _r,
           bool _log = false)
    {
        type = IMU;
        accelerometer = _acc;
        accelerometer->enable(_timeStep);
        gyroscope = _gyro;
        gyroscope->enable(_timeStep);

        logData = _log;
        firstData = true;
        wheelDistance = _L;
        wheelRadius = _r;
        d = theta = vx = vy = v = w = 0;
    }

    Sensor(PositionSensor* _left, PositionSensor* _right, int _timeStep,
           float _L, float _r, bool _log = false)
    {
        type = ENCODER;
        encoders[LEFT_W] = _left;
        encoders[RIGHT_W] = _right;
        encoders[LEFT_W]->enable(_timeStep);
        encoders[RIGHT_W]->enable(_timeStep);
        logData = _log;
        firstData = true;
        wheelDistance = _L;
        wheelRadius = _r;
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

    Sensor_t getReading()
    {
        Sensor_t reading;
        reading << v, w;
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

class SMC
{
public:
    SMC(Motor* _left, Motor* _right)
    {
        leftMotor = _left;
        rightMotor = _right;
        wheelRadius = 0.07874;
        wheelDistance = 0.175 * 2;
        firstData = true;

        leftMotor->setPosition(std::numeric_limits<double>::infinity());
        rightMotor->setPosition(std::numeric_limits<double>::infinity());
    }
    ~SMC()
    {
    }

    void setMotorCommand(float _v, float _w, unsigned long _timestamp)
    {
        std::string filename = "data/control.csv";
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

        file << _timestamp / 1000.f << "," << _v << ", " << _w << "\n";

        file.close();
        float v1 = _v - _w * wheelDistance / 2,
              v2 = _v + _w * wheelDistance / 2;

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
    float wheelRadius;
    float wheelDistance;
    bool firstData;

    float saturate(float _val, float _max)
    {
        return fmax(fmin(_val, _max), -_max);
    }
};

class EKF
{
public:
    EKF(Sensor* _encoder, Sensor* _imu, int _dt)
    {
        dt = _dt / 1000.0;
        encoder = _encoder;
        imu = _imu;
        firstData = 0;

        // clang-format off
        A << 1.0, 0.0, 0.0,  dt, 0.0, // cos(theta)*dt
             0.0, 1.0, 0.0,  dt, 0.0, // sin(theta)*dt
             0.0, 0.0, 1.0, 0.0,  dt,
             0.0, 0.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 0.0;

        Aj << 0, 0, 0, dt, 0, //-sin(theta)*w*dt
              0, 0, 0, dt, 0, // cos(theta)*w*dt
              0, 0, 0,  0, 0,
              0, 0, 0,  0, 0,
              0, 0, 0,  0, 0;

        x << 0, // x
             0, // y
             0, // theta
             0, // v
             0; // w
        xModel = xEnc = xImu = x;

        B << 0.0, 0.0,
             0.0, 0.0,
             0.0, 0.0,
             1.0, 0.0,
             0.0, 1.0;

        u << 0, // uv
             0; // uw

        H << 0.0, 0.0, 0.0, 1.0, 0.0,
             0.0, 0.0, 0.0, 0.0, 1.0;

        Q << 1e-4, 0   , 0   , 0   , 0,
             0   , 1e-4, 0   , 0   , 0,
             0   , 0   , 1e-4, 0   , 0,
             0   , 0   , 0   , 1e-5, 0,
             0   , 0   , 0   , 0   , 1e-3;
        P = Q*1e15;
        K.setZero();

        Renc << 1e-3, 0,
                0   , 1e-2;
        Rimu << 1e-4, 0,
                0   , 1e-3;

        I = Eigen::MatrixXd::Identity(5, 5);
        // clang-format on
    }

    States_t run(double _v, double _w, unsigned long _timestamp)
    {
        // std::cout << "P = \n" << P << "\n";
        predict(_v, _w, _timestamp);
        update(_timestamp);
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
    R_t Renc, Rimu;
    Eigen::Matrix<double, 5, 5> I;

    void predict(double _v, double _w, unsigned long _t)
    {
        u << _v, _w;
        A(0, 3) = cos(x(2, 0)) * dt;
        A(1, 3) = sin(x(2, 0)) * dt;
        Aj(0, 3) = -sin(x(2, 0)) * x(4, 0) * dt;
        Aj(1, 3) = cos(x(2, 0)) * x(4, 0) * dt;

        x = A * x + B * u;

        A(0, 3) = cos(xModel(2, 0)) * dt;
        A(1, 3) = sin(xModel(2, 0)) * dt;
        xModel = A * xModel + B * u;
        logData(xModel, _t, "math_model");

        P = Aj * P * Aj.transpose() + Q;
    }
    void update(unsigned long _t)
    {
        // Encoder
        z = encoder->getReading();
        K = P * H.transpose() * (H * P * H.transpose() + Renc).inverse();
        x = x + K * (z - H * x);
        P = (I - K * H) * P;

        A(0, 3) = cos(xEnc(2, 0)) * dt;
        A(1, 3) = sin(xEnc(2, 0)) * dt;
        xEnc = A * xEnc + B * z;
        logData(xEnc, _t, "encoder_model");

        // IMU
        z = imu->getReading();
        K = P * H.transpose() * (H * P * H.transpose() + Rimu).inverse();
        x = x + K * (z - H * x);
        P = (I - K * H) * P;

        A(0, 3) = cos(xImu(2, 0)) * dt;
        A(1, 3) = sin(xImu(2, 0)) * dt;
        xImu = A * xImu + B * z;
        logData(xImu, _t, "imu_model");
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

        // clang-format off
        file << _timestamp / 1000.f << "," << 
                _state(0, 0) << ", " << 
                _state(1, 0) << ", " << 
                _state(2, 0) << ", " << 
                _state(3, 0) << ", " << 
                _state(4, 0) << "\n";
        // clang-format on

        file.close();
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
    double v = sqrt(vx*vx + vy*vy), w = _velocity[5];

    // Eigen::Matrix3d R;
    // R << _orientation[0], _orientation[1], _orientation[2], 
    //      _orientation[3], _orientation[4], _orientation[5], 
         // _orientation[6], _orientation[7], _orientation[8];
    // std::cout << "theta = " << atan2(_orientation[3], _orientation[0])  << "\n";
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
    // Robot* robot = new Robot();
    // Para ler o ground truth
    Supervisor* robot = new Supervisor();
    Node* robotNode = robot->getSelf();
    // robotNode->getOrientation();
    // robotNode->getVelocity();

    int timeStep = (int)robot->getBasicTimeStep();
    std::cout << "Timestep = " << timeStep << "\n";

    unsigned long t = 0;

    SMC controller(robot->getMotor("left wheel motor"),
                   robot->getMotor("right wheel motor"));

    Sensor sensors[2] = {
        Sensor(robot->getAccelerometer("accelerometer"), robot->getGyro("gyro"),
               timeStep, controller.getWheelDistance(),
               controller.getWheelRadius(), true),
        Sensor(robot->getPositionSensor("left wheel sensor"),
               robot->getPositionSensor("right wheel sensor"), timeStep,
               controller.getWheelDistance(), controller.getWheelRadius(),
               true),
    };

    EKF ekf(&sensors[1], &sensors[0], timeStep);

    float v = 0.7, w = 0.2;

    while (robot->step(timeStep) != -1)
    {
        t += timeStep;
        if (t < 2 * 1000)
        {
            controller.setMotorCommand(0.0, 0.0, t);
            continue;
        }

        controller.setMotorCommand(v, w, t);

        for (int i = 0; i < 2; i++)
        {
            sensors[i].update(t);
        }
        // States_t xPred = ekf.run(v, w, t);
        ekf.run(v, w, t);
        logGroundTruth(robotNode->getPosition(), robotNode->getOrientation(),
                       robotNode->getVelocity(), t);

        if (t > 10 * 1000)
        {
            if (fabs(v) > 0.01)
            {
                v = v - 0.01 * v / fabs(v + 1e-6);
            }
            else
            {
                v = 0;
            }

            if (fabs(w) > 0.01)
            {
                w = w - 0.01;
            }
            else
            {
                w = 0;
            }
            controller.setMotorCommand(v, w, t);
        }
    };

    delete robot;
    return 0;
}
