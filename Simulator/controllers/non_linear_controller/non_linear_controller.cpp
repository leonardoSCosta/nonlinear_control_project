// File:          non_linear_controller.cpp
// Date:
// Description:
// Author:
// Modifications:

// You may need to add webots include files such as
// <webots/DistanceSensor.hpp>, <webots/Motor.hpp>, etc.
// and/or to add some other includes
#include <webots/Accelerometer.hpp>
#include <webots/Gyro.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/Robot.hpp>

#include <iostream>
#include <limits>
#include <math.h>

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

typedef enum SENSOR_TYPE_t
{
    ACCELEROMETER = 1,
    GYROSCOPE,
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

class Sensor
{
public:
    Sensor(Accelerometer* _acc, int _timeStep)
    {
        type = ACCELEROMETER;
        accelerometer = _acc;
        accelerometer->enable(_timeStep);
    }

    Sensor(Gyro* _gyro, int _timeStep)
    {
        type = GYROSCOPE;
        gyroscope = _gyro;
        gyroscope->enable(_timeStep);
    }

    Sensor(PositionSensor* _left, PositionSensor* _right, int _timeStep)
    {
        type = ENCODER;
        encoders[LEFT_W] = _left;
        encoders[RIGHT_W] = _right;
        encoders[LEFT_W]->enable(_timeStep);
        encoders[RIGHT_W]->enable(_timeStep);
    }

    ~Sensor()
    {
    }

    void update()
    {
        switch (type)
        {
        case ACCELEROMETER: {
            readings = accelerometer->getValues();
        }
        break;
        case GYROSCOPE: {
            readings = gyroscope->getValues();
        }
        break;
        case ENCODER: {
            for (int i = LEFT_W; i < N_WHEELS; i++)
            {
                readingsV[i] = encoders[i]->getValue();
            }
        }
        break;
        }
    }

private:
    SENSOR_TYPE_t type;
    Accelerometer* accelerometer;
    Gyro* gyroscope;
    PositionSensor* encoders[N_WHEELS];
    const double* readings;
    double readingsV[N_WHEELS];
};

class SMC
{
public:
    SMC(Motor* _left, Motor* _right)
    {
        leftMotor = _left;
        rightMotor = _right;
        wheelRadius = 0.07874;

        leftMotor->setPosition(std::numeric_limits<double>::infinity());
        rightMotor->setPosition(std::numeric_limits<double>::infinity());
    }
    ~SMC()
    {
    }

    void setMotorCommand(float _v1, float _v2)
    {
        // vi = K * ui, K = 0.07874
        leftMotor->setVelocity(saturate(_v1 / wheelRadius, 10));
        rightMotor->setVelocity(saturate(_v2 / wheelRadius, 10));
    }

    float maxV() const
    {
        return 10 * wheelRadius;
    }

private:
    Motor* leftMotor;
    Motor* rightMotor;
    float wheelRadius;

    float saturate(float _val, float _max)
    {
        return fmax(fmin(_val, _max), -_max);
    }
};

int main(int argc, char** argv)
{
    // create the Robot instance.
    Robot* robot = new Robot();

    // get the time step of the current world.
    int timeStep = (int)robot->getBasicTimeStep();
    unsigned long t = 0;

    // You should insert a getDevice-like function in order to get the
    // instance of a device of the robot. Something like:
    SMC controller(robot->getMotor("left wheel motor"),
                   robot->getMotor("right wheel motor"));

    Accelerometer* acc = robot->getAccelerometer("accelerometer");
    Gyro* gyro = robot->getGyro("gyro");
    PositionSensor* encoders[N_WHEELS] = {
        robot->getPositionSensor("left wheel sensor"),
        robot->getPositionSensor("right wheel sensor")};

    acc->enable(timeStep);
    gyro->enable(timeStep);
    encoders[LEFT_W]->enable(timeStep);
    encoders[RIGHT_W]->enable(timeStep);

    // Main loop:
    // - perform simulation steps until Webots is stopping the controller
    const double *accValues, *gyroValues;
    double encoderValues[N_WHEELS] = {0, 0};
    float v = 1.0;

    while (robot->step(timeStep) != -1)
    {
        t += timeStep;

        controller.setMotorCommand(1.0, 0.7);

        accValues = acc->getValues();
        gyroValues = gyro->getValues();
        encoderValues[LEFT_W] = encoders[LEFT_W]->getValue();
        encoderValues[RIGHT_W] = encoders[RIGHT_W]->getValue();

        std::cout << "Acelerometer(x, y, z) = (" << accValues[X] << ", "
                  << accValues[Y] << ", " << accValues[Z] << ") m/s²\n";
        std::cout << "Gyroscope(x, y, z) = (" << gyroValues[X] << ", "
                  << gyroValues[Y] << ", " << gyroValues[Z] << ") rad/s\n";
        std::cout << "Encoder(L, R) = (" << encoderValues[LEFT_W] << ", "
                  << encoderValues[RIGHT_W] << ") rad\n";

        if (t > 5 * 1000)
        {
            if (fabs(v) > 0.01)
            {
                v = v - 0.01;
            }
            else
            {
                v = 0;
            }
            controller.setMotorCommand(v, v);
        }
    };

    delete robot;
    return 0;
}
