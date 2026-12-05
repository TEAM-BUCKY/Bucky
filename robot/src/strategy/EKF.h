#ifndef ROBOT_EKF_H
#define ROBOT_EKF_H
#include <cstdint>

#include <strategy/DigitalField.h>
#include <helpers/math/Math.h>

struct State
{
    float ballX;
    float ballY;
    float ballSpeedX;
    float ballSpeedY;

    float robotX;
    float robotY;
    float robotTheta;
    float robotOmega;

    float speedX;
    float speedY;
};

struct EKFNoise
{
    float accel = 0.05f * 981.0f;
    float accelSpinGain = 0.5f;
    float angularAccel = 20.0f;
    float thetaDrift = 0.01f;
    float omegaInit = 1.0f;
    float ballAccel = 300.0f;
    float ballSpeedInit = 100.0f;
    float sonarPos = 3.0f;
    float compassTheta = 0.05f;
    float encoderSpeed = 5.0f;
    float encoderOmega = 0.2f;
    float irAngle = 0.1f;
    float irDistance = 5.0f;
    float irDistanceRel = 0.2f;
};

struct EKFModel
{
    float imuOffsetX = 0.0f;
    float imuOffsetY = 0.0f;
    float ballFrictionTau = 2.0f;
    float gateChi2 = 9.0f;
    uint8_t maxRejects = 10;
};

class EKF
{
    static constexpr std::size_t N = 10;
    enum Index : std::size_t { X = 0, Y = 1, THETA = 2, OMEGA = 3, VX = 4, VY = 5, BX = 6, BY = 7, BVX = 8, BVY = 9 };

    public:
    enum Sensor : uint8_t { SONAR_X, SONAR_Y, COMPASS, ENCODER, IR_ANGLE, IR_DISTANCE, SENSOR_COUNT };

    private:
    Math::Vector<N> x = {};
    Math::Matrix<N, N> stateCovariance = {};
    EKFNoise noise;
    EKFModel model;
    bool ballInitialized = false;

    uint8_t consecutiveRejects[SENSOR_COUNT] = {};
    uint32_t rejectCount[SENSOR_COUNT] = {};

    State state = {};

    bool updateScalar(const Math::Vector<N>& h, float innovation, float variance, Sensor sensor);
    bool updateIdentity(std::size_t i, float innovation, float variance, Sensor sensor);
    void syncState();

    public:
    void init(float robotX, float robotY, float robotTheta, float positionStd = 20.0f, float thetaStd = 0.3f);
    void setNoise(const EKFNoise& n) { noise = n; }
    void setModel(const EKFModel& m) { model = m; }

    void predict(float accelX_g, float accelY_g, float dt);

    void updatePosition(float robotX, float robotY);
    void updateHeading(float robotTheta);
    void updateSpeed(float speedX, float speedY, float omega);
    void updateBall(float angle, float distance);

    [[nodiscard]] const State& getState() const { return state; }
    [[nodiscard]] const Math::Matrix<N, N>& getCovariance() const { return stateCovariance; }
    [[nodiscard]] uint32_t getRejectCount(const Sensor sensor) const { return rejectCount[sensor]; }
    void writeTo(DigitalField& field) const;
};


#endif
