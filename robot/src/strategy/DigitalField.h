#ifndef ROBOT_DIGITALFIELD_H
#define ROBOT_DIGITALFIELD_H


constexpr float FIELD_WIDTH = 122;
constexpr float FIELD_HEIGHT = 183;

constexpr float FIELD_SIDE = 30;

constexpr float GOAL_AREA = 45;
constexpr float GOAL_WIDTH = 45;

struct Point
{
    float x;
    float y;
};

struct DigitalField
{
    Point robot;
    Point opponent;

    Point ball;
};


#endif