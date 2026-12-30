/*
    autons.cpp

    Stores autons to be run in match. If adding autons do not forget to declare
    them and also add to the gui. Also don't forget to add to the switch witin 
    the autonomous section of main.cpp
*/

#include "main.h"
#include "includes.h"

using namespace zips;

void match(){
    chassis.setPose({0,0,0});
    setIntake(127);
    pros::delay(350);
    setIntake(0);
    chassis.driveDistance(-20, 90, 6.2, 4, {.onStart = horse});
    liftSetHeight(.5);
    pros::delay(250);
    liftScoreAndReset();
    pros::delay(200);
    chassis.driveToBackDistance(10, 8);
    liftSetHeight(.08);
    chassis.turnTo(145);
    chassis.driveDistance(-14, 145);
    chassis.driveDistance(-3, 150, 12, 12, {.onExit = [] { clamp.set_value(true); }});
    pros::delay(250);
    chassis.driveDistance(18, 145, {.onStart = [] {liftSetHeight(1.5);}});
    chassis.turnTo(90);
    chassis.driveToBackDistance(5, -5);
    liftScoreAndReset();
}

void skills() {

}
