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
    chassis.driveToBackDistance(10, 6);
    liftSetHeight(0.05);
    chassis.turnTo(145);
    chassis.driveDistance(-14, 145);
    chassis.driveDistance(-3, 150, 12, 12, {.onExit = [] { clamp.set_value(true); }});
    pros::delay(150);
    chassis.driveDistance(18, 145, {.onStart = [] {liftSetHeight(1.5);}});
    chassis.turnTo(90);
    chassis.driveToBackDistance(5, -5);
    liftScoreAndReset();
    
    chassis.driveToBackDistance(23, 19);
    chassis.turnTo(45);
    chassis.driveDistance(-22, 45, 6, 5);
    chassis.driveDistance(-6, 45, 1.5, 1.5);
    clamp.set_value(true);
    chassis.driveDistance(26, 45, 6, 6, {.onStart = [] {liftSetHeight(2.5);}});
    chassis.turnTo(90);
    chassis.driveDistance(-12, 90, 6, 6);
    liftSetHeight(2.5);
    //liftScoreAndReset();

}

void skills() {

}
