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
    horse();
}

void skills() {

}
