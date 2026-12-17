#pragma once
#include "motion.h"

struct MyProgram : ml::Program {
    void runMyProgram() {
        // This sequence is dormant until cfg::Program and cfg::enable are set.
        tank(600,80);
        spin(90,70);
        line(400,80);
        tlineL(1,60);
        pivot(-90,60,ml::R);
        tank(-300,70);
    }
};
