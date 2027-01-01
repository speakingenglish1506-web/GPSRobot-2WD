#pragma once

struct StartAssist {
    bool started = false;
    bool finished = false;
    unsigned long since = 0;
};

int startupAssist(int duty, float target, float requested, float rpm,
                  unsigned long now, StartAssist &a);
