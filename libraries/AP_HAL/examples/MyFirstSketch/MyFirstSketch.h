#include <cstdint>
#include <AP_HAL/HAL.h>
class MyFirstSketch
{
    public:
        volatile uint32_t counter = 0;
        volatile uint32_t last_ms = 0;
        void timer_callback()
        {
            if (AP_HAL::millis() - last_ms >= 25)
            { 
                counter++;
                last_ms = AP_HAL::millis();
            }
        }
};