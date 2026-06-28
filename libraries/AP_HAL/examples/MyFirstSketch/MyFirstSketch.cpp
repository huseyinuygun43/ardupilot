/*
  My first ArduPilot example sketch.

  Minimal skeleton: prints a counter and the elapsed time once per second.
  Extend the loop() body below with your own logic.
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <SITL/SITL.h>
#include <AP_RTC/AP_RTC.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include "MyFirstSketch.h"



void setup(); //this for setup
void loop(); //this continuos for get gps raw

// Reference to the board-specific HAL (console, scheduler, sensors, ...).
const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static AP_BoardConfig board_config; //set board_config

GCS_Dummy _gcs; //create virtual gcs

//if simulation is enable, created object of SIM, baro and scheduler 
#if AP_SIM_ENABLED
SITL::SIM sitl;
AP_Baro baro;
AP_Scheduler scheduler;
#endif

//active real time clock
#if AP_RTC_ENABLED
AP_RTC rtc;
#endif

//active black box
#if HAL_LOGGING_ENABLED
AP_Logger logger;
#endif

//created object of gps and serial_manager
static AP_GPS gps;
static AP_SerialManager serial_manager;
static MyFirstSketch number;

// Called once at boot.
void setup()
{
    hal.console->printf("MyFirstSketch starting\n");

    
    
    #if AP_SIM_ENABLED
    sitl.init();
    #endif

    board_config.init();

    serial_manager.init();
    gps.init();

    hal.scheduler->register_timer_process(FUNCTOR_BIND(&number, &MyFirstSketch::timer_callback, void));
}

void print_latlon(AP_HAL::BetterStream *s, int32_t lat_or_lon);
void print_latlon(AP_HAL::BetterStream *s, int32_t lat_or_lon)
{
    uint32_t dec_portion, frac_portion;
    uint32_t abs_lat_or_lon = labs(lat_or_lon);

    dec_portion = abs_lat_or_lon / 1e7;
    frac_portion = abs_lat_or_lon - dec_portion * 1e7;

    if(lat_or_lon < 0)
    {
        s->printf("-");
    }

    s->printf("%ld.%07ld",(long)dec_portion,(long)frac_portion);
}


// Called repeatedly forever by the HAL.
void loop()
{
     static uint32_t last_msg_ms;

    // Update GPS state based on possible bytes received from the module.
    gps.update();

    // If new GPS data is received, output its contents to the console
    // Here we rely on the time of the message in GPS class and the time of last message
    // saved in static variable last_msg_ms. When new message is received, the time
    // in GPS class will be updated.
    if (last_msg_ms != gps.last_message_time_ms()) 
    {
        // Reset the time of message
        last_msg_ms = gps.last_message_time_ms();

        // Acquire location
        const Location &loc = gps.location();

        // Print the contents of message
        hal.console->printf("Lat: ");
        print_latlon(hal.console, loc.lat);
        hal.console->printf(" Lon: ");
        print_latlon(hal.console, loc.lng);
        hal.console->printf(" Alt: %.2fm GSP: %.2fm/s CoG: %d SAT: %d TIM: %u/%lu STATUS: %u\n",
                            (double)(loc.alt * 0.01f),
                            (double)gps.ground_speed(),
                            (int)gps.ground_course(),
                            gps.num_sats(),
                            gps.time_week(),
                            (long unsigned int)gps.time_week_ms(),
                            unsigned(gps.status()));
    }
    hal.console->printf("counter=%u\n",number.counter);
    hal.scheduler->delay(1000);
}

AP_HAL_MAIN();
