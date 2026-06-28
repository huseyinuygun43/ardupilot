#include "mode.h"
#include "Plane.h"

// ./arduplane --model=plane -I1 --home=39.4408663,29.9852514,0,0

// Parametreler SubGroup
const AP_Param::GroupInfo ModeBerkant::var_info[] = {

    // PARAMETRE ADININ UZUNLUĞU MAKSIMUM 16 KARAKTER OLABILIR!!!!
    // main group uzunluğu + subgroup uzunluğu < 16
    // "Berk_"+ var ismi <16
    // Yani var ismin < 11

    // enlem
    AP_GROUPINFO("AngleDi", 1, ModeBerkant, dive_angle, 4500),
    // yükseklik
    AP_GROUPINFO("height", 2, ModeBerkant, height, 120),

    AP_GROUPEND};

const uint16_t IdleRadius = 50;

ModeBerkant::ModeBerkant()
    : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool ModeBerkant::_enter()
{
    printf("current angle dive %f\n", (float)dive_angle / 100);

    printf("current height %dM\n ", (int)height);

    if (!pointSet)
    {
        // hedef noktam yok o yüzden
        //  etrafında dön
        plane.do_loiter_at_location();
        // Zero indicates to use WP_LOITER_RAD
        plane.update_loiter(IdleRadius);
    }
    current_state = Control_state::configure_waypoint;
    plane.loiter_angle_reset();
    return true;
}
void ModeBerkant::_exit()
{
    pointSet = false;
}
void ModeBerkant::update()
{
    if (!pointSet)
    {
        // hedef nokta gönderilmediyse etrafında dönemye devam et
        plane.update_loiter(IdleRadius);
        return;
    }
    switch (current_state)
    {

    case Control_state::configure_waypoint:
    {
        plane.prev_WP_loc = plane.current_loc;
        plane.next_WP_loc = Target_location;
        current_state = Control_state::go_to_waypoint;
        break;
    }
    case Control_state::go_to_waypoint:
    {
        plane.setup_turn_angle();
        plane.update_loiter(2);
        float bearingDif2 = float(plane.current_loc.get_bearing_to(Target_location)) / 100;
        float planeBearing = plane.ahrs.yaw_sensor / 100;
        // eğer uçağım direkt olarak waypointe bakıyorsa,
        //  yada waypointe olan uzaklığım 130 metreden azsa
        if ((abs(bearingDif2 - planeBearing) < 2 || plane.current_loc.get_distance(Target_location) < 150))
        {
            current_state = Control_state::get_ready_to_die;
        }
        break;
    }
    case Control_state::get_ready_to_die:
    {
        if (plane.current_loc.get_distance(Target_location) < 100)
        {
            // artık dalma vakti
            // otonom kontrolü durma
            plane.loiter_angle_reset();
            plane.nav_controller->set_data_is_stale();

            plane.TECS_controller.reset();
            current_state = Control_state::dive_waypoint;
        }
        else
        {
            // Gps Tracki bırak uçağın burnunu noktaya çevir
            plane.nav_controller->update_heading_hold(plane.current_loc.get_bearing_to(Target_location));
        }
        break;
    }
    case Control_state::dive_waypoint:
    {

        plane.nav_controller->update_heading_hold(plane.current_loc.get_bearing_to(Target_location));
        // plane.nav_roll_cd = 0;
        plane.nav_pitch_cd = -(dive_angle * 100); // -4500 => -45 derece
        plane.update_load_factor();

        float heightTerrain = 0;
        // plane.terrain.height_above_terrain(heightTerrain, true);
        heightTerrain = plane.current_loc.alt / 100;
        if (heightTerrain < 30)
        {
            // uçak 30 metrenin altına düştü ise burnu yukarı kaldır
            current_state = Control_state::un_dive_waypoint;
        }
        break;
    }
    case Control_state::un_dive_waypoint:
    {

        plane.nav_pitch_cd = 4500;
        plane.update_load_factor();
        float heightTerrain = 0;
        //plane.terrain.height_above_terrain(heightTerrain, true);
        heightTerrain = plane.current_loc.alt / 100;
        if (heightTerrain > 120)
        {
            // uçak 60 metrenin üstüne çıktı mı
            current_state = Control_state::return_home;
        }
        break;
    }
    case Control_state::return_home:
    {

        // plane.do_RTL(20000);
        plane.update_loiter(IdleRadius);
        break;
    }
    }

    if (current_state != Control_state::dive_waypoint && current_state != Control_state::un_dive_waypoint)
    {
        /// OTONOM modlarda roll pitch hesaplama
        /// eğer manuel olarak bu dereceler kullanılacaksa
        /// bu fonksiyonların çağırılmaması gerekiyor
        /// sadece otonom hareketlerde çağırılması gerekiyor.
        plane.calc_nav_roll();
        plane.calc_nav_pitch();
    }
    plane.calc_throttle();
}

void ModeBerkant::run()
{
    // Run base class function and then output throttle
    Mode::run();
}
