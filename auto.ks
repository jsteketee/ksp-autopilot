//=========================================
// Auto.ks - wrapper program for loading libraries and calling autopilot.ks
// In the future this can hold more configuration information.
//=========================================


runPath ("Library/lib_location_constants.ks").
runPath ("Library/lib_navball.ks").

set ksp_airstrip_end to location_constants:runway_end.
set ksp_airstrip_start to location_constants:runway_start.
set WP_North to location_constants:runway_north_locator.
set WP_South to location_constants:runway_south_locator.
set WP_Center to location_constants:runway_center_locator.
set WP_Center to location_constants:runway_center_locator.

parameter mode is "cruise". //possible values are cruise, waypoint, land, takeoff, cruise_to
parameter target_speed is ship:airspeed.
parameter target_alt is ship:altitude.
parameter wp is WP_Center.
parameter disengage_distance is 25.
parameter target_heading is compass_for().



if mode = "land" set wp to location_constants:runway_start.

run autopilot(mode, target_speed,target_alt,wp,disengage_distance,target_heading).