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

parameter mode is "waypoint". //possible values are cruise, waypoint, land, takeoff, cruise_to
parameter target_speed is 250.
parameter target_alt is 5000.
parameter wp is allWaypoints()[0]:geoposition.
parameter disengage_distance is 0.
parameter target_heading is compass_for().




run autopilot("waypoint", target_speed,target_alt,wp,disengage_distance,target_heading).