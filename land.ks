//=========================================
// Raw1.ks - A program for stablizing a plane using raw PID control by controlling angular velocity
//=========================================
//This program is a starting place for more complicated plane auto pilots.
//This auto pilot will maintain the ships current alt, spd, and perform turns to a specified heading.

// parameter target_speed is ship:airspeed.
// parameter target_alt is ship:altitude.
// parameter disengage_distance is 0. //if 0 assume wp is off
// parameter wp is GEOPOSITION.
// parameter mode is "cruise". //possible values are cruise, waypoint, land
runPath ("Library/lib_location_constants.ks").
runPath ("Library/lib_navball.ks").

//Locations
//This stuff should be the same for most plane auto pilots
set ksp_airstrip_end to location_constants:runway_end.
set ksp_airstrip_start to location_constants:runway_start.
set WP_North to location_constants:runway_north_locator.
set WP_South to location_constants:runway_south_locator.
set WP_Center to location_constants:runway_center_locator.



run auto("waypoint", 250,4000,WP_North,1000).
run auto("waypoint", 250,4000,WP_Center,4000).
run auto("land", 200,2500,ksp_airstrip_start,0).

// parameter mode is "cruise". //possible values are cruise, waypoint, land, takeoff
// parameter target_speed is ship:airspeed.
// parameter target_alt is ship:altitude.
// parameter wp is WP_Center.
// parameter disengage_distance is 25.






//Program End
print "program complete".
SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.

