//Libraries 
runPath ("Library/lib_location_constants").
runPath ("Library/lib_navball").
runPath ("Library/lib_beep").

set ksc_airstrip_end to location_constants:runway_end.
set ksc_airstrip_start to location_constants:runway_start.
set ksc_landing_wp1 to location_constants:runway_north_locator.
set ksc_landing_wp2 to location_constants:runway_south_locator.
set WP_Center to location_constants:runway_center_locator.



run auto("waypointsALLWAYPOINTS()[0])
//start of program
// clearscreen.
// print ship:airspeed.


// beep1().
// wait 1.
// beep2().
// wait 1.
// startup_beep().

// set target_heading to 90.




// until ship:airspeed < 0{
// clearscreen.
// print get_centerline_deviation.
// // print location_constants:runway_start:distance.

  





// // wait 0.1.
// // }
// print ship:engines[0].

// ship:engines[0]:shutdown().

  
// //   // print ksc_airstrip_start:distance.
// //   // print ksc_airstrip_end:distance.
// //   // set x to ksc_airstrip_start:distance + ksc_airstrip_end:distance.
//   // print x.

  

//   // print "lat: "+round(ship:geoposition:lat,6).
//   // print "lng: "+round(ship:geoposition:lng,6).
//   // print "deviation.  " + get_centerline_deviation().
//   // print "deviation1. " + get_centerline_deviation1().
//   // print "".
//   // set x to ksc_airstrip_start:distance-geoPosition:distance.
//   // print "distance to ksc start"+x.

//   // set t to x:terrainheight.
//   // set a to ship:altitude - t.
//   // print "SHIP:GEOPOSITION:distance "+ x:distance.
//   // print "Altitude: "+ship:altitude.
//   // print "Terrain Height:"+ t.
//   // print "alt over terrain" + a.





function get_centerline_deviation{
  local lat is geoPosition:lat.
  local lng is geoposition:lng.
  local exp_lat to (lng*-0.00800640) - 0.64706.
  local t is Kerbin:GeoPositionLatLng(exp_lat	,lng).
  local val is t:distance - geoPosition:distance.
  if lat - exp_lat > 0 return val.
  else return val*-1.
}