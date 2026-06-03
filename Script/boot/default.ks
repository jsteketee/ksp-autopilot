//=========================================
// Volume and Libs
//=========================================
switch to 0.
runPath ("Library/lib_location_constants").
runPath ("Library/lib_navball").
runPath ("Library/lib_beep").

print "Running default.ks".

stage.
sas on.
brakes on.




// lock throttle to 1.
// print "Starting Countdown".
// set i to 5.
// until i < 0 {
//   beep2().
//   print "countdown: " + i.
//   set i to i - 1.
//   wait 1.
// }
// // wait 10.
// // wait 10.

// print "Start Takeoff".
// wait 1.
// brakes off.
// stage.

// //== run auto pilot. Parameters ==
// // parameter mode.
// // parameter target_speed.
// // parameter target_alt.
// // parameter wp.
// // parameter disengage_distance.
// // parameter target_heading.

// run auto("takeoff", 250).
// run auto("waypoint,",200,200,location_constants:island_runway_09_start).
// // run auto("cruise_to",120,2600).
// // run auto("waypoint",80,500,location_constants:runway_start,0).
// // run auto("cruise_to", 120,3000).
// // run auto("cruise_to", 180,10000).
// run land.


// sas on.
// SET SHIP:CONTROL:NEUTRALIZE TO TRUE.

