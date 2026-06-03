function pitch_for {
  parameter ves is ship,thing is "default".

  local pointing is ves:facing:forevector.
  if not thing:istype("string") {
    set pointing to type_to_vector(ves,thing).
  }

  return 90 - vang(ves:up:vector, pointing).
}
function roll_for {
  parameter ves is ship,thing is "default".

  local pointing is ves:facing.
  if not thing:istype("string") {
    if thing:istype("vessel") or pointing:istype("part") {
      set pointing to thing:facing.
    } else if thing:istype("direction") {
      set pointing to thing.
    } else {
      print "type: " + thing:typename + " is not recognized by roll_for".
    }
  }

  if vang(pointing:topvector,ves:up:vector) < 0.2 {//this is the dead zone for roll when within 0.2 degrees of vertical
    return 0.
  } else {
    local trig_x is vdot(pointing:topvector,ves:up:vector).
    local vec_y is vcrs(ves:up:vector,ves:facing:forevector).
    local trig_y is vdot(pointing:topvector,vec_y).
    return arctan2(trig_y,trig_x).
  }
}
function east_for {
  parameter ves is ship.

  return vcrs(ves:up:vector, ves:north:vector).
}
function compass_for {
  parameter ves is ship,thing is "default".
  local pointing is ves:facing:forevector.
  if not thing:istype("string") {
    set pointing to type_to_vector(ves,thing).
  }
  local east is east_for(ves).
  local trig_x is vdot(ves:north:vector, pointing).
  local trig_y is vdot(east, pointing).
  local result is arctan2(trig_y, trig_x).
  if result < 0 {
    return 360 + result.
  } else {
    return result.
  }
}
//Now I want this program to navigate to a speicic geolocation. 
//Write a function to determine the pitch, and yaw setpoints to reach a target lat/lon/alt
//pitch setpoint will be a nested pid controller. 
clearscreen.
print "starting raw control".
print "enter sas to exit.".
sas off.
unlock steering.
lock throttle to 1.

//Locations
set alt1 to 5000.
set land1 to Kerbin:GeoPositionLatLng(-0.0629924, -74.6187).
set land2 to Kerbin:GeoPositionLatLng(-0.0968, -74.6187).
set land3 to Kerbin:GeoPositionLatLng(-0.0486, -74.7247).
set t to land3.

//PID loop setup
SET PID_pitch TO PIDLOOP(0.05, 0.04, 0.05,-1,1,0.01).
SET PID_roll TO PIDLOOP(0.01, 0.002, 0.01,-1,1,0.01).
SET PID_yaw TO PIDLOOP(0.05, 0.01, 0.05,-1,1,0.01).
SET PID_yaw:SETPOINT TO t:heading.
set PID_alt to PIDLOOP(0.05, 0.003, 0.0).
set PID_alt:SETPOINT to alt1.


//leg 1
set t0 to TIME:SECONDS.
until sas {
    
    //correct roll first, then pitch and yaw only if roll error is small.
    set ship:control:roll to MIN(1, MAX(-1, PID_roll:UPDATE(TIME:SECONDS, roll_for))).
    if abs(PID_Roll:error) < 5{
        set ship:control:pitch to MIN(1, MAX(-1, PID_pitch:UPDATE(TIME:SECONDS, pitch_for))).
        set ship:control:yaw to MIN(1, MAX(-1, PID_yaw:UPDATE(TIME:SECONDS, compass_for))).      
    }
    if TIME:SECONDS - t0 > 0.15 {
        print_pid_state().
        set PID_pitch:SETPOINT to MIN(30, MAX(-60, PID_alt:UPDATE(TIME:SECONDS, ship:altitude))).
        set t0 to TIME:SECONDS.
    }
    wait 0.01.
}

//leg 2




//leg3

























SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.