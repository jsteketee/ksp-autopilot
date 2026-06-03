// TO DO 
// 1. Check locations of new start and endpoints
// 2. Display waypoint name in terminal

//=========================================
// Raw1.ks - A program for stablizing a plane using raw PID control by controlling angular velocity
//=========================================
//This program is a starting place for more complicated plane auto pilots.
//This auto pilot will control the the ships alt, spd, and perform turns to a specified heading

//=========================================
// Libraries
//=========================================
runPath ("Library/lib_location_constants.ks").
runPath ("Library/lib_navball.ks").
runPath ("Library/lib_beep").

//=========================================
// Handy Locations
//=========================================
set ksp_airstrip_end to location_constants:runway_end.
set ksp_airstrip_start to location_constants:runway_start.
set WP_North to location_constants:runway_north_locator.
set WP_South to location_constants:runway_south_locator.
set WP_Center to location_constants:runway_center_locator.

//=========================================
// Handy Variables
//=========================================
lock distance_to_start to ksp_airstrip_start:distance-geoPosition:distance.
lock distance_to_end to ksp_airstrip_end:distance-geoPosition:distance + 400. //accounts for rw bump.

//Angular velocity for each axis
lock av_roll to -1*VDOT(SHIP:FACING:FOREVECTOR,SHIP:ANGULARVEL).//ROLL
lock av_yaw to -1*VDOT(SHIP:FACING:TOPVECTOR,SHIP:ANGULARVEL).//Yaw
lock av_pitch to -1*VDOT(SHIP:FACING:STARVECTOR,SHIP:ANGULARVEL).//PITCH

lock roll to roll_for().
lock pitch to pitch_for().
lock compass to compass_for().

//=========================================
// Parameters passed into program
//=========================================
parameter mode.
parameter target_speed.
parameter target_alt.
parameter wp.
parameter disengage_distance.
parameter target_heading.

//=========================================
// Configure Initial State
//=========================================
set state to "flying".
set t0 to TIME:SECONDS.//for terminal loop
set cruiseToTimer to TIME:SECONDS. // for cruise to exit

sas off.
unlock steering.

//switches
set exit_autopilot to false. // for exiting
set heading_nav to false. //for naving to a compass heading
set waypoint_nav to false. //for naving to waypoints
set centerline_nav to false. //for capturing runway centerline
set yaw_steering to false. //for ground



createpidloops().
startup_beep().

//=========================================
// Main Loop
//=========================================
until exit_autopilot {
  checkState().
  runpidloops().
  print_pid_state4().
  if sas break.
}

if state ="stopped"{
  FOR eng IN SHIP:ENGINES {
    eng:SHUTDOWN().
  }
}


SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.

//=========================================
// Create and Run Pidloops 
//=========================================

function createpidloops{

  //Angular velocity control - Commands the ships control stick
  //Measurement: ships angular velocity
  //Setpoint: varried by other pidloops for all manuevering.
  SET PID_pitch TO PIDLOOP(.1, 0.04, 0.05,-1,1,0.01).
  SET PID_roll TO PIDLOOP(.1, 0.0001, 0.02,-1,1,0.01).
  SET PID_yaw TO PIDLOOP(.2, 0.00, 0.02,-1,1,0.01).
  
  //Attitude control - Commands the angular velocity setpoints
  //Measurement: ships attitude
  //Setpoint: 0 unless altitude or heading change is needed
  SET PID_pitch_att TO PIDLOOP(0.1, 0.00, 0.01,-2,2,0.01). 
  SET PID_roll_att TO PIDLOOP(0.1, 0.00, 0.02,-2,2,0.01).  

  //Altitude control - Commands the attitude pitch setpoint
  //Measurement:ships altitude
  //Setpoint: Target altitude.
  set PID_altitude to PIDLOOP(0.1, 0.002, 0.04,-20,20,0.1).

  //Heading control - Commands the roll attitude setpoint
  //Measurement: The bearing to the target heading or waypoint
  //Setpoint: 0.
  //Note: Its tempting to use the compass as the setpooint but this creates problems around North.
  set PID_heading_roll to PIDLOOP(1.5, 0.00, 0.5, -55,55,0.01).

  //Speed control - Commands the throttle
  //Measurement: ship airspeed
  //Setpoint: target Airspeed
  set PID_thr to PIDLOOP(0.2, 0.01, 0.1,-1,1,0.1).

  //Translation about centerline - Commands the heading control setpoint
  //Measurement: Distance from the centerline
  //Setpoint: 0.
  set Pid_center_bearing to PIDLOOP(0.1, 0.00, 0.05,-30,30).
  
  //pid for adjusting the ground steering to capture a center line
  //setpoint: always 0.
  //measurement: distance from centerline.
  set Pid_center_wheel_steering to PIDLOOP(0.2, 0.00, 0.05,-1,1).

}
function runPIDloops{
  set PID_altitude:SETPOINT to calc_target_altitude.
  set PID_thr:SETPOINT to calc_target_speed.

  //Control speed and altitude
  lock throttle to PID_thr:UPDATE(TIME:SECONDS, ship:airspeed).
  set PID_pitch_att:SETPOINT to PID_altitude:UPDATE(TIME:SECONDS, ship:altitude).

  //Set desired heading based on active navigation modes
  set total_bearing to 0.
  if centerline_nav set total_bearing to total_bearing + -1*pid_center_bearing:UPDATE(TIME:SECONDS, distance_to_centerline).
  if waypoint_nav set total_bearing to total_bearing + bearing_to_waypoint().
  if heading_nav set total_bearing to total_bearing + bearing_to_heading().
  set PID_roll_att:SETPOINT to PID_heading_roll:UPDATE(TIME:SECONDS, total_bearing). 

    
  if yaw_steering set PID_yaw:setpoint to Pid_center_wheel_steering:UPDATE(TIME:SECONDS, distance_to_centerline).
  
  
  //Control Attitude
  set PID_pitch:SETPOINT to PID_pitch_att:UPDATE(TIME:SECONDS, pitch).
  set PID_roll:SETPOINT to PID_roll_att:UPDATE(TIME:SECONDS, roll).
  
  //Control Angular Velocity
  set ship:control:yaw to PID_yaw:UPDATE(TIME:SECONDS, av_yaw).
  set ship:control:roll to PID_roll:UPDATE(TIME:SECONDS, av_roll).      
  set ship:control:pitch to PID_pitch:UPDATE(TIME:SECONDS, av_pitch).

  wait 0.01.
}

//=========================================
// Piloting Logic
//=========================================

function calc_target_speed{
  if mode = "land"{
    if distance_to_start < 2000 return 0.
    if distance_to_start < 2400 return 50. 
    local x is distance_to_end.
    local s is x*0.02+60.
    if s < target_speed return s.
  }
  if mode = "takeoff"{
    if distance_to_start < 3000{
      local x is distance_to_start.
      local s is 0.08*x+30.
      if s < target_speed return s.
    }
  }
  return target_speed.
}
function calc_target_altitude{
   if mode = "land"{
    if distance_to_start < 2400 return 80.
    local x is distance_to_end.
    local a is x*0.04+80.
    if a < target_alt return a.
  } 
  if mode = "takeoff"{
    if distance_to_start < 1000 return 100.
    if distance_to_start < 2000 {
        local x is distance_to_start-1000.
        local a is x*0.1+100.
        return a.
    }
    return 550.
  }
  return target_alt.

}
function checkState{
  if mode = "waypoint"{
    set waypoint_nav to true.
    if wp:distance - ship:geoposition:distance < disengage_distance set exit_autopilot to true.
  }
  if mode = "cruise"{
    set heading_nav to true.
  }
  if mode = "cruise_to"{
    set heading_nav to true.
    if ship:altitude > target_alt*0.95{
      if ship:airspeed > target_speed*0.95{
        if TIME:seconds - cruiseToTimer > 20 set exit_autopilot to true.
      }
      else set cruiseToTimer to TIME:Seconds.
    }
    else set cruiseToTimer to TIME:Seconds.
  } 
  if mode = "land"{
    land_procedure().
  }
  if mode = "takeoff"{
    takeoff_procedure().
  }
}
function land_procedure{
 

  if state = "flying"{
    set centerline_nav to true.
    set waypoint_nav to true.  
    if distance_to_start < 20000 {
      update_ship_state( "stabalizing approach").
    }  
  }
    if state = "stabalizing approach"{  
    if distance_to_start < 8000 {
      update_ship_state( "final approach").
      // set waypoint_nav to false.
      // set yaw_steering to true.
    }  
  }
  if state = "final approach"{
    if distance_to_start < 4000 {
      gear on.
    }
    if distance_to_start < 2000 {
      update_ship_state( "touching down").
      set yaw_steering to true.
    }
  }
  if state = "touching down"{
    if distance_to_start < 1600 {
       brakes on.
      update_ship_state( "landing").
    }
  }
  if state = "landing"{
    if ship:airspeed < 5 update_ship_state("stopped").
    set exit_autopilot to true.
  }
  return.
}
function takeoff_procedure{  
  set centerline_nav to true.
  if state = "flying" {
    update_ship_state( "preparing for takeoff").
    set yaw_steering to true.
  }
  if state = "preparing for takeoff"{
    if ship:airspeed > 5 update_ship_state("takeoff roll").
  }
  if state = "takeoff roll"{
    if ship:airspeed > 50 update_ship_state("rotating").
  }
  if state = "rotating"{
    if ship:altitude > 80{
      gear off. 
      update_ship_state("climbing to altitude").
      set yaw_steering to false.
    }
  }
  if state = "climbing to altitude" {
    if ship:altitude > 500 {
      update_ship_state( "takeoff complete").
      set exit_autopilot to true.
    } 
  }
}

//=========================================
// Helper Functions
//=========================================
function bearing_to_waypoint{
  local b is -1*wp:bearing.
  return b.
}
function bearing_to_heading{
  local b is compass_for() - target_heading.
  if b > 180{
    set b to (b - 360).
  }
  return b.
}

function distance_to_centerline{
  local lat is geoPosition:lat.
  local lng is geoposition:lng.
  local exp_lat to (lng*-0.00800640) - 0.64706.
  local t is Kerbin:GeoPositionLatLng(exp_lat	,lng).
  local val is t:distance - geoPosition:distance.
  if lat - exp_lat > 0 return val.
  else return val*-1.
}
function update_ship_state{
  parameter new_state.
  set state to new_state.
  beep1().
  beep1().
}


//=========================================
// Status Terminal Outputs
//=========================================
function print_pid_state4 {
    if TIME:SECONDS - t0 > 0.15 {
        clearscreen.
        print "Autopilot is active - (SAS to exit)".
        print "------------------".
        print "Auto pilot mode:    " + mode.
        print "Vehicle state:      " + state.
        print "Nav Modes:".
        if heading_nav print "   heading nav on.".
        if waypoint_nav print "   waypoint nav on.".
        if centerline_nav print "   centerline nav on.".
        if yaw_steering print "   yaw_steering nav on.".
        print " ".
        print "===Targets===".
        print "target spd:         "+round(calc_target_speed,3).
        print "target altitude.    " + round(calc_target_altitude,3).
        if heading_nav print "target heading.     " + round(target_heading,3).
        if waypoint_nav {
          print "target heading.     " + round(wp:heading,3).
          set x to wp:distance - ship:geoposition:distance.
          print "distance to wp.     " + round(x,3).
          print "disengage distance  " + disengage_distance.
        }
        if centerline_nav 
        
        
        // print "===Alt Control===".
        // // print "target alt:   "+round(PID_altitude:SETPOINT,3).
        // print "alt error:    "+round(PID_altitude:ERROR,3).
        // print "Pid output.   "+round(PID_altitude:output,3).
        // print "===ATT Pitch Control===".
        // // print "target pitch: "+round(PID_pitch_att:SETPOINT,3).
        // print "pitch error:  "+round(PID_pitch_att:ERROR,3).
        // print "Pid output.   "+round(PID_pitch_att:output,3).
        // print "===AV Pitch Control===".
        // // print "target pitch: "+round(PID_pitch:SETPOINT,3).
        // print "pitch error:  "+round(PID_pitch:ERROR,3).
        // print "Pid output.   "+round(PID_pitch:output,3).
        print "===Line Control===".
        print "target yaw:   "+round(Pid_center_bearing:SETPOINT,3).
        print "yaw error:    "+round(Pid_center_bearing:ERROR,3).
        print "pid output:   "+round(Pid_center_bearing:output,3).
        print "------------------".
        print "P:            "+round(Pid_center_bearing:PTerm,3).
        print "I:            "+round(Pid_center_bearing:ITerm,3).
        print "D:            "+round(Pid_center_bearing:DTerm,3).
        // print "===Att Roll Control===".
        // print "target roll:  "+round(PID_roll_att:SETPOINT,3).
        // print "roll error:   "+round(PID_roll_att:ERROR,3).
        // print "pid output:   "+round(PID_roll_att:output,3).
        // print "===AV Roll Control===".
        // // print "target roll:  "+round(PID_roll:SETPOINT,3).
        // print "roll error:   "+round(PID_roll:ERROR,3).
        // print "pid output:   "+round(PID_roll:output,3).
        // // print "===AV Yaw Control===".
        // // // print "target yaw:   "+round(PID_yaw:SETPOINT,3).
        // print "yaw error:    "+round(PID_yaw:ERROR,3).
        // print "pid output:   "+round(PID_yaw:output,3).
        print " ".
        print "geo lat " + round(ship:geoposition:lat,5).
        print "geo lng " + round(ship:geoposition:lng,5).
        print "geo center dev " + distance_to_centerline.
        
        set t0 to TIME:SECONDS.
    }
    return t0.
}
function print_pid_state3 {
    if TIME:SECONDS - t0 > 0.15 {
        clearscreen.
        print "Raw pid control is active.".
        print "SAS to exit.".
        print " ".
        print "===Targets===".
        print "mode:               " + mode.
        print "target spd:         "+round(target_speed,3).
        print "target altitude.    " + round(target_alt,3).
        print "target heading.     " + round(wp:heading,3).
        if mode = "cruise" print "target heading.     " + round(Pid_center_bearing:setpoint,3).
        set x to wp:distance - ship:geoposition:distance.
        print "distance to wp.     " + round(x,3).
        print "disengage distance  " + disengage_distance.
      
      
        
        print "===Alt Control===".
        // print "target alt:   "+round(PID_altitude:SETPOINT,3).
        print "alt error:    "+round(PID_altitude:ERROR,3).
        print "Pid output.   "+round(PID_altitude:output,3).
        print "===ATT Pitch Control===".
        // print "target pitch: "+round(PID_pitch_att:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch_att:ERROR,3).
        print "Pid output.   "+round(PID_pitch_att:output,3).
        print "===AV Pitch Control===".
        // print "target pitch: "+round(PID_pitch:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch:ERROR,3).
        print "Pid output.   "+round(PID_pitch:output,3).
        print "===Heading Control===".
        // print "target yaw:   "+round(Pid_center_bearing:SETPOINT,3).
        print "yaw error:    "+round(Pid_center_bearing:ERROR,3).
        print "pid output:   "+round(Pid_center_bearing:output,3).
        print "===Att Roll Control===".
        // print "target roll:  "+round(PID_roll_att:SETPOINT,3).
        print "roll error:   "+round(PID_roll_att:ERROR,3).
        print "pid output:   "+round(PID_roll_att:output,3).
        print "===AV Roll Control===".
        // print "target roll:  "+round(PID_roll:SETPOINT,3).
        print "roll error:   "+round(PID_roll:ERROR,3).
        print "pid output:   "+round(PID_roll:output,3).
        print "===AV Yaw Control===".
        // print "target yaw:   "+round(PID_yaw:SETPOINT,3).
        print "yaw error:    "+round(PID_yaw:ERROR,3).
        print "pid output:   "+round(PID_yaw:output,3).
        print " ".
        print "geo lat " + round(ship:geoposition:lat,5).
        print "geo lng " + round(ship:geoposition:lng,5).
        print "geo center dev " + distance_to_centerline.
        set t0 to TIME:SECONDS.
    }
    return t0.
}
function print_pid_state2 {
    if TIME:SECONDS - t0 > 0.15 {
        clearscreen.
        print "Raw pid control is active.".
        print "SAS to exit.".
        print " ".
        print "===Speed Control===".
        print "target spd:   "+round(PID_thr:SETPOINT,3).
        print "spd error:    "+round(PID_thr:ERROR,3).
        print "Pid output.   "+round(PID_thr:output,3).
        print "===Alt Control===".
        print "target alt:   "+round(PID_altitude:SETPOINT,3).
        print "alt error:    "+round(PID_altitude:ERROR,3).
        print "Pid output.   "+round(PID_altitude:output,3).
        print "===Heading Control===".
        print "target yaw:   "+round(Pid_center_bearing:SETPOINT,3).
        print "yaw error:    "+round(Pid_center_bearing:ERROR,3).
        print "pid output:   "+round(Pid_center_bearing:output,3).
        print "===ATT Pitch Control===".
        print "target pitch: "+round(PID_pitch_att:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch_att:ERROR,3).
        print "Pid output.   "+round(PID_pitch_att:output,3).
        print "===AV Pitch Control===".
        print "target pitch: "+round(PID_pitch:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch:ERROR,3).
        print "Pid output.   "+round(PID_pitch:output,3).
        print "===Att Roll Control===".
        print "target roll:  "+round(PID_roll_att:SETPOINT,3).
        print "roll error:   "+round(PID_roll_att:ERROR,3).
        print "pid output:   "+round(PID_roll_att:output,3).
        print "===AV Roll Control===".
        print "target roll:  "+round(PID_roll:SETPOINT,3).
        print "roll error:   "+round(PID_roll:ERROR,3).
        print "pid output:   "+round(PID_roll:output,3).
        print "===AV Yaw Control===".
        print "target yaw:   "+round(PID_yaw:SETPOINT,3).
        print "yaw error:    "+round(PID_yaw:ERROR,3).
        print "pid output:   "+round(PID_yaw:output,3).
        set t0 to TIME:SECONDS.
    }
    return t0.
}
function print_pid_state {
    if TIME:SECONDS - t0 > 0.15 {
        clearscreen.
        print "Raw pid control is active.".
        print "SAS to exit.".
        print " ".
        print "===Pitch Control===".
        print "target pitch: "+PID_pitch:SETPOINT.
        print "actual pitch: "+round(av_pitch,3).
        print "pitch error:  "+round(PID_pitch:ERROR,3).
        print "Pid output.   "+round(PID_pitch:output,3).
        print "------------------".
        print "pitch P:      "+round(PID_pitch:PTerm,3).
        print "pitch I:      "+round(PID_pitch:ITerm,3).
        print "pitch D:      "+round(PID_pitch:DTerm,3).
        print "------------------".
        print "===Roll Control===".
        print "target roll:  "+PID_roll:SETPOINT.
        print "actual roll:  "+round(av_roll,3).
        print "roll error:   "+round(PID_roll:ERROR,3).
        print "pid output:   "+round(PID_roll:output,3).
        print "------------------".
        print "roll P:       "+round(PID_roll:PTerm,3).
        print "roll I:       "+round(PID_roll:ITerm,3).
        print "roll D:       "+round(PID_roll:DTerm,3).
        print "------------------".
        print "===Yaw Control===".
        print "target yaw:   "+PID_yaw:SETPOINT.
        print "actual yaw :  "+round(av_yaw,3).
        print "yaw error:    "+round(PID_yaw:ERROR,3).
        print "pid output:   "+round(PID_yaw:output,3).
        print "------------------".
        print "yaw P:        "+round(PID_yaw:PTerm,3).
        print "yaw I:        "+round(PID_yaw:ITerm,3).
        print "yaw D:        "+round(PID_yaw:DTerm,3).
        print "------------------".
        set t0 to TIME:SECONDS.
    }
    return t0.
}