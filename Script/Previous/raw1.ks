//=========================================
// Raw1.ks - A program for stablizing a plane using raw PID control by controlling angular velocity
//=========================================
//This program is a starting place for more complicated plane auto pilots.
//This auto pilot will control the the ships alt, spd, and perform turns to a specified heading

//Program Parameters
parameter target_speed is ship:airspeed.
parameter target_alt is ship:altitude.
parameter target_heading is compass_for.

clearscreen.
print "starting raw1 control".
print "enter sas to exit.".

sas off.
unlock steering.
set t0 to TIME:SECONDS.

lock av_roll to -1*VDOT(SHIP:FACING:FOREVECTOR,SHIP:ANGULARVEL).//ROLL
lock av_yaw to -1*VDOT(SHIP:FACING:TOPVECTOR,SHIP:ANGULARVEL).//Yaw
lock av_pitch to -1*VDOT(SHIP:FACING:STARVECTOR,SHIP:ANGULARVEL).//PITCH

//PIDs for angular velocity control
SET PID_pitch TO PIDLOOP(.1, 0.04, 0.05,-1,1,0.01).
SET PID_roll TO PIDLOOP(.1, 0.001, 0.02,-1,1,0.01).
SET PID_yaw TO PIDLOOP(.1, 0.00, 0,-1,1,0.01).

//Pids for attitude control
//This should set the angular velocity setpoint to acheive a desired attitude.
SET PID_pitch_att TO PIDLOOP(0.1, 0.00, 0.01,-2,2,0.01). //default to 0, horizon, or its controlled by alt pid.
SET PID_roll_att TO PIDLOOP(0.1, 0.00, 0.01,-2,2,0.01).  //default to 0, level, or its controlled by heading pid.
set PID_yaw_att to PIDLOOP(1, 0.001, 0.5,-1,1,0.01).

//Pid for altitude control
//This should set the desired pitch attitude to acheive a target altitude.
set PID_pitch_alt to PIDLOOP(0.2, 0.001, 0.07,-30,20,0.1).
set PID_pitch_alt:SETPOINT to target_alt.

//Pid for throttle control
set PID_thr to PIDLOOP(0.2, 0.01, 0.1,-1,1,0.1).
set PID_thr:SETPOINT to target_speed.

//Pid for heading control. This pid wil accomplish turns by adjusting the yaw and roll att setpoints. 
set PID_heading_roll to PIDLOOP(1.5, 0.00, 0.5, -55,55, 2).
set PID_heading_roll:SETPOINT to target_heading.
set pid_yaw_att:setpoint to target_heading.

until sas {
  runpidloops().
  print_pid_state2().
  // print_nav_state().
}

SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.

//=========================================
// Define my functons
//=========================================

//function that gathers all the pidloop code in one place. 
function runpidloops{
  //Control speed using throttle
  lock throttle to PID_thr:UPDATE(TIME:SECONDS, ship:airspeed).
  
  //Control Altitude using pitch Attidue setpoints
  set PID_pitch_att:SETPOINT to PID_pitch_alt:UPDATE(TIME:SECONDS, ship:altitude).

  //Control Heading using roll att setpoint and yaw att setpoint. 
  set PID_roll_att:SETPOINT to PID_heading_roll:UPDATE(TIME:SECONDS, compass_for).
  
  //Control Attitude using AV setpoints
  set PID_pitch:SETPOINT to PID_pitch_att:UPDATE(TIME:SECONDS, pitch_for).
  set PID_roll:SETPOINT to PID_roll_att:UPDATE(TIME:SECONDS, roll_for).
  set PID_yaw:SETPOINT to PID_yaw_att:UPDATE(TIME:SECONDS, compass_for).
  
  //Control Angular Velocity
  set ship:control:yaw to PID_yaw:UPDATE(TIME:SECONDS, av_yaw).
  set ship:control:roll to PID_roll:UPDATE(TIME:SECONDS, av_roll).      
  set ship:control:pitch to PID_pitch:UPDATE(TIME:SECONDS, av_pitch).

  wait 0.01.
}
function print_nav_state{
  if TIME:SECONDS - t0 > 0.15 {
        clearscreen.
        print "Raw1 pid control is active.".
        print "SAS to exit.".
        print " ".
        print "===Targets===".
        print "target spd:   "+target_speed.
        print "target altitude" + target_alt.
        print "target heading" + target_heading.
        
       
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
        print "target alt:   "+round(PID_pitch_alt:SETPOINT,3).
        print "alt error:    "+round(PID_pitch_alt:ERROR,3).
        print "Pid output.   "+round(PID_pitch_alt:output,3).
        print "===Heading Control===".
        print "target yaw:   "+round(PID_heading_roll:SETPOINT,3).
        print "yaw error:    "+round(PID_heading_roll:ERROR,3).
        print "pid output:   "+round(PID_heading_roll:output,3).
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

// lib_navball.ks - A library of functions to calculate navball-based directions.
// Copyright © 2015,2017,2019,2023 KSLib team 
// Lic. MIT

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

function compass_and_pitch_for {
  parameter ves is ship,thing is "default".

  local pointing is ves:facing:forevector.
  if not thing:istype("string") {
    set pointing to type_to_vector(ves,thing).
  }

  local east is east_for(ves).

  local trig_x is vdot(ves:north:vector, pointing).
  local trig_y is vdot(east, pointing).
  local trig_z is vdot(ves:up:vector, pointing).

  local compass is arctan2(trig_y, trig_x).
  if compass < 0 {
    set compass to 360 + compass.
  }
  local pitch is arctan2(trig_z, sqrt(trig_x^2 + trig_y^2)).

  return list(compass,pitch).
}

function bearing_between {
  parameter ves,thing_1,thing_2.

  local vec_1 is type_to_vector(ves,thing_1).
  local vec_2 is type_to_vector(ves,thing_2).

  local fake_north is vxcl(ves:up:vector, vec_1).
  local fake_east is vcrs(ves:up:vector, fake_north).

  local trig_x is vdot(fake_north, vec_2).
  local trig_y is vdot(fake_east, vec_2).

  return arctan2(trig_y, trig_x).
}

function type_to_vector {
  parameter ves,thing.
  if thing:istype("vector") {
    return thing:normalized.
  } else if thing:istype("direction") {
    return thing:forevector.
  } else if thing:istype("vessel") or thing:istype("part") {
    return thing:facing:forevector.
  } else if thing:istype("geoposition") or thing:istype("waypoint") {
    return (thing:position - ves:position):normalized.
  } else {
    print "type: " + thing:typename + " is not recognized by lib_navball".
  }
}