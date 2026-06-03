//=========================================
// Raw.ks - A program for stablizing a plane using raw PID control.
//=========================================
//This program attempts to stabalize pitch roll and yaw by maintaining a setpoint for each using nav headings. 
//This has two main problems.
//1. The measurement coordinate system is only aligned with the control coordinate system when the plane is level.
//2. There is a discontinity in the compass measurement at 0/360 degrees.

clearscreen.
print "starting raw control".
print "enter sas to exit.".

sas off.
unlock steering.
lock throttle to 1.

//PID loop setup
SET PID_pitch TO PIDLOOP(0.05, 0.04, 0.05,-1,1,0.01).
SET PID_pitch:SETPOINT TO 20.
SET PID_roll TO PIDLOOP(0.01, 0.002, 0.02,-1,1,0.01).
SET PID_roll:SETPOINT TO 0.
SET PID_yaw TO PIDLOOP(0.05, 0.01, 0.05,-1,1,0.01).
SET PID_yaw:SETPOINT TO 180.
set t0 to TIME:SECONDS.

until sas {
    //correct roll first, then pitch and yaw only if roll error is small.
    set ship:control:roll to MIN(1, MAX(-1, PID_roll:UPDATE(TIME:SECONDS, roll_for))).      
    if abs(PID_Roll:error) < 20{
        set ship:control:pitch to MIN(1, MAX(-1, PID_pitch:UPDATE(TIME:SECONDS, pitch_for))).
        set ship:control:yaw to MIN(1, MAX(-1, PID_yaw:UPDATE(TIME:SECONDS, compass_for))).      
    }
    if TIME:SECONDS - t0 > 0.15 {
        print_pid_state().
        set t0 to TIME:SECONDS.
    }
    wait 0.01.
}

SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.

//=========================================
// Define my functons
//=========================================

function print_pid_state {
    clearscreen.

    print "Raw pid control is active.".
    print "SAS to exit.".
    print " ".
    print "===Pitch Control===".
    print "target pitch: "+PID_pitch:SETPOINT.
    print "actual pitch: "+round(pitch_for,3).
    print "pitch error:  "+round(PID_pitch:ERROR,3).
    print "Pid output.   "+round(PID_pitch:output,3).
    print "------------------".
    print "pitch P:      "+round(PID_pitch:PTerm,3).
    print "pitch I:      "+round(PID_pitch:ITerm,3).
    print "pitch D:      "+round(PID_pitch:DTerm,3).
    print "===Roll Control===".
    print "target roll:  "+PID_roll:SETPOINT.
    print "actual roll:  "+round(roll_for,3).
    print "roll error:   "+round(PID_roll:ERROR,3).
    print "pid output:   "+round(PID_roll:output,3).
    print "------------------".
    print "roll P:       "+round(PID_roll:PTerm,3).
    print "roll I:       "+round(PID_roll:ITerm,3).
    print "roll D:       "+round(PID_roll:DTerm,3).
    print "===Yaw Control===".
    print "target yaw:   "+PID_yaw:SETPOINT.
    print "actual yaw :  "+round(compass_for,3).
    print "yaw error:    "+round(PID_yaw:ERROR,3).
    print "pid output:   "+round(PID_yaw:output,3).
    print "------------------".
    print "yaw P:        "+round(PID_yaw:PTerm,3).
    print "yaw I:        "+round(PID_yaw:ITerm,3).
    print "yaw D:        "+round(PID_yaw:DTerm,3).
    return.
}

//=========================================
// Library functons
//=========================================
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
