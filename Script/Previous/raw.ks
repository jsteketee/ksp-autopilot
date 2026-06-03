//=========================================
// Raw.ks - A program for stablizing a plane using raw PID control by controlling angular velocity
//=========================================
//This program is a starting place for more complicated plane auto pilots.
//This auto pilot will maintain the ships current alt, spd, and heading. 


clearscreen.
print "starting raw av control".
print "enter sas to exit.".

sas off.
unlock steering.
lock throttle to 1.
set t0 to TIME:SECONDS.

lock av_roll to -1*VDOT(SHIP:FACING:FOREVECTOR,SHIP:ANGULARVEL).//ROLL
lock av_yaw to -1*VDOT(SHIP:FACING:TOPVECTOR,SHIP:ANGULARVEL).//Yaw
lock av_pitch to -1*VDOT(SHIP:FACING:STARVECTOR,SHIP:ANGULARVEL).//PITCH

//PIDs for angular velocity control
SET PID_pitch TO PIDLOOP(.1, 0.04, 0.05,-1,1,0.01).
SET PID_roll TO PIDLOOP(.1, 0.002, 0.02,-1,1,0.01).
SET PID_yaw TO PIDLOOP(.1, 0.01, 0.05,-1,1,0.01).

//Pids for attitude control
//This should set the angular velocity setpoint to acheive a desired attitude.
SET PID_pitch_att TO PIDLOOP(0.1, 0.00, 0.01,-2,2,0.01).
SET PID_roll_att TO PIDLOOP(0.1, 0.00, 0.01,-2,2,0.01).
set PID_yaw_att to PIDLOOP(0.05, 0.01, 0.05,-2,2,0.01).

//Pid for altitude control
//This should set the desired pitch attitude to acheive a target altitude.
set PID_pitch_alt to PIDLOOP(0.2, 0.001, 0.07,-30,20,0.1).
set PID_pitch_alt:SETPOINT to ship:altitude+200.

//Pid for throttle control
set PID_thr to PIDLOOP(0.2, 0.01, 0.1,-1,1,0.1).
set PID_thr:SETPOINT to ship:airspeed.

until sas {

    //Control speed using throttle
    lock throttle to PID_thr:UPDATE(TIME:SECONDS, ship:airspeed).
    
    //Control Altitude using Attidue setpoints
    set PID_pitch_att:SETPOINT to PID_pitch_alt:UPDATE(TIME:SECONDS, ship:altitude).

    //Control Attitude using AV setpoints
    set PID_pitch:SETPOINT to PID_pitch_att:UPDATE(TIME:SECONDS, pitch_for).
    set PID_roll:SETPOINT to PID_roll_att:UPDATE(TIME:SECONDS, roll_for).
    // set PID_yaw:SETPOINT to PID_yaw_att:UPDATE(TIME:SECONDS, compass_for). //Yaw control is not being stabalized. 

    //Control Angular Velocity
    set ship:control:yaw to PID_yaw:UPDATE(TIME:SECONDS, av_yaw).
    set ship:control:roll to PID_roll:UPDATE(TIME:SECONDS, av_roll).      
    set ship:control:pitch to PID_pitch:UPDATE(TIME:SECONDS, av_pitch).
    print_pid_state2().
    wait 0.01.
}


SET SHIP:CONTROL:NEUTRALIZE to True.
unlock steering.
unlock throttle.

//=========================================
// Define my functons
//=========================================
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
        print "===ATT Pitch Control===".
        print "target pitch: "+round(PID_pitch_att:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch_att:ERROR,3).
        print "Pid output.   "+round(PID_pitch_att:output,3).
        print "===AV Pitch Control===".
        print "target pitch: "+round(PID_pitch:SETPOINT,3).
        print "pitch error:  "+round(PID_pitch:ERROR,3).
        print "Pid output.   "+round(PID_pitch:output,3).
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
