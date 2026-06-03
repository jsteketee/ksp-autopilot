//setting up pidloop to control throttle. 
//loop setup
clearscreen.
print "starting pid-test".
sas off.

//establish setpoint and process variable measurement
set setpoint to 200.
LOCK prcVar TO (SHIP:AIRSPEED).

//pidloop
SET Kp TO 0.006.
SET Ki TO 0.0000.
SET Kd TO 0.02.
SET PID TO PIDLOOP(Kp, Ki, Kd).
SET PID:SETPOINT TO setpoint.

//initialize control inputs.
SET ctrVar TO 0.
LOCK THROTTLE TO ctrVar.

UNTIL sas {

    set ctrVar to MIN(1, MAX(0, ctrVar + PID:UPDATE(TIME:SECONDS, prcVar))).   
    //print "P-Term "+ PID:PTERM.s
    //print "D-Term "+ PID:DTERM.
    //print "I-Term "+ PID:ITERM.
    WAIT 0.001.
}

print "done".