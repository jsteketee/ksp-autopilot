clearscreen.
print "starting cc".
sas off.

//airspeed pidloop setup
SET PIDspd TO PIDLOOP(0.006, 0.000, 0.02).
SET PIDspd:SETPOINT TO 200.
LOCK prcVarSpd TO (SHIP:AIRSPEED).
SET ctrVarSpd TO 0.5.
LOCK THROTTLE TO ctrVarSpd.

until sas {
    set ctrVarSpd to MIN(1, MAX(0, ctrVarSpd + PIDspd:UPDATE(TIME:SECONDS, prcVarSpd))).
    wait 0.01.
}
