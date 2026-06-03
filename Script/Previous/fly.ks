//This is a program for auto piloting planes using cooked controls. 
//To Run: run fly(bearing, altitude, setspd).
//To Exit: enable SAS. 

//Features to add. 
//1. Smoothly transitioning to the desired heading. 
//2. Maintain target setspd. 
//3. Maintain target altitude. 

declare parameter compass is ROUND(ship:bearing)*-1.
declare parameter setalt is ROUND(ship:altitude).
declare parameter setspd is 200.


clearscreen.
print char(10) +"Starting fly.ks" + char(10) + "===================" + char(10) +
"Compass: " + compass + char(10) +
"Altitude: " + setalt + char(10) +
"SPeed: " + setspd + char(10) +"===================".

//heading setup
sas off.

//airspeed pidloop setup
SET PIDspd TO PIDLOOP(0.006, 0.000, 0.02).
SET PIDspd:SETPOINT TO setspd.
LOCK prcVarSpd TO (SHIP:AIRSPEED).
SET ctrVarSpd TO 0.5.
LOCK THROTTLE TO ctrVarSpd.

//altitude pidloop setup
SET PIDalt TO PIDLOOP(0.1, 0.00, 4).
SET PIDalt:SETPOINT TO setalt/100.
LOCK prcVarAlt TO (SHIP:altitude)/100.
set ctrVarAlt to 0.
lock steering to heading(compass,ctrVarAlt,0).

wait 10.

set t0 to time:seconds.
until sas {
    set ctrVarSpd to MIN(1, MAX(0, ctrVarSpd + PIDspd:UPDATE(TIME:SECONDS, prcVarSpd))).
    if time:seconds - t0 > 5 {       
        set ctrVarAlt to MIN(15, MAX(-15, ctrVarAlt + PIDalt:UPDATE(TIME:SECONDS, prcVarAlt))).
        print "alt last updateP: "+PIDalt:pterm.
        print "alt last updateI: "+PIDalt:iterm.
        print "alt last updateD: "+PIDalt:dterm.
        print "last pitch: "+ctrVarAlt.
        print "last error: "+pidalt:error. 
        set t0 to time:seconds.
    }
    wait 0.01.
}

print "sas engaged. program over" + char(10) + "===================" +char(10).
