clearscreen.

declare parameter startDir is 0.
declare parameter timer is 100000000.
set t_start to time:seconds.

print "Welcome to Loiter Program" + char(10) + "==========================" +char(10)+
"Direction: " + startDir + char(10) + "Time: " + timer + char(10) + "==========================".

set dir to heading(startDir,5,0).
lock steering to dir.
lock throttle to 0.2.
set sC to startDir.
set sP to 4.
set sR to -50.

//loiter countdown.
set countdown to 10.
print "loiter starting in".
until countdown < 0 { 
  print countdown.
  set countdown to countdown - 1.
  wait 1.
}

until time:seconds - t_start > timer{
set dir to heading(sc,sp,sr).
if sas {
break.
}
set sc to sc + 8.
print "compass: " + sc.
wait 1.

}

set sr to 0.
set sp to 10.
set dir to heading(sc,sp,sr).
wait 5.
unlock steering.
unlock throttle.