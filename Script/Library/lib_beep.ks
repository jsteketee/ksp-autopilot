// Library for making sounds

  SET V0 TO GetVoice(0).
  set v0:wave to "square".

function startup_beep{
  // Play a 'song' consisting of note, note, rest, sliding note, rest:
  V0:PLAY(
      LIST(
          NOTE(100, 0.2,  0.25),
          NOTE(150,  0.2,  0.25), 
          NOTE(300,  0.2,  0.25),
          NOTE(400,  0.2,  0.25)
      )
  ).
}

function beep1{
  V0:PLAY( NOTE( 100, .1) ).
}

function beep2{
  V0:PLAY( NOTE( 200, .1) ).
}