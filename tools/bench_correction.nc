$LI=BENCH warmup
$/linear_encoders/x/slow_correction=false
$/linear_encoders/x/fast_correction=false
$/linear_encoders/x/fast_gain=100
$/linear_encoders/x/reversal_um=0
G91
G1 X10 F100
G1 X-10
G4 P2
$ES
$LI=BENCH off
$ES
$EB
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$LI=BENCH slow
$/linear_encoders/x/slow_correction=true
G4 P2
$ES
$EB
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$LI=BENCH both
$/linear_encoders/x/fast_correction=true
G4 P2
$ES
$EB
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$LI=BENCH gain60
$/linear_encoders/x/fast_gain=60
G4 P2
$ES
$EB
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$LI=BENCH reversal
$/linear_encoders/x/fast_gain=100
$/linear_encoders/x/reversal_um=30
G4 P2
$ES
$EB
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F100
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F100
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$LI=BENCH f200
$/linear_encoders/x/reversal_um=0
G4 P2
$ES
$EB
G1 X10 F200
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F200
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F200
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F200
G4 P1.5
$ES
G4 P0.5
$ES
G1 X10 F200
G4 P1.5
$ES
G4 P0.5
$ES
G1 X-10 F200
G4 P1.5
$ES
G4 P0.5
$ES
$EE
$EG
$/linear_encoders/x/slow_correction=false
$/linear_encoders/x/fast_correction=false
G90
$LI=BENCH end
