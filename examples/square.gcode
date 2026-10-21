G21
G90
G0 X10 Y10 Z5
G1 Z1 F600
M100        ; deposition start (temporary ARC3D marker)
G1 X50 Y10 F600
G1 X50 Y50
G1 X10 Y50
G1 X10 Y10
M101        ; deposition stop
G0 Z5
