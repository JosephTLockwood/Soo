(ARC3D example with deliberate mistakes, for testing error reporting. Not real NX output.)
G21
G90
G17
G0 X10 Y10 Z5
G1 Z1 F600
M100
G1 X50 Y10 F480
G0 X60                  ; ERROR: rapid while depositing
G1 X60 Y10 E1.5         ; ERROR: E word (never implies welding)
G2 X70 Y20 R10          ; ERROR: R-form arc is ambiguous
G3 X70 Y30 I0 J12       ; ERROR: end point is not on the arc (radius mismatch)
G1 X50 Y40
G4 P2                   ; ERROR: dwell while depositing (and P units not configured)
M101
G0 Z5
G18                     ; ERROR: only the XY plane is supported
M3 S1000                ; ERROR: spindle words never map to weld state
M30
