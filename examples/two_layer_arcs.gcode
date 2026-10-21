(ARC3D example: two-layer part with arcs. Made-up test input, not real NX output.)
(Each layer: a rounded rectangle 80 x 60 mm with 10 mm corners, then a full circle inside it.)
G21
G90
G17
G94
G0 X40 Y20 Z10
G1 Z1 F600
M100            ; layer 1, bead 1: rounded rectangle
G1 X100 Y20 F480
G3 X110 Y30 I0 J10
G1 Y70
G3 X100 Y80 I-10 J0
G1 X40
G3 X30 Y70 I0 J-10
G1 Y30
G3 X40 Y20 I10 J0
M101
G0 Z10
G0 X85 Y50      ; travel to the circle
G1 Z1 F600
M100            ; layer 1, bead 2: full circle r=15 around X70 Y50 (clockwise)
G2 I-15 J0 F480
M101
G0 Z10
G0 X40 Y20      ; travel to layer 2
G1 Z2.5 F600
M100            ; layer 2, bead 3: rounded rectangle
G1 X100 Y20 F480
G3 X110 Y30 I0 J10
G1 Y70
G3 X100 Y80 I-10 J0
G1 X40
G3 X30 Y70 I0 J-10
G1 Y30
G3 X40 Y20 I10 J0
M101
G0 Z10
G0 X85 Y50
G1 Z2.5 F600
M100            ; layer 2, bead 4: full circle
G2 I-15 J0 F480
M101
G0 Z10
M30
