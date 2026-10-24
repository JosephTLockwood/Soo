; Soo dialect example (made up, not NX output): a welded square with the torch tilted 20 deg
; towards the outside of each side. TX TY TZ = tool axis in the work frame (wire tip up the torch);
; no TR = the turn about the wire is free (the pose optimiser chooses it); TR fixes it.
G21
G90
G0 X-20 Y-20 Z10 TX0 TY-0.342 TZ0.9397
G1 Z1 F1200
M100
G1 X20 F480
G1 TX0.342 TY0 TZ0.9397
G1 Y20
G1 TX0 TY0.342 TZ0.9397
G1 X-20
G1 TX-0.342 TY0 TZ0.9397 TR180
G1 Y-20
M101
G0 Z25 TX0 TY0 TZ1
M30
