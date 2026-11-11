XIAO B intrinsics, 2026-11-11 about 17:00, in the lab, fixed exposure 150 12, A4 board 26.9 mm.
59 frames, 45 with corners (the steepest tilts, 008-017, were not found). 039 left out: 1.2 px,
the board was moving. Result (B_intrinsics.json): 44 images, RMS 0.148 px,
fx 134.8 +- 0.5, fy 132.1 +- 0.5, cx 118.1, cy 81.9, k1 -0.094, k2 0.074; FOV 83.3 x 67.4 deg.
fx / fy = 1.020: 240x176 (15:11) is scaled from the 4:3 sensor, 2048/240 across and 1536/176 down,
which predicts 1.023, so the pixels are not square and fx, fy are kept separate.
Fixing the aspect ratio raised RMS to 0.162 and moved cy to 75.6.
