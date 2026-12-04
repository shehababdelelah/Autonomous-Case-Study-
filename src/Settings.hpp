#pragma once
#include <Arduino.h>

// All the numbers you may want to change are in this file.
// MEASURE means the value is only a first guess until you test it on the rover.

// ---- Test one step at a time: the rover stops after this step ----
// 1 find the wall of B and turn until it is on the LEFT (any start direction)
// 2 drive kBeforePillarsM, then count 4 pillars and 2 walls
// 3 turn right 90                      4 drive to wall E (panel check first)
// 5 turn right 90 at wall E            6 along E to the pillar, +0.8 m
// 7 turn left 90                       8 find the side wall of E
// 9 along it, then on to the fire hydrant
// 10 the panel on the left             11 straight on, the wall of I says the ramp is here
//                                            (the beam, if it blocks: left, 50 cm, right)
// 12 straight beside the wall of I, stand still, then stop at the small pillar
// 13 turn right 90                     14 forward 1.3 m
// 15 turn left 90                      16 stop at wall G in front
// 17 turn right 90                     18 along wall K, 2 pillars right
// 19 past the end of K, wall G left    20 turn right 90
// 21 stop at the last pillar: mission finished

constexpr int kLastStep = 21;              // the whole route; a test group can stop earlier

// ---- Driving ----
constexpr float kDriveSpeed = 0.30f;    // was 0.30f: the weak left side needs more power
constexpr float kRightTrim  = 1.0f;    // 0.18f; was 0.20f: outdoors it pulls left
constexpr float kRampPerSec = 0.20f;    //0.3 was 0.20f: start and stop still take 1.5 s
// No step cuts the power to 0 any more: every stop is this ramp. How far the rover rolls while
// it brakes:
//     roll = 0.5 x kRealSpeedMps x kDriveSpeed / kRampPerSec
// With 0.27 m/s that is 20 cm, and your measured speed is nearer 0.35, which makes it 26 cm.
// So 25 cm is added to every "stop when this close" number below. If you change kRampPerSec or
// kRealSpeedMps, work the roll out again and move those numbers with it.
constexpr float kRealSpeedMps = 0.27f;          // MEASURE: real speed at kDriveSpeed
constexpr uint32_t kPauseMs = 1000;             // stop time between two steps

// ---- Step 1: find which way the rover faces, and turn until the wall is on the LEFT ----
// The rover can be put down facing any of the four ways. It looks for the wall of building B
// with the same test the rest of the route uses, and turns 90 deg at a time until that wall is
// on its left. Then whatever it faces becomes the along-the-wall direction, and the door
// direction (which every later turn is counted from) is 90 deg to the right of it.
//
//   wall on the LEFT    already right     -> step 2, nothing moves
//   wall BEHIND         turn 90 LEFT      -> step 2
//   wall in FRONT       turn 90 RIGHT     -> step 2
//   wall on the RIGHT   turn 90 LEFT, and then it is BEHIND: turn 90 left again -> step 2
//
// A wall on the right is answered with a LEFT turn on purpose. A turn is a forward curve, not a
// turn on the spot: it reaches one radius forward AND one radius to the turning side. Turning
// right with the wall on the right would drive the curve straight into it.
//
// CONDITION 4, the wall on the right, does NOT work and is switched off. 180 deg needs two
// turns the same way, and two curve turns the same way always end 2 x radius (3.7 m) to the
// side. Turning right drives into the wall; turning left leaves the wall about 5 m away, too
// far for kStartWallMaxCm to see and far too far for step 2 to follow. Nothing in the code can
// fix that: it is the turn radius. So the rover stops and the page says "Facing the wrong way:
// turn me around" - put it down facing one of the other three ways instead.
// Set this to true only to watch the two turns happen; the run will not get past step 2.
constexpr bool kStartAllowTurnAround = false;
constexpr int kStartWallMaxCm = 200;            // a wall closer than this counts as "there"
constexpr uint32_t kStartLookMs = 500;          // the same answer this long before the rover acts
// Room one 90 deg curve needs, ahead and to the turning side. It is the turn radius plus a
// margin:   radius = 1.12 x (outer + inner) / (outer - inner)   metres
// At kTurnSpeed 0.40 and kTurnDiff 0.30 the radius is 1.87 m, so 220 cm leaves about 30 cm.
// CHANGE THIS WHENEVER YOU CHANGE kTurnDiff: a wider curve needs more room, a tighter one less.
constexpr int kStartTurnRoomCm = 220;
constexpr float kStartBackSpeed = 0.15f;        // half speed, backwards, to make that room
constexpr float kStartBackMaxM = 1.50f;         // never roll back further than this
constexpr int kStartBackClearCm = 60;           // something this close behind: do not roll back
constexpr int kStartMaxTurns = 3;               // more than three 90 deg turns means it is lost

// ---- Route distances, in metres ----
// Only the "Simple start" tick box uses this: the old step 1 drove this far out of the door
// before turning 90 left. The new step 1 does not drive at all.
constexpr float kFirstForwardM = 0.10f;
constexpr float kBeforePillarsM = 1.50f;        // step 2 drives this far before it counts anything
constexpr float kCountMaxM = 40.0f;             // stop if the pillars are not found
constexpr float kToEndMinM = 20.0f;             // MEASURE: right turn to wall E, minus 3 m (0 = off).
                                                // 20 for now: in run openSee, step 4 drove 25 m and wall E was not reached yet
constexpr float kToEndMaxM = 50.0f;             // stop if wall E is not found
// ---- Step 4: the three pillars on the left hold the straight line ----
// They all stand the same distance from the line the rover should drive, so each one tells it
// how far it has drifted. Set kUseLeftPillars to false to switch the whole thing off.
constexpr bool kUseLeftPillars = true;
constexpr int kLeftPillarCm = 230;              // your plan: 2.30 m from the line to the pillars
constexpr int kLeftPillarMinCm = 170;           // a pillar only counts inside this band
constexpr int kLeftPillarMaxCm = 300;
constexpr int kLeftPillarDeadCm = 10;           // less than this is not worth correcting
constexpr float kLeftPillarMaxFixM = 0.80f;     // never correct more than this at one pillar
constexpr float kLeftPillarFixDeg = 10.0f;      // how far it aims back toward the line

// ---- Hold a straight line, values from Robot_8 ----
constexpr float kHeadingGain = 0.05f;           // wheel command per degree of error
constexpr float kHeadingDeadDeg = 1.0f;         // ignore errors smaller than this
constexpr float kMaxCorrection = 0.18f;         // largest steering command
constexpr float kPullGain = 0.01f;              // was 0.004f: learns a steady pull to one side faster
constexpr float kMaxPull = 0.15f;               // was 0.10f: the ramp needed about 0.13 (run-group2)
constexpr float kMaxHeadingErrorDeg = 25.0f;    // lost the line: stop the run
constexpr uint32_t kHeadingErrorMs = 1500;      // ...if it lasts this long

// ---- Reset the door direction from a flat thing beside the rover (SideLine in Route.hpp) ----
// The rover drives past it and watches the side distance. If the distance changes, the rover
// is not parallel, and the door direction is corrected by that angle.
constexpr bool kUsePanelRef = false;            // step 4: the panel on the right (short, so less exact: test it first)
constexpr bool kUseWallERef = true;             // step 6: wall E on the left
constexpr float kRefMinLenM = 0.5f;             // the thing must be seen for at least this far
constexpr float kWallRefMaxDeg = 12.0f;         // a bigger correction from a wall is not believed
constexpr float kPanelRefMaxDeg = 6.0f;         // ...from the short panel
constexpr int kPanelRefMinCm = 80;              // the panel is between these two on the right
constexpr int kPanelRefMaxCm = 220;             // (your measure: about 150)
constexpr float kPanelRefEndM = 3.0f;           // look for the panel only this far into step 4
constexpr float kWallERefM = 2.5f;              // step 6: measure wall E over this far, then correct

// ---- Turning ----
// Both sides drive FORWARD. The outer side runs at kTurnSpeed, the inner side kTurnDiff
// slower, and that difference is what turns the rover.
//
//     outer side = kTurnSpeed
//     inner side = kTurnSpeed - kTurnDiff        never below 0: both sides stay forward
//
constexpr float kTurnSpeed = 0.40f;    // the outer side, the faster one
constexpr float kTurnDiff = 0.30f;     // THE KNOB: how much slower the inner side is
constexpr float kTurnRampPerSec = 1.25f;   // both sides rise 1.25 per second: 0 to 0.40 in 0.32 s
//
// THE FOUR VALUES TO TEST, one flash each. Change kTurnDiff only; leave kTurnSpeed at 0.40.
// BIGGER kTurnDiff = a shorter curve AND less time: both get better together.
// From the measured turn rate of about 23 deg/s for each 1.00 of difference between the sides:
//
//   kTurnDiff   inner   radius   ground for 90 deg   room needed   time
//     0.15      0.25     4.9 m       7.6 m            4.9 m        26 s   <-- start here
//     0.20      0.20     3.4 m       5.3 m            3.4 m        20 s
//     0.25      0.15     2.5 m       3.9 m            2.5 m        16 s
//     0.30      0.10     1.9 m       2.9 m            1.9 m        13 s
//
// "room needed" is the clear floor the rover must have ahead of it AND to the side, because a
// 90 degree turn ends one radius forward and one radius sideways of where it started. Add
// about 20 cm for the rover's own width. Test on open floor: only the last line fits a corner.
//
// These are calculated, not measured. After a test, measure forward between the start mark and
// the end mark: that distance IS the radius, and every number in the row scales with it.
// The stop at the end of a turn. Faster than the emergency stop on purpose: the rover is still
// turning fast when it starts, and a slow stop would carry it past the target.
constexpr float kTurnBrakePerSec = 2.5f;        // full power to 0 in 0.2 s
constexpr float kTurnToleranceDeg = 4.0f;       // the turn is finished inside this error
// There is no time limit on a turn any more: a long curve is allowed to take as long as it
// needs. The turn still ends by itself on the new heading, and the wrong-way check below still
// catches a turn going the other way. If the rover ever sticks, press STOP on the page.
constexpr float kTurnWrongWayDeg = 115.0f;      // error got bigger: wrong direction

// ---- Step 4, first part: line up on the panel on the right before driving ----
// The rover stands still and looks at the panel on its right. It drives on only when the panel
// has been inside the band AND the rover has been parallel to it for kStartPanelHoldMs with no
// break. A single bad reading starts that time again from zero.
//
// Nothing turns on the spot here. When the hold is finished, the measured panel direction is
// used to correct the door direction, and the rover straightens itself out over the first
// metres of normal driving. This rover cannot rotate on the spot at low power, so an align
// turn would only make it stick.
constexpr bool kUseStartPanel = true;           // false = the step drives off at once, as before
constexpr float kPanelLeadM = 0.50f;            // drive this far FIRST, so the panel is beside
                                                // the rover before it stands still to measure it
constexpr int kStartPanelMinCm = 100;           // the panel must be at least this far away
constexpr int kStartPanelMaxCm = 150;           // ...and at most this far
constexpr float kStartPanelMaxDeg = 10.0f;      // and the rover this parallel to it. THE RISKY
      // ONE: this is also the largest door-direction correction allowed, and the door direction
      // is what every later turn in the route is counted from. Bigger = a crooked start is
      // accepted and corrected; smaller = safer, but the rover waits for a better position.
constexpr uint32_t kStartPanelHoldMs = 5000;    // all of that, without a break, this long
constexpr uint32_t kStartPanelGiveUpMs = 20000; // still not good by then: stop and say so

// ---- LiDAR directions: 0 = front, 90 = right, 180 = back, 270 = left ----
constexpr int kLidarAngleShift = 180;           // raw LD20 angle + this = rover angle
constexpr int kLidarMinCm = 20;                 // LidarScan ignores anything closer

// Obstacle in front: stop and wait until it moves away
constexpr int kObstacleStopCm = 25;             // measured from the front of the rover
constexpr int kLidarToFrontCm = 15;             // MEASURE: LiDAR centre to rover front
constexpr int kFrontConeDeg = 30;               // look this far to each side
constexpr int kObstacleMinHits = 3;             // directions that must see it
constexpr uint32_t kClearMs = 1000;             // front must stay clear this long
// Emergency stop: STOP pressed, a fault, or something in the way. The wheels go down to 0
// at this rate instead of being cut off, so the gearbox gets no hard kick. 1.0 = 0.5 to 0
// in half a second. Smaller = softer but it rolls further.
constexpr float kEStopRampPerSec = 1.0f;        // wheel command per second while braking
// The three safety stops used to empty the wheels in ONE loop: picked up off the ground, STOP
// pressed a second time, and an obstacle inside kObstacleHardStopCm. They ramp as well now,
// just much faster. At 4.0 a full 0.30 comes down over two 50 ms loops and rolls about 1 cm,
// so the 12 cm hard-stop margin is still there and the gearbox gets no kick.
// Raise it towards a cut, lower it for a gentler stop that rolls further.
constexpr float kEStopHardPerSec = 4.0f;
// Picked up off the ground: leaning more than this in pitch or roll. On the ground the
// rover stays inside a few degrees, and the ramp measured 8, so 25 is well clear.
constexpr float kLiftedDeg = 25.0f;
constexpr uint32_t kBackDownMs = 1000;          // flat again this long = back on the ground
constexpr bool kEStopHardOnSecondStop = true;   // STOP pressed again while braking: 0 at once
constexpr int kObstacleHardStopCm = 12;         // obstacle closer than this to the rover front: 0 at once

// Wall on the left (buildings B and C)
constexpr int kWallMaxCm = 200;                 // MEASURE
constexpr int kWallFanDeg = 10;
constexpr int kWallMinHits = 10;
constexpr uint32_t kWallSeenMs = 500;
constexpr uint32_t kWallGoneMs = 1000;

// Step 2: drives parallel to wall B/C. Distances are LiDAR centre to wall, like "Left" on the page.
constexpr int kWallNearCm = 110;                // never closer than this
constexpr int kWallFarCm = 140;                 // never farther; the rover aims at the middle (125)
constexpr float kWallGain = 0.3f;               // degrees toward the wall for each cm too far
constexpr float kWallMaxSteerDeg = 15.0f;       // largest angle toward or away from the wall
constexpr int kWallRayDeg = 30;                 // two rays, 30 deg in front of and behind the left side
constexpr int kWallRayMaxCm = 300;              // farther readings are not used
constexpr int kWallRaySpreadCm = 15;            // one ray's readings must agree this well (not a wall end)
constexpr float kWallMaxAngleDeg = 20.0f;       // wall more than this off the path: a door or a corner

// Pillar on the right
constexpr int kPillarMinCm = 90;           // was 50: a person at 87 cm gave 17 hits
constexpr int kPillarMaxCm = 180;          // was 250: pillar 1 is at about 120 cm
constexpr int kEPillarsNeeded = 1; 
            // count this many pillars along wall E (they are about 4 m apart)
constexpr int kPillarFanDeg = 8;
constexpr int kPillarMinHits = 6;          // was 3: one leg of a person gives about 4-5
constexpr uint32_t kPillarSeenMs = 800;     // was 150: a person walking past is seen for less
constexpr uint32_t kPillarGoneMs = 2000;    // was 1000: a person close to a pillar joins its hill
constexpr float kPillarMinGapM = 3.0f;      // NEW: pillars are about 4.6-5.2 m apart
constexpr int kPillarsNeeded = 4;
constexpr int kWallsNeeded = 2;

// End of the first route: wall E in front, no panel needed
constexpr int kEndWallStopCm = 175;             // was 150: +25 for the soft stop roll.
                                                // Stop when wall E is this close to the rover front.
                                                // Step 6 then drives beside it at this distance, but
                                                // the curve in step 5 carries the rover closer: MEASURE
                                                // left_cm at the start of step 6 and correct this.
constexpr int kEndWallFanDeg = 20;              // look 20 deg to each side: a wall is wide
constexpr int kEndWallMinHits = 30;             // 30 of the 41 directions
constexpr uint32_t kEndWallSeenMs = 300;        // must stay seen this long
constexpr float kAfterEWallEndM = 0.40f;        // spare rule: stop this far after the end of wall E

// Panel on the right: counted for the page only
constexpr int kPanelMinCm = 40;
constexpr int kPanelMaxCm = 150;
constexpr int kPanelFanDeg = 15;
constexpr int kPanelMinHits = 5;
constexpr uint32_t kPanelSeenMs = 300;
constexpr uint32_t kPanelGoneMs = 1000;

// ---- Steps 6 to 21 ----
// All distances in cm are from the LiDAR centre: the Front / Left / Right numbers on the page
// (front_cm, left_cm, right_cm in the CSV). Your measures are in the comments; most ranges
// have 15-20 cm margin on each side, because the rover is never in exactly the same place.

// How a small thing (fire hydrant, bench leg, small pillar) is seen
constexpr int kSmallFanDeg = 8;                 // look 8 deg to each side
constexpr int kSmallMinHits = 2;                // a bench leg fills only 2-3 directions
constexpr uint32_t kSmallSeenMs = 200;          // must stay seen this long
constexpr uint32_t kSmallGoneMs = 500;          // must be gone this long before the next one counts
constexpr int kFarPillarMinHits = 4;            // steps 6, 18: a pillar 2-2.5 m away fills fewer directions
constexpr int kFollowWallMaxCm = 120;           // steps 9, 18, 19: the wall we follow counts as there

// Step 6: along wall E until a pillar on the right, then a little more
// Step 6 drives beside wall E on the left, at the distance step 4 stopped at.
constexpr int kEWallNearCm = 50;                // keep wall E between these two
constexpr int kEWallFarCm = 65;
constexpr int kEPillarMinCm = 165;              // your measure: about 220
constexpr int kEPillarMaxCm = 205;
constexpr float kAlongEMinM = 0.0f;             // look for the pillar only after this far (0 = at once)
constexpr float kAfterEPillarM = 0.10f;         // then drive this far and stop
constexpr float kAlongEMaxM = 15.0f;            // safety: stop the run if the pillar is not found

// Step 8: the side wall of E on the left
constexpr int kESideFindMaxCm = 120;            // your measure: 80, but after step 6 the wall
                                                // can be 95 cm away
constexpr float kFindESideMaxM = 5.0f;          // safety: stop the run if the wall is not found

// Step 9: along the side wall of E; after its end, on to the fire hydrant
// The rover drives at the middle of these two, and never further out than the second one.
constexpr int kESideNearCm = 50;                // follow the wall between these two
constexpr int kESideFarCm = 70;                 // your measure: 70 cm at the most
// Step 9 looks for the wall out to here. It has to be more than kESideFindMaxCm (130), or the
// wall step 8 just handed over could be too far away for step 9 to follow at all.
constexpr int kESideCatchCm = 150;
constexpr float kESideGoneM = 0.5f;             // the wall must be gone this far to count as ended
constexpr int kHydrantMinCm = 115;              // your measure: 130-140
constexpr int kHydrantMaxCm = 170;
constexpr float kHydrantMaxM = 6.0f;            // safety: after the wall end (your measure: about 3.5 m)
constexpr float kESideMaxM = 40.0f;             // safety: stop the run if the wall never ends

// ---- Steps 10 to 17: panel, beam, ramp, settle, small pillar ----
// Step 10: the panel on the left. It only says that the ramp comes next.
// Step 10 drives beside the wall of E, like step 9 but a little further out.
constexpr int kPanelWallNearCm = 70;            // keep the wall on the left between these two
constexpr int kPanelWallFarCm = 80;
constexpr int kPanelLeftMinCm = 185;            // your measure: 190-250
constexpr int kPanelLeftMaxCm = 260;
constexpr float kPanelMaxM = 15.0f;             // safety

// Step 11: straight on until the wall of I appears on the left: then the rover is at the ramp.
// Step 11 drives beside the wall of I, like steps 6, 9 and 18 do with their walls.
constexpr int kIWallNearCm = 200;               // keep the wall of I between these two
constexpr int kIWallFarCm = 230;
constexpr int kIWallCatchCm = 250;              // ...and look for it out to here
// Your measure: there is no wall of I in the first 3.5 m after the panel. It starts after
// the beam, or on the ramp. Before that the panel is the only thing on the left, and the
// rover would follow it, so the alignment stays switched off until here.
constexpr float kIWallFromM = 3.50f;
// The ramp is felt with the IMU, not seen. It only says step 11 is finished: nothing fails
// if it is never felt, the step then ends on kToRampMaxM instead.
constexpr float kRampPitchDeg = 4.0f;           // the nose tilts this much = on the ramp
constexpr float kRampFlatDeg = 2.0f;            // back inside this = level again
constexpr uint32_t kRampFlatMs = 1000;          // ...for this long = the ramp is finished
constexpr float kIWallSeenM = 2.00f;            // step 12 only. The wall of I must stay in sight
                                                // short panel is not taken for it
constexpr float kToRampMaxM = 12.0f;            // panel to the end of the ramp. Not a fault any
                                                // more: step 11 just ends here if the ramp was
                                                // never felt. Ramp about 8 m + the way to it.

// The beam at the ramp entrance (your measure: about 40 cm wide, on the right).
// The rover stops in front of it and looks at it while standing still, so a person is not taken
// for the beam: the beam keeps the same distance, a person moves or walks away.
constexpr int kBeamStopCm = 200;                // stop when something in front is this close
constexpr uint32_t kBeamHoldMs = 1500;          // it must stand at the same distance this long
// Going round the beam, without any turn on the spot: the rover aims kBeamAvoidDeg to the
// left until it has moved kBeamSideStepM sideways, then it straightens up again. Seeing the
// beam at all means the rover drifted right of the ramp, so this is a small correction.
constexpr float kBeamSideStepM = 0.60f;         // how far to the left it has to move
constexpr float kBeamAvoidDeg = 40.0f;          // how far it aims left while doing it

// Both front checks (the beam and the small pillar)
constexpr uint32_t kFrontGoneMs = 500;          // the thing only counts as gone after this long
constexpr int kFrontMoveCm = 15;                // it may move this much and still count as standing
constexpr uint32_t kWatchMaxMs = 5000;          // if it never stands still, the rover drives on
constexpr int kPillarFrontDeg = 10;             // narrow fan for the small pillar: at 230 cm it reaches
                                                // 40 cm to each side, so a rail beside the rover is ignored

// Step 12: straight beside the wall of building I
constexpr int kIWallMinCm = 190;                // your measure: 260-300. Wide enough to still find the
constexpr int kIWallMaxCm = 340;                // wall after a 50 cm step around the beam.
constexpr int kIWallRayMaxCm = 400;             // the wall of I is farther than kWallRayMaxCm
constexpr float kRampClearM = 5.00f;            // MEASURE: from the wall of I until fully off the ramp
constexpr bool kUseIWallRef = true;             // take the straight line for the next steps from this wall

// Step 12, after the ramp: stand still so the IMU settles, then correct from the wall of I
constexpr uint32_t kSettleMs = 3000;

// Step 12, last part: the small pillar in front, then stop
constexpr int kSmallPillarSeenCm = 230;         // your measure: stop about this far in front of it
constexpr uint32_t kSmallPillarHoldMs = 1500;   // it must stand still this long (a person walks away)
constexpr float kSmallPillarMaxM = 15.0f;       // safety

// Step 14: forward between the turns at the small pillar
constexpr float kAfterSmallPillarM = 1.50f;     // step 14, old way (your measure: 120-140 cm)
// ---- The new way from the small pillar to the K building ----
// Old way: turn 90 right, 1.5 m, turn 90 left, drive north to wall G, turn 90 right, along K.
// New way: turn kNewWayDeg right, drive one diagonal until the wall of the K building is in
// front, turn kNewWayDeg right again, then straight on to the step along wall K. Steps 16 and
// 17 are not used.
// Your plan: 10 m north from the small pillar, so at 45 degrees the diagonal is 14.1 m and the
// rover meets the wall about 10 m further east, which is in front of the K building.
constexpr float kNewWayDeg = 45.0f;             // both turns of the new way
constexpr int kNewWayStopCm = 210;              // stop this far in front of the K building wall
constexpr float kNewWayMaxM = 20.0f;            // safety: the wall must come before this

// Step 16: wall G in front, then stop
constexpr int kGStopCm = 235;                   // was 210: +25 for the soft stop roll.
                                                // Your measure: 180-190; it stops closer than this
constexpr float kToGMaxM = 30.0f;               // safety

// Step 18: along wall K on the left, count two pillars on the right
// Step 18 looks for wall K out to here, not kFollowWallMaxCm. MEASURED: after the turn in
// step 17 the rover started 157 cm from the wall and drifted to 258 cm over 19 m with no
// steering at all, because 157 was already outside the 120 cm the follower looks in.
constexpr int kKWallCatchCm = 300;
constexpr int kKWallNearCm = 80;                // follow wall K between these two (your measure: 80-90)
constexpr int kKWallFarCm = 90;
constexpr int kKPillarMinCm = 225;              // your measure: 240-250
constexpr int kKPillarMaxCm = 265;
constexpr int kKPillarsNeeded = 2;
constexpr float kAlongKMaxM = 30.0f;            // safety

// Step 19: past the end of wall K, wall G on the left, then stop
// Wall G on the left in step 19. MEASURED in four group 4 runs: 147, 148, 158, 161, 210, 213,
// 215 cm, and 259-283 in the last run. The old band 160-200 caught none of them. It starts just
// above kFollowWallMaxCm (120), which is where wall K stops counting, so the two cannot overlap.
constexpr int kGLeftMinCm = 130;
constexpr int kGLeftMaxCm = 320;
constexpr float kAfterKWallM = 2.30f;           // stop this far after the end of wall K
constexpr float kPastKMaxM = 15.0f;             // safety

// Step 21: the last pillar in front, then stop: mission finished
constexpr int kLastPillarStopCm = 80;           // was 55: +25 for the soft stop roll.
                                                // Your measure: about 30 from the rover front = 45 on the page;
                                                // it stops about 10 cm closer than this
constexpr float kLastPillarMaxM = 15.0f;        // safety

// ---- Test groups: one button each on the test page ----
// The rover drives only these steps and then stops. Put it where the first step starts,
// facing the way that step drives. facingDeg = that way, compared with the door direction:
// 0 = the same way as at the door, 90 = 90 deg to the right of it.
struct TestGroup {
  const char* name;
  int firstStep, lastStep;
  float facingDeg;
};
constexpr TestGroup kTestGroups[] = {
  {"B building to E building", 1, 5, 0},                // anywhere at the door, facing any way
  {"E building to I building", 6, 11, 90},              // at wall E, facing along it
  {"I building to K building", 12, 16, 0},              // beside the wall of I, before the pillar
  {"K building to H building, end of mission", 17, 21, 0},   // at wall G, before the turn right
};
constexpr int kTestGroupCount = sizeof(kTestGroups) / sizeof(kTestGroups[0]);

// Checked when you build: these numbers must fit together.
static_assert(kEndWallStopCm > kObstacleStopCm, "wall E: the obstacle stop would come first");
static_assert(kNewWayStopCm > kObstacleStopCm + kLidarToFrontCm, "the new way would hit the obstacle stop first");
static_assert(kLeftPillarFixDeg < kMaxHeadingErrorDeg, "the pillar correction would look like a lost line");
static_assert(kLeftPillarMinCm < kLeftPillarCm && kLeftPillarCm < kLeftPillarMaxCm, "the pillar distance must be inside its band");
static_assert(kSmallPillarSeenCm > kObstacleStopCm + kLidarToFrontCm, "step 12: the obstacle stop would come first");
static_assert(kBeamStopCm > kObstacleStopCm + kLidarToFrontCm, "the beam check must come before the obstacle stop");
static_assert(kLastPillarStopCm > kObstacleStopCm + kLidarToFrontCm, "step 21: the obstacle stop would come first");
static_assert(kTurnSpeed <= 0.50f, "0.50 is the most the rover accepts");
static_assert(kTurnDiff > 0.0f, "with no difference the rover drives straight and never turns");
static_assert(kTurnDiff <= kTurnSpeed, "the inner side must stay forward: kTurnDiff cannot pass kTurnSpeed");
static_assert(kEStopRampPerSec > kRampPerSec, "the emergency stop must brake faster than the normal stop");
static_assert(kEStopHardPerSec > kEStopRampPerSec, "the safety stop must brake faster than the normal emergency stop");
static_assert(kEndWallStopCm > kObstacleStopCm + kLidarToFrontCm, "wall E: the obstacle stop would come first");
static_assert(kGStopCm > kObstacleStopCm + kLidarToFrontCm, "wall G: the obstacle stop would come first");
static_assert(kObstacleHardStopCm < kObstacleStopCm, "the hard stop must be closer than the normal obstacle stop");
static_assert(kStartPanelMinCm < kStartPanelMaxCm, "the panel band is the wrong way round");
static_assert(kPanelLeadM > 0.0f, "the lead drive must move the rover, or it measures nothing new");
static_assert(kStartPanelGiveUpMs > kStartPanelHoldMs, "the rover needs time to hold the panel");
static_assert(kStartTurnRoomCm > kObstacleStopCm + kLidarToFrontCm, "the obstacle stop would fire before the turn");
static_assert(kStartBackClearCm < kStartTurnRoomCm, "the back check must be closer than the turn room");
static_assert(kStartBackSpeed <= kDriveSpeed, "rolling back must not be faster than driving");

