#pragma once
#include <Arduino.h>
#include <math.h>
#include "LidarScan.h"
#include "Settings.hpp"

// Returns true once, at the moment something appears. It must stay seen for onMs,
// and stay gone for offMs before it can count again.
class AppearFilter {
 public:
  AppearFilter(uint32_t onMs, uint32_t offMs) : onMs_(onMs), offMs_(offMs) {}

  void reset(uint32_t nowMs) {
    present_ = false;
    changeMs_ = nowMs;
  }
  
  bool update(bool seen, uint32_t nowMs) {
    if (seen == present_) {
      changeMs_ = nowMs;
      return false;
    }
    if (nowMs - changeMs_ < (seen ? onMs_ : offMs_)) return false;
    present_ = seen;
    changeMs_ = nowMs;
    return present_;
  }

 private:
  uint32_t onMs_, offMs_, changeMs_ = 0;
  bool present_ = false;
};

// The direction of a flat thing beside the rover, from how the side distance changes while the
// rover drives past it. It fits a straight line through all the readings.
class SideLine {
 public:
  void reset() { n_ = 0; sumM_ = sumCm_ = sumMM_ = sumMCm_ = sumHeading_ = 0; }

  // sideCm: the side distance now. stepM: how far the step has driven. headingDeg: the heading
  // now, counted from the door direction.
  void add(float sideCm, float stepM, float headingDeg) {
    if (n_ == 0) firstM_ = stepM;
    const float m = stepM - firstM_;
    lastM_ = stepM;
    sumM_ += m;
    sumCm_ += sideCm;
    sumMM_ += m * m;
    sumMCm_ += m * sideCm;
    sumHeading_ += headingDeg;
    ++n_;
  }

  bool seen() const { return n_ > 0; }
  float lengthM() const { return n_ > 0 ? lastM_ - firstM_ : 0; }
  float lastM() const { return lastM_; }
  float headingDeg() const { return sumHeading_ / n_; }   // average while it was seen
  float avgCm() const { return n_ > 0 ? sumCm_ / n_ : 0; }   // average side distance

  // How fast the side distance opens, as an angle. + = the distance grows.
  float openDeg() const {
    const float spread = n_ * sumMM_ - sumM_ * sumM_;
    if (n_ < 3 || spread <= 0) return 0;
    const float cmPerM = (n_ * sumMCm_ - sumM_ * sumCm_) / spread;
    return atanf(cmPerM / 100.0f) * RAD_TO_DEG;
  }

 private:
  int n_ = 0;
  float firstM_ = 0, lastM_ = 0;
  float sumM_ = 0, sumCm_ = 0, sumMM_ = 0, sumMCm_ = 0, sumHeading_ = 0;
};

class Route {
 public:
  // The numbers match kLastStep in Settings.hpp. The page uses DONE = 22 and FAULT = 23.
  enum Step : uint8_t {
    IDLE, FIND_DIRECTION, COUNT_PILLARS,                                                 //  0- 2
    TURN_RIGHT, DRIVE_TO_END, TURN_RIGHT_AT_E, FORWARD_ALONG_E,                          //  3- 6
    TURN_LEFT_AT_E, FIND_E_SIDE, ALONG_E_SIDE, FIND_PANEL, TO_RAMP,                      //  7-11
    CROSS_RAMP, TURN_RIGHT_AT_PILLAR, FORWARD_AFTER_PILLAR, TURN_LEFT_TO_G,              // 12-15
    DRIVE_TO_G, TURN_RIGHT_AT_G, ALONG_K, PAST_K, TURN_RIGHT_LAST, TO_LAST_PILLAR,       // 16-21
    DONE, FAULT                                                                          // 22-23
  };

  // Steps 11 and 12 do several things one after the other. Each one is a phase: it has its own
  // target heading, its own start time and its own start distance. The page shows which one runs.
  enum Phase : uint8_t { P_DRIVE, P_WATCH, P_SIDESTEP, P_TURN_BACK, P_SETTLE, P_PILLAR, P_ALIGN,
                         P_LOOK, P_BACK, P_SPIN, P_LEAD };


  struct Input {
    uint32_t nowMs;
    float headingDeg;   // 0 to 360, clockwise is positive
    float pitchDeg;     // nose up or down
    float rollDeg;      // leaning left or right
    bool imuOk, roverOk, lidarOk;
  };

  explicit Route(const LidarScan& lidar) : lidar_(lidar) {}

  // Starts at firstStep and stops after lastStep (see the test groups in Settings.hpp).
  // facingDeg: the way the rover faces now, compared with the door direction (0 for step 1).
  // Every turn is counted from the door direction, so the turns stay right in a test group.
  // newWay = false: the old way from the small pillar to wall K (two 90 degree turns and a
  // drive north). newWay = true: one diagonal, see kNewWayDeg in Settings.hpp.
  // simpleStart = true: step 1 is the old pair of steps, forward out of the door and then a
  // turn 90 left, with no looking for the wall. The rover must then be put down facing the
  // door direction, exactly as it had to be before.
  void start(const Input& in, int firstStep = FIND_DIRECTION, int lastStep = kLastStep,
             float facingDeg = 0, bool newWay = false, bool simpleStart = false) {
    newWay_ = newWay;
    simpleStart_ = simpleStart;
    startHeading_ = wrap360(in.headingDeg - facingDeg);
    targetHeading_ = in.headingDeg;
    lastStep_ = lastStep;
    pillars_ = walls_ = panels_ = 0;
    speed_ = pull_ = totalM_ = 0;
    beamDone_ = false;
    iWallDoorDeg_ = -1000;
    blocked_ = pausing_ = stepEnded_ = hardStop_ = lifted_ = turnEnded_ = false;
    lastMs_ = in.nowMs;
    enterStep(static_cast<Step>(firstStep), in.nowMs);
    note_ = "Driving";
  }

  // The STOP button. The wheels are not cut to 0 here: update() brakes them with eStop(),
  // which takes about half a second. Press STOP again while it is braking and it stops at once.
  void stopNow(const char* why) {
    if (kEStopHardOnSecondStop && step_ == IDLE && speed_ > 0) hardStop_ = true;
    if (running() && !pausing_) noteStepEnd(lastMs_, why);
    step_ = IDLE;
    note_ = why;
  }

  // Call this every 50 ms.
  void update(const Input& in) {
    pitchDeg_ = in.pitchDeg;
    const float dt = (in.nowMs - lastMs_) / 1000.0f;
    lastMs_ = in.nowMs;

    if (step_ == IDLE || step_ == DONE || step_ == FAULT) {
      eStop(dt, hardStop_);   // STOP, a fault or the end: always a ramp, never a cut
      return;
    }
    if (liftedOffGround(in, dt)) return;   // in somebody's hands: wait, keep the step as it is
    if (!in.roverOk) return fail("Rover link lost");
    if (!in.imuOk) return fail("IMU data lost");
    if (!in.lidarOk) return fail("LiDAR data lost");
    if (pausing_) return pause(in.nowMs, dt);

    switch (step_) {
      case FIND_DIRECTION: {   // find the wall of B and turn until it is on the LEFT
        // "Simple start" on the page: the old steps 1 and 2, in this one step. Forward out of
        // the door, then turn 90 left. No LiDAR, no looking: the rover has to be put down
        // facing the door direction. The step number does not change, only what it does.
        if (simpleStart_) {
          if (phase_ == P_SPIN) {
            if (turnFinished(in, dt)) finishStep(in.nowMs);
          } else {
            driveStraight(in, dt);
            if (reached(kFirstForwardM)) {
              note_ = "Turning left";
              startPhase(P_SPIN, in.nowMs, wrap360(startHeading_ - 90.0f));
            }
          }
          break;
        }

        // The rover may be put down facing any of the four ways. Nothing here trusts the
        // compass: only where the wall is. Step 1 needs the wall on the left, so:
        //
        //   wall LEFT    already right     -> finished, nothing moves
        //   wall BEHIND  turn 90 LEFT      -> the wall is then on the left
        //   wall FRONT   turn 90 RIGHT     -> the wall is then on the left
        //   wall RIGHT   turn 90 LEFT      -> the wall is then BEHIND, and the line above
        //                                    turns left once more. Two turns, and BOTH curve
        //                                    AWAY from the wall.
        //
        // A turn is a forward curve, not a turn on the spot: it reaches one radius forward AND
        // one radius to the turning side. That is why a wall on the right is answered with a
        // LEFT turn, and why kStartTurnRoomCm must be as big as the radius. Without the room,
        // the rover rolls back first (P_BACK) and then looks again.
        switch (phase_) {
          case P_SPIN:                                   // turning to the heading P_LOOK chose
            if (turnFinished(in, dt)) {
              backDone_ = false;                         // a new place: rolling back is allowed again
              note_ = "Looking for the wall";
              startPhase(P_LOOK, in.nowMs, in.headingDeg);
            }
            break;

          case P_BACK:                                   // making room in front for the turn
            if (backOff(in, dt)) {
              backDone_ = true;                          // rolling back has been tried here
              note_ = "Looking for the wall";
              startPhase(P_LOOK, in.nowMs, in.headingDeg);
            }
            break;

          default: {                                     // P_LOOK: stand still and decide
            brake(kEStopRampPerSec * dt);   // normally already 0; never a cut if it is not

            if (found_ > kStartMaxTurns) { fail("Wall never came to the left"); break; }

            // Where is the wall? 1 = left, 2 = behind, 3 = front, 4 = right, 0 = nowhere. The
            // answer has to stay the same for kStartLookMs before the rover acts on it: this is
            // the one reading that sets startHeading_, and every later turn in the route is
            // counted from that, so one bad LiDAR frame here would put the whole mission out.
            const uint8_t saw = wallAt(270, kStartWallMaxCm) ? 1 :
                                wallAt(180, kStartWallMaxCm) ? 2 :
                                wallAt(0, kStartWallMaxCm) ? 3 :
                                wallAt(90, kStartWallMaxCm) ? 4 : 0;
            if (saw != lookSaw_) { lookSaw_ = saw; holdSinceMs_ = in.nowMs; }
            if (in.nowMs - holdSinceMs_ < kStartLookMs) {
              note_ = saw == 0 ? "Looking: no wall yet" : "Looking: checking the wall";
              break;
            }
            if (saw == 0) { fail("No wall found at the start"); break; }

            // Condition 1: the wall is already on the left. Whatever the rover faces now IS the
            // along-the-wall direction, so the door direction is 90 deg to the right of it.
            // Every later turn is counted from that, so it is set here and nowhere else.
            if (saw == 1) {
              startHeading_ = wrap360(in.headingDeg + 90.0f);
              note_ = "Wall on the left: ready";
              finishStep(in.nowMs);
              break;
            }

            // Condition 4: the wall is on the right, so the rover faces the opposite way and
            // needs 180 deg. Two turns the same way is the only way to get 180 deg out of a
            // curve, and that always ends 2 x radius (3.7 m) to the side: turning right drives
            // into the wall, turning left leaves the wall too far away to follow. Neither
            // works, so by default the rover says so instead of trying. See Settings.hpp.
            if (saw == 4 && !kStartAllowTurnAround) {
              fail("Facing the wrong way: turn me around");
              break;
            }

            // Only a wall in FRONT is answered with a right turn. Behind and right both turn
            // left, which is away from the wall in both cases.
            const bool toRight = saw == 3;

            // Room for the curve: one radius ahead, and one radius on the side it sweeps into.
            const int frontCm = frontMinCm(kFrontConeDeg);
            const int sideCm = sideMinCm(toRight ? 90 : 270, kFrontConeDeg, kLidarMinCm, kStartTurnRoomCm);
            const bool noFront = frontCm > 0 && frontCm < kStartTurnRoomCm;
            if (noFront || sideCm > 0) {
              if (sideCm > 0) { fail("No room to turn: the side is blocked"); break; }
              if (backDone_) { fail("No room to turn, even after rolling back"); break; }
              note_ = "Too close: rolling back";
              startPhase(P_BACK, in.nowMs, in.headingDeg);
              break;
            }

            ++found_;                                    // one more turn used up
            lookSaw_ = 0;                                // look again from the new direction
            note_ = saw == 2 ? "Wall behind: turning left" :
                    saw == 3 ? "Wall in front: turning right" : "Wall right: turning left";
            startPhase(P_SPIN, in.nowMs, wrap360(in.headingDeg + (toRight ? 90.0f : -90.0f)));
            break;
          }
        }
        break;
      }

      case COUNT_PILLARS:
        // The first kBeforePillarsM are only driving: nothing is counted there. It carries the
        // rover clear of the door and of whatever stands at the start of the wall.
        keepWallDistance(in, wrap360(startHeading_ - 90.0f), kWallNearCm, kWallFarCm);
        driveStraight(in, dt);
        if (stepM_ >= kBeforePillarsM) {
          if (pillarFilter_.update(pillarOnRight(), in.nowMs) &&
              (pillars_ == 0 || stepM_ - lastPillarM_ >= kPillarMinGapM)) {
            ++pillars_;               // a new pillar, far enough from the last one
            lastPillarM_ = stepM_;
          }
          if (wallFilter_.update(wallOnLeft(), in.nowMs)) ++walls_;
        }
        if (pillars_ >= kPillarsNeeded && walls_ >= kWallsNeeded) nextStepNoStop(in.nowMs);
        else if (stepM_ >= kCountMaxM) fail("Pillars or walls not found");
        break;

      case TURN_RIGHT:
        if (turnFinished(in, dt)) finishStep(in.nowMs);
        break;

      case DRIVE_TO_END:
        // Three parts. First kPanelLeadM of driving, which carries the rover far enough along
        // for the panel to be beside it. Then it stands still and lines up on that panel. Then
        // it drives to wall E, which is everything below and is unchanged.
        if (phase_ == P_LEAD) {
          driveStraight(in, dt);
          if (reached(kPanelLeadM)) {
            note_ = "Looking at the panel";
            holdSinceMs_ = in.nowMs;   // the hold starts here, not when the step began
            startPhase(P_ALIGN, in.nowMs, targetHeading_);
          }
          break;
        }
        if (phase_ == P_ALIGN) {
          float panelCm = 0, panelDeg = 0;
          const bool seen = panelRight(panelCm, panelDeg);
          const bool good = seen && panelCm >= kStartPanelMinCm && panelCm <= kStartPanelMaxCm &&
                            fabsf(panelDeg) <= kStartPanelMaxDeg;

          // Why it is not good yet, so the page says what to move.
          if (!seen) note_ = "No panel on the right";
          else if (panelCm < kStartPanelMinCm) note_ = "Panel too close";
          else if (panelCm > kStartPanelMaxCm) note_ = "Panel too far";
          else if (!good) note_ = "Not parallel to the panel";
          else note_ = "Panel OK, holding still";

          if (!good) {
            holdSinceMs_ = in.nowMs;   // one bad reading and the hold time starts again
            if (in.nowMs - phaseMs_ >= kStartPanelGiveUpMs) fail("Not lined up on the panel");
          } else if (in.nowMs - holdSinceMs_ >= kStartPanelHoldMs) {
            // Held long enough, so the reading is believed. The panel runs along the way to
            // wall E, so its direction IS the door direction. Correcting that is better than
            // turning on the spot: driveStraight below steers the rover onto the corrected
            // line over the first metres, which the gearboxes like far better.
            resetDoorDirection(wrap360(in.headingDeg + panelDeg), kStartPanelMaxDeg);
            note_ = "Driving to wall E";
            startPhase(P_DRIVE, in.nowMs, startHeading_);
          }
          break;   // the wheels are left at 0: nothing moves in this phase
        }
        driveStraight(in, dt);
        if (panelFilter_.update(panelOnRight(), in.nowMs)) ++panels_;   // for the page only
        if (kUsePanelRef && !refDone_) {
          const float cm = rayCm(90);
          if (stepM_ <= kPanelRefEndM && cm >= kPanelRefMinCm && cm <= kPanelRefMaxCm) {
            line_.add(cm, stepM_, wrap180(in.headingDeg - startHeading_));
          } else if (stepM_ > kPanelRefEndM || (line_.seen() && stepM_ - line_.lastM() > 0.30f)) {
            // The panel has passed. The door direction is along the panel.
            resetDoorDirection(lineHeading(false), kPanelRefMaxDeg);
            refDone_ = true;
          }
        }
        // The three pillars on the left all stand kLeftPillarCm from the line the rover should
        // drive. Every pillar it passes is measured: the difference is how far it has drifted
        // sideways, and it aims kLeftPillarFixDeg back toward the line until that is used up.
        // If no pillar is seen, nothing happens and the rover drives as before.
        if (kUseLeftPillars) {
          if (fixUntilM_ > 0) {                       // a correction is running
            if (stepM_ >= fixUntilM_) {
              fixUntilM_ = -1;
              targetHeading_ = startHeading_;         // back onto the straight line
              note_ = "Driving to wall E";
            }
          } else if (smallFilter_.update(smallLeft(kLeftPillarMinCm, kLeftPillarMaxCm), in.nowMs) &&
                     stepM_ - lastLeftPillarM_ >= kPillarMinGapM) {
            lastLeftPillarM_ = stepM_;
            const int cm = sideMinCm(270, kSmallFanDeg, kLeftPillarMinCm, kLeftPillarMaxCm);
            const float errCm = cm - (float)kLeftPillarCm;     // + = too far right of the line
            if (cm > 0 && fabsf(errCm) >= kLeftPillarDeadCm) {
              const float fixM = min(fabsf(errCm) / 100.0f, kLeftPillarMaxFixM);
              fixUntilM_ = stepM_ + fixM / sinf(kLeftPillarFixDeg * DEG_TO_RAD);
              targetHeading_ = wrap360(startHeading_ + (errCm > 0 ? -kLeftPillarFixDeg : kLeftPillarFixDeg));
              headingBadSinceMs_ = in.nowMs;   // aiming off the line on purpose
              note_ = errCm > 0 ? "Pillar: going back left" : "Pillar: going back right";
            }
          }
        }

        if (endWallFilter_.update(stepM_ >= kToEndMinM && frontWallClose(), in.nowMs)) {
          ++walls_;                      // wall E counts as wall 3
          finishStep(in.nowMs);          // the pause brakes it down: kEndWallStopCm pays for the roll
        } else if (stepM_ >= kToEndMaxM) {
          fail("Wall E not found");
        }
        break;

      case TURN_RIGHT_AT_E:
        if (turnFinished(in, dt)) finishStep(in.nowMs);   // the curve rolls forward: wall E is 80 cm away
        break;

       case FORWARD_ALONG_E: {   // 6: along wall E until a pillar on the right, then kAfterEPillarM more
        // Keep the distance to wall E on the left, like steps 2, 9, 18 and 19 do with their walls.
        if (wallLeft(kLidarMinCm, kFollowWallMaxCm)) {
          keepWallDistance(in, startHeading_, kEWallNearCm, kEWallFarCm);
        }
        driveStraight(in, dt);
        if (wallLeft(kLidarMinCm, kFollowWallMaxCm)) lastWallM_ = stepM_;   // wall E is still beside the rover
        if (kUseWallERef && !refDone_) {
          if (stepM_ < kWallERefM) {
            watchSide(in, 270);   // wall E
          } else {
            // The door direction is 90 deg to the left of wall E. The rover then drives parallel to it.
            resetDoorDirection(lineHeading(true) - 90.0f, kWallRefMaxDeg);
            refDone_ = true;
          }
        }
        // The same pillar check as in step 2: enough directions, seen long enough, and far enough
        // from the pillar before. The step ends kAfterEPillarM after pillar number kEPillarsNeeded.
        const bool seen = stepM_ >= kAlongEMinM && hits(90, kPillarFanDeg, kEPillarMinCm, kEPillarMaxCm) >= kPillarMinHits;
        if (pillarFilter_.update(seen, in.nowMs) && (found_ == 0 || stepM_ - lastPillarM_ >= kPillarMinGapM)) {
          ++found_;
          lastPillarM_ = stepM_;
          if (found_ == kEPillarsNeeded) foundAtM_ = stepM_;   // remember where the last pillar was
        }
        // Spare rule: the pillar was missed, but wall E has ended on the left.
        const bool wallEnded = foundAtM_ < 0 && lastWallM_ > 0 && lastWallM_ >= kAlongEMinM && reached(lastWallM_ + kAfterEWallEndM);
        if (foundAtM_ >= 0 && reached(foundAtM_ + kAfterEPillarM)) finishStep(in.nowMs);
        else if (wallEnded) finishStep(in.nowMs);
        else if (stepM_ >= kAlongEMaxM) fail("Pillar along E not found");
        break;
      }

      case TURN_LEFT_AT_E:
        if (turnFinished(in, dt)) finishStep(in.nowMs);
        break;

      case FIND_E_SIDE:   // 8: the side wall of E on the left, closer than kESideFindMaxCm
        driveStraight(in, dt);
        if (wallFilter_.update(wallLeft(kLidarMinCm, kESideFindMaxCm), in.nowMs)) {
          ++walls_;                      // the side wall of E counts as wall 4
          nextStepNoStop(in.nowMs);
        } else if (stepM_ >= kFindESideMaxM) {
          fail("Side wall of E not found");
        }
        break;

      case ALONG_E_SIDE: {   // 9: along the side wall of E; after its end, on to the fire hydrant
        // Caught out to kESideCatchCm, not kFollowWallMaxCm: step 8 hands over with the wall
        // up to 130 cm away, and the rover has to be able to pull itself in from there.
        const bool wallThere = wallLeft(kLidarMinCm, kESideCatchCm);
        if (wallThere) {
          keepWallDistance(in, startHeading_, kESideNearCm, kESideFarCm);
          lastWallM_ = stepM_;
        }
        driveStraight(in, dt);
        const bool wallEnded = stepM_ - lastWallM_ >= kESideGoneM;
        if (smallFilter_.update(wallEnded && smallLeft(kHydrantMinCm, kHydrantMaxCm), in.nowMs)) {
          nextStepNoStop(in.nowMs);      // the fire hydrant
        } else if (wallEnded && stepM_ - lastWallM_ >= kHydrantMaxM) {
          fail("Fire hydrant not found");
        } else if (stepM_ >= kESideMaxM) {
          fail("Side wall of E did not end");
        }
        break;
      }

      case FIND_PANEL:   // 10: beside the wall of E, and the panel on the left says the ramp comes next
        // The same wall keeping as step 9, a little further out. If the wall is not there any
        // more, nothing happens here and the rover simply drives straight on.
        if (wallLeft(kLidarMinCm, kFollowWallMaxCm)) {
          keepWallDistance(in, startHeading_, kPanelWallNearCm, kPanelWallFarCm);
        }
        driveStraight(in, dt);
        if (panelFilter_.update(panelLeft(kPanelLeftMinCm, kPanelLeftMaxCm), in.nowMs)) {
          ++panels_;
          nextStepNoStop(in.nowMs);
        } else if (stepM_ >= kPanelMaxM) {
          fail("Panel not found");
        }
        break;

      case TO_RAMP:   // 11: straight on. The wall of I on the left says the ramp is reached.
        switch (phase_) {
          case P_WATCH:   // standing still in front of something: is it the beam?
            if (watchFront(in, dt, kFrontConeDeg, kBeamStopCm, kBeamHoldMs)) {
              beamDone_ = true;            // the beam is passed: it is never looked for again
              note_ = "Beam: a little to the left";
              startPhase(P_SIDESTEP, in.nowMs, wrap360(startHeading_ - kBeamAvoidDeg));
            } else if (watchGone_) {
              note_ = "Forward to the ramp";
              startPhase(P_DRIVE, in.nowMs, startHeading_);   // it moved away, or it is not the beam
            }
            break;

          case P_SIDESTEP: {
            // Aiming kBeamAvoidDeg to the left. The rover only has to move kBeamSideStepM
            // sideways, so it drives that much divided by the sine of the angle.
            driveStraight(in, dt);
            const float diagonalM = kBeamSideStepM / sinf(kBeamAvoidDeg * DEG_TO_RAD);
            if (stepM_ - phaseM_ >= diagonalM) {
              note_ = "Beam: straightening up";
              startPhase(P_TURN_BACK, in.nowMs, startHeading_);
            }
            break;
          }

          case P_TURN_BACK:
            // Back to the old direction. It keeps rolling: no turn on the spot, no stop.
            driveStraight(in, dt);
            if (fabsf(wrap180(startHeading_ - in.headingDeg)) <= kTurnToleranceDeg) {
              note_ = "Forward over the ramp";
              startPhase(P_DRIVE, in.nowMs, startHeading_);
            }
            break;

          default: {   // P_DRIVE: over the ramp, beside the wall of I, watching ahead for the beam
            // Keep the distance to the wall of I on the left, the same as steps 6, 9 and 18 do
            // with their walls. It is caught from further away: the wall of I is about 2 m off.
            // Not in the first kIWallFromM: there is no wall of I there yet, but the panel from
            // step 10 is still on the left at about the same distance and would be followed.
            if (stepM_ >= kIWallFromM && wallLeft(kLidarMinCm, kIWallCatchCm)) {
              keepWallDistance(in, startHeading_, kIWallNearCm, kIWallFarCm);
            }
            driveStraight(in, dt);

            if (rampFinished(in)) {
              finishStep(in.nowMs);                    // the nose went up and came back level
            } else if (!beamDone_ && smallFilter_.update(somethingFront(kBeamStopCm, kFrontConeDeg), in.nowMs)) {
              note_ = "Checking the beam";
              startPhase(P_WATCH, in.nowMs, targetHeading_);
            } else if (stepM_ >= kToRampMaxM) {
              note_ = "Ramp not felt, going on";
              finishStep(in.nowMs);                    // the ramp is only an indication, not a fault
            }
            break;
          }
        }
        break;

      case CROSS_RAMP:   // 12: straight beside the wall of I, stand still, then on to the small pillar
        switch (phase_) {
          case P_SETTLE:   // the gyro settles best when the rover does not move
            // Brake it down instead of cutting the power. The settle time only starts once the
            // wheels are at 0, or the IMU would be settling while the rover is still rolling.
            if (!brake(kEStopRampPerSec * dt)) { phaseMs_ = in.nowMs; break; }
            if (in.nowMs - phaseMs_ < kSettleMs) break;
            // The rover did not move here, so any heading change is the IMU settling. It is added to
            // the wall of I measurement, which was taken while driving beside it.
            if (kUseIWallRef) {
              resetDoorDirection(iWallDoorDeg_ + wrap180(in.headingDeg - settleHeading_), kWallRefMaxDeg);
            }
            note_ = "Looking for the small pillar";
            startPhase(P_PILLAR, in.nowMs, startHeading_);
            break;

          case P_WATCH:   // standing still in front of something: is it the small pillar?
            if (watchFront(in, dt, kPillarFrontDeg, kSmallPillarSeenCm, kSmallPillarHoldMs)) {
              finishStep(in.nowMs);        // step 13 turns right
            } else if (watchGone_) {
              startPhase(P_PILLAR, in.nowMs, startHeading_);   // it walked away, or it is not the pillar
            }
            break;

          case P_PILLAR:
            driveStraight(in, dt);
            if (smallFilter_.update(somethingFront(kSmallPillarSeenCm, kPillarFrontDeg), in.nowMs)) {
              note_ = "Checking the small pillar";
              startPhase(P_WATCH, in.nowMs, targetHeading_);
            } else if (stepM_ >= kRampClearM + kSmallPillarMaxM) {
              fail("Small pillar not found");
            }
            break;

          default:   // P_DRIVE: straight over the ramp, measuring the wall of I on the left
            driveStraight(in, dt);
            if (wallLeft(kIWallMinCm, kIWallMaxCm)) watchSide(in, 270, kIWallRayMaxCm);
            if (reached(kRampClearM)) {
              iWallDoorDeg_ = lineHeading(true);   // the rover drives along this wall
              settleHeading_ = in.headingDeg;
              note_ = "Standing still, IMU settling";
              startPhase(P_SETTLE, in.nowMs, targetHeading_);
            }
            break;
        }
        break;

      case TURN_RIGHT_AT_PILLAR:   // 13
      case TURN_RIGHT_AT_G:        // 17
      case TURN_RIGHT_LAST:        // 20
        if (turnFinished(in, dt)) finishStep(in.nowMs);   // the direction is set in enterStep()
        break;

      case TURN_LEFT_TO_G:         // 15: the second turn, now along the K building
        // After this turn the new way already faces along wall K, so steps 16 and 17 are skipped.
        if (turnFinished(in, dt)) {
          if (newWay_) finishStepJump(in.nowMs, ALONG_K);
          else finishStep(in.nowMs);
        }
        break;

      case FORWARD_AFTER_PILLAR:   // 14: between the two turns
        driveStraight(in, dt);
        if (!newWay_) {
          if (reached(kAfterSmallPillarM)) finishStep(in.nowMs);   // old way: a short hop
        } else if (endWallFilter_.update(wallFront(kNewWayStopCm), in.nowMs)) {
          finishStep(in.nowMs);      // new way: the diagonal ends at the wall of the K building
        } else if (stepM_ >= kNewWayMaxM) {
          fail("K building not found on the diagonal");
        }
        break;

      case DRIVE_TO_G:   // 16: wall G in front, then stop
        driveStraight(in, dt);
        if (endWallFilter_.update(wallFront(kGStopCm), in.nowMs)) {
          finishStep(in.nowMs);          // the pause brakes it down: kGStopCm pays for the roll
        } else if (stepM_ >= kToGMaxM) {
          fail("Wall G not found");
        }
        break;

      case ALONG_K:   // 18: along wall K on the left, count two pillars on the right
        // Wall K is caught from much further out than the other walls: after the turn in step 17
        // the rover can be 1.5-2.5 m away from it, and the usual kFollowWallMaxCm would never see it.
        if (wallLeft(kLidarMinCm, kKWallCatchCm)) keepWallDistance(in, wrap360(startHeading_ + 90.0f), kKWallNearCm, kKWallFarCm);
        driveStraight(in, dt);
        if (wallFilter_.update(wallLeft(kLidarMinCm, kFollowWallMaxCm), in.nowMs)) ++walls_;   // wall K
        if (pillarFilter_.update(farPillarRight(kKPillarMinCm, kKPillarMaxCm), in.nowMs)) ++found_;
        if (found_ >= kKPillarsNeeded) nextStepNoStop(in.nowMs);
        else if (stepM_ >= kAlongKMaxM) fail("Pillars along K not found");
        break;

      case PAST_K: {   // 19: past the end of wall K (wall G on the left), then stop
        const bool kThere = wallLeft(kLidarMinCm, kFollowWallMaxCm);
        if (kThere) {
          keepWallDistance(in, wrap360(startHeading_ + 90.0f), kKWallNearCm, kKWallFarCm);
          lastWallM_ = stepM_;           // wall K is still there
        }
        driveStraight(in, dt);
        if (wallFilter_.update(!kThere && wallLeft(kGLeftMinCm, kGLeftMaxCm), in.nowMs)) found_ = 1;   // wall G
        if (reached(lastWallM_ + kAfterKWallM)) {
          if (found_) finishStep(in.nowMs);
          else fail("Wall G not seen on the left");
        } else if (stepM_ >= kPastKMaxM) {
          fail("End of wall K not found");
        }
        break;
      }

      case TO_LAST_PILLAR:   // 21: the last pillar in front, then stop: mission finished
        driveStraight(in, dt);
        if (smallFilter_.update(somethingFront(kLastPillarStopCm, kPillarFrontDeg), in.nowMs)) {
          finishStep(in.nowMs);          // the pause brakes it down: kLastPillarStopCm pays for the roll
        } else if (stepM_ >= kLastPillarMaxM) {
          fail("Last pillar not found");
        }
        break;

      default:
        break;
    }
  }

  // Everything the page needs to show.
  Step step() const { return step_; }
  bool running() const { return step_ != IDLE && step_ != DONE && step_ != FAULT; }
  bool blocked() const { return blocked_; }
  float left() const { return left_; }
  float right() const { return right_; }
  float lastResetDeg() const { return lastResetDeg_; }   // last change of the door direction
  float pitchDeg() const { return pitchDeg_; }           // newest IMU pitch, for the CSV
  bool newWay() const { return newWay_; }   // which way to wall K this run uses
  bool simpleStart() const { return simpleStart_; }   // step 1: the old pair, not the new look
  int pillars() const { return pillars_; }
  int walls() const { return walls_; }
  int panels() const { return panels_; }
  float totalM() const { return totalM_; }
  float targetHeading() const { return targetHeading_; }
  const char* note() const { return note_; }

  // True once after a step has ended: which step, how long it worked (the pause after it is
  // not counted) and "done" or why the run stopped. main.cpp saves it in the step-times CSV.
  bool takeEndedStep(Step& step, uint32_t& ms, const char*& result) {
    if (!stepEnded_) return false;
    stepEnded_ = false;
    step = endedStep_;
    ms = endedMs_;
    result = endedResult_;
    return true;
  }
  // The curve turn that just finished, for turns.csv. False when there is nothing new.
  bool takeEndedTurn(uint8_t& step, bool& toRight, float& deg, float& groundM,
                     uint32_t& ms, float& outer, float& inner) {
    if (!turnEnded_) return false;
    turnEnded_ = false;
    step = turnStep_;
    toRight = turnRight_;
    deg = turnDeg_;
    groundM = turnM_;
    ms = turnMs_;
    outer = turnOuter_;
    inner = turnInner_;
    return true;
  }
  // How many LiDAR directions see a pillar or a wall right now (for the run log).
  int pillarHits() const { return hits(90, kPillarFanDeg, kPillarMinCm, kPillarMaxCm); }
  int wallHits() const { return hits(270, kWallFanDeg, kLidarMinCm, kWallMaxCm); }

  // Names for the page: at most 31 characters (WEBpage.hpp keeps 32).
  static const char* name(Step step) {
    switch (step) {
      case IDLE: return "Not started";
      case FIND_DIRECTION: return "Finding the way to face";
      case COUNT_PILLARS: return "Counting pillars and walls";
      case TURN_RIGHT: return "Turning right";
      case DRIVE_TO_END: return "Driving to wall E";
      case TURN_RIGHT_AT_E: return "Turning right at wall E";
      case FORWARD_ALONG_E: return "Along wall E, to the pillar";
      case TURN_LEFT_AT_E: return "Turning left after wall E";
      case FIND_E_SIDE: return "Looking for the side wall of E";
      case ALONG_E_SIDE: return "Along E side, to the hydrant";
      case FIND_PANEL: return "Looking for the panel";
      case TO_RAMP: return "To the ramp, beam check";
      case CROSS_RAMP: return "Over the ramp to the pillar";
      case TURN_RIGHT_AT_PILLAR: return "Turning at the small pillar";
      case FORWARD_AFTER_PILLAR: return "Forward to the next turn";
      case TURN_LEFT_TO_G: return "Second turn, along K";
      case DRIVE_TO_G: return "Driving to wall G";
      case TURN_RIGHT_AT_G: return "Turning right at wall G";
      case ALONG_K: return "Along wall K, 2 pillars right";
      case PAST_K: return "Past the end of wall K";
      case TURN_RIGHT_LAST: return "Last turn right";
      case TO_LAST_PILLAR: return "To the last pillar";
      case DONE: return "Finished";
      case FAULT: return "Stopped by safety";
    }
    return "Unknown";
  }

 private:
  static float wrap180(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
  }

  static float wrap360(float deg) {
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f) deg += 360.0f;
    return deg;
  }

  // ---- What the LiDAR sees ----
  // Counts the 1-degree directions in a fan that see something between minCm and maxCm.
  int hits(int centerDeg, int halfDeg, int minCm, int maxCm) const {
    int count = 0;
    for (int angle = centerDeg - halfDeg; angle <= centerDeg + halfDeg; ++angle) {
      const int cm = lidar_.distanceMm(angle) / 10;
      if (cm >= minCm && cm <= maxCm) ++count;
    }
    return count;
  }

  bool obstacleInFront() const {
    return hits(0, kFrontConeDeg, kLidarMinCm, kObstacleStopCm + kLidarToFrontCm) >= kObstacleMinHits;
  }
  // So close to the rover's front that it must not roll any further.
  bool veryCloseInFront() const {
    return hits(0, kFrontConeDeg, kLidarMinCm, kObstacleHardStopCm + kLidarToFrontCm) >= kObstacleMinHits;
  }
  bool wallOnLeft() const { return wallHits() >= kWallMinHits; }
  // Step 1: a wall in ANY direction. 0 = front, 90 = right, 180 = back, 270 = left. The same
  // test as wallOnLeft, so a wall counts here exactly when it would count there.
  bool wallAt(int deg, int maxCm) const { return hits(deg, kWallFanDeg, kLidarMinCm, maxCm) >= kWallMinHits; }
  bool pillarOnRight() const { return pillarHits() >= kPillarMinHits; }

  bool panelOnRight() const {
    return hits(90, kPanelFanDeg, kPanelMinCm, kPanelMaxCm) >= kPanelMinHits;
  }
  // Wall E: something wide in front, closer than kEndWallStopCm to the rover's front.
  bool frontWallClose() const {
    return hits(0, kEndWallFanDeg, kLidarMinCm, kEndWallStopCm + kLidarToFrontCm) >= kEndWallMinHits;
  }

  // ---- Checks for steps 6 to 21. All distances are from the LiDAR centre, like the page. ----
  // A wall on the left: many directions see it.
  bool wallLeft(int minCm, int maxCm) const { return hits(270, kWallFanDeg, minCm, maxCm) >= kWallMinHits; }
  // Something small on the left (fire hydrant, bench leg): a few directions see it.
  bool smallLeft(int minCm, int maxCm) const { return hits(270, kSmallFanDeg, minCm, maxCm) >= kSmallMinHits; }
  bool panelLeft(int minCm, int maxCm) const { return hits(270, kPanelFanDeg, minCm, maxCm) >= kPanelMinHits; }
  // A pillar 2-2.5 m away on the right.
  bool farPillarRight(int minCm, int maxCm) const { return hits(90, kPillarFanDeg, minCm, maxCm) >= kFarPillarMinHits; }
  // A wall in front, closer than maxCm.
  bool wallFront(int maxCm) const { return hits(0, kEndWallFanDeg, kLidarMinCm, maxCm) >= kEndWallMinHits; }
  // Anything in front (a pillar), closer than maxCm. Looks as wide as the obstacle check.
  // fanDeg: how far to each side it looks. Wide for the beam, narrow for the small pillar, because
  // a wide fan at 230 cm also sees things more than a metre to the side.
  bool somethingFront(int maxCm, int fanDeg) const { return hits(0, fanDeg, kLidarMinCm, maxCm) >= kSmallMinHits; }

  
  // ---- Steps 2, 9, 18, 19: drive parallel to the wall on the left ----
  // Average distance in cm around one direction. 0 if fewer than 3 good readings, or if they
  // do not agree: then the ray is at the end of a wall and half sees what is behind it.
  float rayCm(int centerDeg, int maxCm = kWallRayMaxCm) const {
    float sum = 0;
    int count = 0, lowest = 10000, highest = 0;
    for (int angle = centerDeg - 2; angle <= centerDeg + 2; ++angle) {
      const int cm = lidar_.distanceMm(angle) / 10;
      if (cm >= kLidarMinCm && cm <= maxCm) {
        sum += cm;
        ++count;
        lowest = min(lowest, cm);
        highest = max(highest, cm);
      }
    }
    if (count < 3 || highest - lowest > kWallRaySpreadCm) return 0;
    return sum / count;
  }

  // Two rays, kWallRayDeg in front of and behind the left side, give the wall's direction and
  // distance. The rover aims along the wall: a little toward it when farther than the middle of
  // nearCm..farCm, a little away when closer. With no clear wall (a door, the gap
  // between B and C) it keeps the last heading.
  void keepWallDistance(const Input& in, float pathHeading, int nearCm, int farCm) {
    const float front = rayCm(270 + kWallRayDeg);
    const float back = rayCm(270 - kWallRayDeg);
    if (front <= 0 || back <= 0) return;
    const float ray = kWallRayDeg * DEG_TO_RAD;
    const float angle = atanf((front - back) / ((front + back) * tanf(ray)));   // + = pointing away from the wall
    const float wallHeading = wrap360(in.headingDeg - angle * RAD_TO_DEG);
    if (fabsf(wrap180(wallHeading - pathHeading)) > kWallMaxAngleDeg) return;   // a door or a corner, not the wall
    const float wallCm = 2 * cosf(ray) * cosf(angle) * front * back / (front + back);   // like "Left" on the page
    const float middleCm = (nearCm + farCm) / 2.0f;
    const float steer = constrain((wallCm - middleCm) * kWallGain, -kWallMaxSteerDeg, kWallMaxSteerDeg);
    targetHeading_ = wrap360(wallHeading - steer);   // - = to the left, toward the wall
  }

  // ---- Step 4: the panel on the right, measured while standing still ----
  // Two rays, kWallRayDeg in front of and behind the right side: exactly how the wall on the
  // left is measured, mirrored. If the two distances are the same, the rover is parallel to the
  // panel. cm comes back as the distance to it, angleDeg as how far the nose points away from
  // it (+ = the nose is turned to the left of the panel). false = no clear panel there.
  bool panelRight(float& cm, float& angleDeg) const {
    const float front = rayCm(90 - kWallRayDeg, kStartPanelMaxCm + 100);
    const float back = rayCm(90 + kWallRayDeg, kStartPanelMaxCm + 100);
    if (front <= 0 || back <= 0) return false;
    const float ray = kWallRayDeg * DEG_TO_RAD;
    const float angle = atanf((front - back) / ((front + back) * tanf(ray)));
    angleDeg = angle * RAD_TO_DEG;
    cm = 2 * cosf(ray) * cosf(angle) * front * back / (front + back);
    return true;
  }

  // ---- Reset the door direction from a flat thing beside the rover ----
  // Adds the side distance now (270 = left, 90 = right) to the line, if the reading is good.
  void watchSide(const Input& in, int sideDeg, int maxCm = kWallRayMaxCm) {
    const float cm = rayCm(sideDeg, maxCm);
    if (cm > 0) line_.add(cm, stepM_, wrap180(in.headingDeg - startHeading_));
  }

  // The compass direction of the thing the rover drove past. A thing on the left that gets
  // farther away means the rover points to the right of it; on the right it is the other way.
  float lineHeading(bool onLeft) const {
    if (line_.lengthM() < kRefMinLenM) return -1000;   // not seen long enough
    const float open = line_.openDeg();
    return startHeading_ + line_.headingDeg() + (onLeft ? -open : open);
  }

  // Sets a new door direction, unless the change is too big to believe. Every later turn and
  // the straight line of this step use it.
  void resetDoorDirection(float doorDeg, float maxChangeDeg) {
    if (doorDeg < -500) return;   // lineHeading() had no answer
    const float change = wrap180(doorDeg - startHeading_);
    if (fabsf(change) > maxChangeDeg) return;
    startHeading_ = wrap360(startHeading_ + change);
    targetHeading_ = wrap360(targetHeading_ + change);
    lastResetDeg_ = change;
  }

  // ---- Looking at something in front while standing still ----
  // The closest reading in the front fan, or 0 when nothing is seen there.
  // The nearest reading around one direction, 0 if nothing is in the band. Used for a
  // pillar, where the averaging of rayCm() would be thrown off by the edges.
  int sideMinCm(int centerDeg, int halfDeg, int minCm, int maxCm) const {
    int best = 0;
    for (int angle = centerDeg - halfDeg; angle <= centerDeg + halfDeg; ++angle) {
      const int cm = lidar_.distanceMm(angle) / 10;
      if (cm >= minCm && cm <= maxCm && (best == 0 || cm < best)) best = cm;
    }
    return best;
  }

  int frontMinCm(int halfDeg) const {
    int best = 0;
    for (int angle = -halfDeg; angle <= halfDeg; ++angle) {
      const int cm = lidar_.distanceMm(angle) / 10;
      if (cm >= kLidarMinCm && (best == 0 || cm < best)) best = cm;
    }
    return best;
  }

  // Slows to a stop and then looks at the thing in front. It is only believed when it stays at the
  // same distance and the same width for holdMs while the rover stands still. That is what tells a
  // beam or a pillar from a person: a person moves, or walks away (then watchGone_ becomes true).
  bool watchFront(const Input& in, float dt, int fanDeg, int nearCm, uint32_t holdMs) {
    speed_ = max(speed_ - kRampPerSec * dt, 0.0f);   // soft stop, easy on the gearbox
    left_ = speed_;
    right_ = speed_ * kRightTrim;
    const int cm = frontMinCm(fanDeg);
    const int count = hits(0, fanDeg, kLidarMinCm, nearCm);
    if (cm == 0 || cm > nearCm || count < kSmallMinHits) {  // not in this reading
      if (goneSinceMs_ == 0) goneSinceMs_ = in.nowMs;
      // One dropped reading happens often, so it only counts as gone after kFrontGoneMs.
      watchGone_ = in.nowMs - goneSinceMs_ >= kFrontGoneMs;
      return false;
    }
    goneSinceMs_ = 0;
    if (speed_ > 0) {                                // still rolling: start again when it stands
      holdSinceMs_ = in.nowMs;
      holdCm_ = cm;
      return false;
    }
    if (abs(cm - holdCm_) > kFrontMoveCm) {          // it moved: start the time again
      holdSinceMs_ = in.nowMs;
      holdCm_ = cm;
    }
    // If it never stands still, the rover gives up instead of waiting for ever.
    if (in.nowMs - phaseMs_ >= kWatchMaxMs) {
      watchGone_ = true;
      return false;
    }
    return in.nowMs - holdSinceMs_ >= holdMs;
  }

  // ---- Moving ----
  // Stops at once for an obstacle. It stays stopped until the front is clear for kClearMs.
  // ---- The ramp, felt with the IMU ----
  // flatPitchDeg_ is the pitch on the flat ground where step 11 started. The nose first tilts by
  // kRampPitchDeg (up or down), and the ramp counts as finished once the pitch is back inside
  // kRampFlatDeg for kRampFlatMs. Nothing fails if it never happens: the step ends on distance.
  bool rampFinished(const Input& in) {
    const float tilt = fabsf(in.pitchDeg - flatPitchDeg_);
    if (tilt >= kRampPitchDeg) {
      onRamp_ = true;
      levelSinceMs_ = in.nowMs;
      note_ = "On the ramp";
      return false;
    }
    if (!onRamp_) return false;
    if (tilt > kRampFlatDeg) {
      levelSinceMs_ = in.nowMs;      // still tilted
      return false;
    }
    return in.nowMs - levelSinceMs_ >= kRampFlatMs;
  }

  // ---- Picked up off the ground ----
  // On the ground the rover never leans more than a few degrees, even on the ramp (measured: 8).
  // More than kLiftedDeg means somebody is holding it, so the wheels are cut at once and nothing
  // else happens until it is back down and flat for kBackDownMs. The step, the distance and the
  // direction are all kept, and every clock is pushed forward by the time it spent in the air,
  // so a long hold cannot run a turn or a step into its timeout.
  bool liftedOffGround(const Input& in, float dt) {
    const bool tilted = fabsf(in.pitchDeg) > kLiftedDeg || fabsf(in.rollDeg) > kLiftedDeg;
    if (tilted) {
      lifted_ = true;
      flatSinceMs_ = in.nowMs;
    } else if (lifted_ && in.nowMs - flatSinceMs_ >= kBackDownMs) {
      lifted_ = false;
      note_ = "Back on the ground";
    }
    if (!lifted_) return false;

    note_ = "Lifted: put me down";
    eStop(dt, true);                          // the wheels must not spin in the air: fastest ramp
    const uint32_t held = lroundf(dt * 1000);   // this turn of the loop did not happen for the step
    stepStartMs_ += held;
    turnStartMs_ += held;
    phaseMs_ += held;
    clearSinceMs_ += held;
    headingBadSinceMs_ += held;
    holdSinceMs_ += held;
    pauseStartMs_ += held;
    return true;
  }

  // ---- Braking ----
  // Driving and turning come down together, keeping the same share, so a turn does not end as
  // a turn on the spot. change is how much power is taken away in this step.
  // True when the rover stands still.
  bool brake(float change) {
    const float now = fabsf(speed_) + fabsf(spin_);
    const float scale = now > change ? (now - change) / now : 0.0f;
    speed_ *= scale;
    spin_ *= scale;
    left_ = speed_ + spin_;
    right_ = (speed_ - spin_) * kRightTrim;
    return speed_ == 0 && spin_ == 0;
  }

  // The emergency stop: STOP pressed, a fault, or something in the way. Slower and gentler
  // than the end of a turn. hard = true cuts the power at once, when there is no room to roll.
  // Two rates, and BOTH are ramps: nothing in the project empties the wheels in one loop any
  // more. hard = the three safety stops (lifted off the ground, STOP pressed again, an obstacle
  // with no room left to roll). kEStopHardPerSec takes two loops instead of one and rolls about
  // 1 cm, which is as close to instant as a ramp can be.
  bool eStop(float dt, bool hard) {
    return brake((hard ? kEStopHardPerSec : kEStopRampPerSec) * dt);
  }

  // Something in the way: brake to a stop and wait until the way is free for kClearMs.
  // Closer than kObstacleHardStopCm there is no room to roll, so the power is cut at once.
  bool waitForObstacle(const Input& in, float dt) {
    if (obstacleInFront()) {
      blocked_ = true;
      clearSinceMs_ = in.nowMs;
    } else if (blocked_ && in.nowMs - clearSinceMs_ >= kClearMs) {
      blocked_ = false;
    }
    if (blocked_) eStop(dt, veryCloseInFront());   // no distance is counted while it waits
    return blocked_;
  }

  // ---- Step 1 only: roll slowly backwards to make room in front ----
  // waitForObstacle watches the front, which is no help while reversing, so the back is watched
  // here instead. Returns true when there is room ahead, when something is behind, or when the
  // rover has reversed as far as kStartBackMaxM allows: in every case it has stopped.
  bool backOff(const Input& in, float dt) {
    const int frontCm = frontMinCm(kFrontConeDeg);
    const bool roomNow = frontCm == 0 || frontCm >= kStartTurnRoomCm;
    const bool behindNow = wallAt(180, kStartBackClearCm);
    const bool farEnough = phaseM_ - stepM_ >= kStartBackMaxM;

    if (behindNow) note_ = "Cannot roll back: wall behind";
    else if (farEnough) note_ = "Rolled back as far as allowed";

    if (roomNow || behindNow || farEnough) return brake(kTurnBrakePerSec * dt);

    speed_ = max(speed_ - kRampPerSec * dt, -kStartBackSpeed);
    const float metres = kRealSpeedMps * (speed_ / kDriveSpeed) * dt;   // negative: going back
    stepM_ += metres;
    totalM_ += metres;
    left_ = speed_;
    right_ = speed_ * kRightTrim;
    return false;
  }

  void driveStraight(const Input& in, float dt) {
    if (waitForObstacle(in, dt)) return;

    speed_ = min(speed_ + kRampPerSec * dt, kDriveSpeed);
    const float metres = kRealSpeedMps * (speed_ / kDriveSpeed) * dt;
    stepM_ += metres;
    totalM_ += metres;

    // Positive error means the rover must turn right, so the left wheel goes faster.
    const float error = wrap180(targetHeading_ - in.headingDeg);
    if (speed_ >= kDriveSpeed) {
      pull_ = constrain(pull_ + kPullGain * error * dt, -kMaxPull, kMaxPull);
    }
    float turn = pull_;
    if (fabsf(error) > kHeadingDeadDeg) {
      turn += kHeadingGain * (error - copysignf(kHeadingDeadDeg, error));
    }
    turn = constrain(turn, -kMaxCorrection, kMaxCorrection);
    turn = constrain(turn, -speed_, speed_);
    left_ = speed_ + turn;
    right_ = (speed_ - turn) * kRightTrim;

    if (fabsf(error) < kMaxHeadingErrorDeg) {
      headingBadSinceMs_ = in.nowMs;
    } else if (in.nowMs - headingBadSinceMs_ >= kHeadingErrorMs) {
      fail("Lost the straight line");
    }
  }

  // True when the soft stop will end at this distance, so slowing down starts early.
  bool reached(float targetM) const {
    const float stopSeconds = speed_ / kRampPerSec;
    const float rollM = 0.5f * kRealSpeedMps * (speed_ / kDriveSpeed) * stopSeconds;
    return stepM_ + rollM >= targetM;
  }

  // ---- One turn ----
  // Both sides drive forward, the outer side kTurnDiff faster. A turn to the right drives the
  // LEFT side faster; a turn to the left drives the right side faster. A turn has no time
  // limit: it takes as long as the curve needs.
  bool turnFinished(const Input& in, float dt) {
    const float error = wrap180(targetHeading_ - in.headingDeg);   // + = turn right

    if (fabsf(error) > kTurnWrongWayDeg) {
      fail("Turn went the wrong way");
      return false;
    }
    // The first loop of this turn: remember where it started, so turns.csv can say how far
    // it turned, how much ground it used, and which way it went.
    if (turnFromDeg_ < -500) {
      turnFromDeg_ = in.headingDeg;
      turnFromM_ = totalM_;
      turnRight_ = error > 0;
      turnOuter_ = turnInner_ = 0;
    }

    // On the new direction. The stop has its own rate: the rover turns fast right up to
    // here, so a slow stop would carry it past the target and it would have to come back.
    if (fabsf(error) <= kTurnToleranceDeg) {
      const bool stopped = brake(kTurnBrakePerSec * dt);
      if (stopped) noteTurnEnd(in);
      return stopped;
    }

    // The two sides. No room ahead: the rover must not drive into it, so the inner side goes
    // backwards and the turn finishes on the spot.
    const float fast = kTurnSpeed;
    const float slow = obstacleInFront() ? -kTurnSpeed : kTurnSpeed - kTurnDiff;

    // Ramp both sides towards those two numbers, a small step each loop, so the gearbox
    // never gets a kick. kRightTrim is for driving straight; a turn sets both sides itself.
    const float step = kTurnRampPerSec * dt;
    left_ = constrain(error > 0 ? fast : slow, left_ - step, left_ + step);
    right_ = constrain(error > 0 ? slow : fast, right_ - step, right_ + step);

    // The braking, the distance and the emergency stop all work on these two, so keep them
    // in step with the wheels: forward is the average of the two sides, twist is the half
    // difference between them.
    speed_ = (left_ + right_) / 2;
    spin_ = (left_ - right_) / 2;

    // The biggest command each side used in this turn, for turns.csv. The sign is kept, so a
    // turn that had to finish on the spot shows its inner side as a negative number.
    const float outer = turnRight_ ? left_ : right_;
    const float inner = turnRight_ ? right_ : left_;
    if (fabsf(outer) > fabsf(turnOuter_)) turnOuter_ = outer;
    if (fabsf(inner) > fabsf(turnInner_)) turnInner_ = inner;

    // Only the forward part moves the rover along the ground.
    const float metres = kRealSpeedMps * (speed_ / kDriveSpeed) * dt;
    stepM_ += metres;
    totalM_ += metres;
    return false;
  }

  // ---- Phases inside one step (steps 11 and 12) ----
  // A phase gets its own target heading, start time and start distance. The turn timeout and
  // the turn pulses count from the start of the phase, not from the start of the step.
  void startPhase(uint8_t next, uint32_t nowMs, float targetDeg) {
    phase_ = next;
    phaseM_ = stepM_;
    phaseMs_ = nowMs;
    turnStartMs_ = nowMs;
    turnFromDeg_ = -1000;   // a new phase: the next turn is measured from its own start
    targetHeading_ = targetDeg;
    headingBadSinceMs_ = nowMs;   // a new direction on purpose is not "lost the straight line"
    spin_ = 0;              // every turn starts from standing still
    watchGone_ = false;
    goneSinceMs_ = 0;
  }

  // ---- Changing steps ----
  void finishStep(uint32_t nowMs) {
    noteStepEnd(nowMs, "done");
    nextStep_ = step_ >= lastStep_ ? DONE : static_cast<Step>(step_ + 1);
    pausing_ = true;
    pauseStartMs_ = nowMs;
    blocked_ = false;   // a step can end next to a wall; the next step checks again
  }

  // Ends the step and then goes to a chosen step, not the next one (the beam detour).
  void finishStepTo(uint32_t nowMs, Step next) {
    noteStepEnd(nowMs, "done");
    nextStep_ = (step_ >= lastStep_ || next > lastStep_) ? DONE : next;
    pausing_ = true;
    pauseStartMs_ = nowMs;
    blocked_ = false;
  }

  // Goes to the next step while still driving, unless this is the last test step.
  // Jumps over the steps the new way does not use. The jump is forward, so lastStep_ still
  // ends the run when that step is reached.
  void finishStepJump(uint32_t nowMs, Step next) {
    noteStepEnd(nowMs, "done");
    nextStep_ = next > lastStep_ ? DONE : next;
    pausing_ = true;
    pauseStartMs_ = nowMs;
    blocked_ = false;
  }

  void nextStepNoStop(uint32_t nowMs) {
    if (step_ >= lastStep_) {
      finishStep(nowMs);
    } else {
      noteStepEnd(nowMs, "done");
      enterStep(static_cast<Step>(step_ + 1), nowMs);
    }
  }

  // Remembers the turn that just finished, for takeEndedTurn() and turns.csv.
  void noteTurnEnd(const Input& in) {
    if (turnFromDeg_ < -500) return;                      // no turn was running
    const float turned = fabsf(wrap180(in.headingDeg - turnFromDeg_));
    const float groundM = totalM_ - turnFromM_;
    turnFromDeg_ = -1000;                                 // this turn is finished
    if (turned < kTurnToleranceDeg) return;               // it barely moved: not worth a row
    turnStep_ = step_;
    turnDeg_ = turned;
    turnM_ = groundM;
    turnMs_ = in.nowMs - turnStartMs_;
    turnEnded_ = true;
  }

  // Remembers the step that just ended, for takeEndedStep().
  void noteStepEnd(uint32_t nowMs, const char* result) {
    endedStep_ = step_;
    endedMs_ = nowMs - stepStartMs_;
    endedResult_ = result;
    stepEnded_ = true;
  }

  // Slows to zero, waits kPauseMs, then starts the next step. EVERY step that ends by itself
  // stops here, at kRampPerSec, so no step ever cuts the power: that is 1.5 s and about 25 cm
  // of roll from full speed. The stop distances in Settings.hpp all have that 25 cm added.
  void pause(uint32_t nowMs, float dt) {
    speed_ = max(speed_ - kRampPerSec * dt, 0.0f);
    left_ = speed_;
    right_ = speed_ * kRightTrim;
    if (speed_ > 0 || nowMs - pauseStartMs_ < kPauseMs) return;
    pausing_ = false;
    if (nextStep_ == DONE) note_ = "Route step finished";
    enterStep(nextStep_, nowMs);
  }

  void enterStep(Step next, uint32_t nowMs) {
    step_ = next;
    stepStartMs_ = headingBadSinceMs_ = nowMs;
    stepM_ = 0;
    spin_ = 0;   // every turn starts from standing still

    // Every step starts fresh: nothing seen yet.
    found_ = 0;
    foundAtM_ = -1;
    line_.reset();
    refDone_ = false;
    watchGone_ = false;
    goneSinceMs_ = 0;
    holdSinceMs_ = nowMs;
    holdCm_ = 0;
    lookSaw_ = 0;
    backDone_ = false;
    phase_ = P_DRIVE;
    phaseM_ = 0;
    phaseMs_ = nowMs;
    turnStartMs_ = nowMs;
    turnFromDeg_ = -1000;   // a new step: the next turn is measured from its own start
    detourM_ = 0;
    note_ = "Driving";
    settleHeading_ = -1000;
    lastWallM_ = 0;
    lastLeftPillarM_ = -99;
    fixUntilM_ = -1;
    pillarFilter_.reset(nowMs);
    wallFilter_.reset(nowMs);
    panelFilter_.reset(nowMs);
    endWallFilter_.reset(nowMs);
    smallFilter_.reset(nowMs);

    // Turns: the new direction, counted from startHeading_ (the way the rover faced at the door).
    // Step 1 has no target yet: it stands still and looks for the wall first. With the
    // simple start it keeps P_DRIVE and just drives out of the door instead.
    if (next == FIND_DIRECTION && !simpleStart_) phase_ = P_LOOK;
    // Steps 10-12 drive straight in the door direction, so the wall following of step 9
    // cannot leave a crooked heading behind.
    if (next == FIND_PANEL || next == TO_RAMP || next == CROSS_RAMP) targetHeading_ = startHeading_;
    if (next == TO_RAMP) {
      flatPitchDeg_ = pitchDeg_;   // the ground here is the flat the ramp is measured against
      onRamp_ = false;
    }
    if (next == TURN_RIGHT || next == TURN_LEFT_AT_E) {
      targetHeading_ = startHeading_;                       // the same way as at the door
    }
    // Step 4 drives kPanelLeadM first, then stands still and lines up on the panel.
    if (next == DRIVE_TO_END && kUseStartPanel) phase_ = P_LEAD;
    if (next == TURN_LEFT_TO_G) {
      targetHeading_ = newWay_ ? wrap360(startHeading_ + 90.0f) : startHeading_;
    }
    if (next == TURN_RIGHT_AT_E || next == TURN_RIGHT_AT_G) {
      targetHeading_ = wrap360(startHeading_ + 90.0f);      // 90 to the right of that
    }
    // Steps 13 and 15 are the two turns to wall K. The old way turns 90 right and then 90
    // left again; the new way turns kNewWayDeg right twice, which adds up to the same 90.
    if (next == TURN_RIGHT_AT_PILLAR) {
      targetHeading_ = wrap360(startHeading_ + (newWay_ ? kNewWayDeg : 90.0f));
    }
    if (next == TURN_RIGHT_LAST) targetHeading_ = wrap360(startHeading_ + 180.0f);   // back the other way
  }

  // Something went wrong: the run stops here. The wheels are not cut to 0: update() brakes
  // them with eStop() on the next turn of the loop.
  void fail(const char* why) {
    if (!pausing_) noteStepEnd(lastMs_, why);
    step_ = FAULT;
    note_ = why;
    blocked_ = pausing_ = false;
  }

  const LidarScan& lidar_;
  AppearFilter pillarFilter_{kPillarSeenMs, kPillarGoneMs};
  AppearFilter wallFilter_{kWallSeenMs, kWallGoneMs};
  AppearFilter panelFilter_{kPanelSeenMs, kPanelGoneMs};
  AppearFilter endWallFilter_{kEndWallSeenMs, kEndWallSeenMs};
  AppearFilter smallFilter_{kSmallSeenMs, kSmallGoneMs};

  Step step_ = IDLE, nextStep_ = DONE;
  int lastStep_ = kLastStep;   // the run stops after this step (kLastStep, or a test group's last)
  Step endedStep_ = IDLE;      // the step that just ended, for takeEndedStep()
  uint32_t endedMs_ = 0;
  const char* endedResult_ = "";
  bool stepEnded_ = false;
  bool hardStop_ = false;    // STOP pressed again while braking: cut the power at once
  bool newWay_ = false;      // the diagonal from the small pillar to wall K
  bool simpleStart_ = false; // step 1 is the old forward-then-turn-left pair
  // One curve turn, measured while it runs, for turns.csv.
  float turnFromDeg_ = -1000;   // heading when this turn began, -1000 = no turn running
  float turnFromM_ = 0;         // totalM_ when it began
  float turnOuter_ = 0, turnInner_ = 0;   // the biggest command each side used
  bool turnRight_ = false;      // which way this turn went
  bool turnEnded_ = false;      // a finished turn is waiting to be written
  uint8_t turnStep_ = 0;        // and these are its numbers
  float turnDeg_ = 0, turnM_ = 0;
  uint32_t turnMs_ = 0;
  bool lifted_ = false;      // the rover is off the ground, in somebody's hands
  bool onRamp_ = false;      // step 11: the nose has tilted, the rover is on the ramp
  float flatPitchDeg_ = 0;   // the pitch on the flat ground before the ramp
  uint32_t levelSinceMs_ = 0;  // since when the nose has been level again
  uint32_t flatSinceMs_ = 0; // since when it has been flat again
  const char* note_ = "Press Start";
  float startHeading_ = 0, targetHeading_ = 0;
  float speed_ = 0, pull_ = 0, left_ = 0, right_ = 0;
  float spin_ = 0;   // turn power now, + = turn right; it ramps (turnFinished, eStop)
  SideLine line_;            // the wall or panel beside the rover in this step (steps 4, 6)
  bool refDone_ = false;     // the door direction was already reset in this step
  float lastResetDeg_ = 0;   // the last change of the door direction, for testing
  float pitchDeg_ = 0;       // newest IMU pitch, kept only so the CSV can show it
  float stepM_ = 0, totalM_ = 0;
  float lastPillarM_ = 0;   // where the last pillar was counted, in metres of step 2
  float lastLeftPillarM_ = -99;   // step 4: where the last left pillar was measured
  float fixUntilM_ = -1;         // step 4: drive the sideways correction until here
  float lastWallM_ = 0;     // where the wall we follow was last seen, in metres of this step (12, 22)
  float foundAtM_ = -1;     // step 6: where the pillar was seen, -1 = not yet
  int found_ = 0;           // things found in this step: bench legs (13), pillars (21), wall G (22)
  int pillars_ = 0, walls_ = 0, panels_ = 0;
  bool blocked_ = false, pausing_ = false;
  // Steps 10 to 17
  bool beamDone_ = false;    // the beam is behind the rover: it is never looked for again
  bool watchGone_ = false;   // the thing in front went away by itself
  uint8_t lookSaw_ = 0;      // step 1: where the wall was in the last look (1 L, 2 B, 3 F, 4 R)
  bool backDone_ = false;    // step 1: the rover has already rolled back where it stands
  uint8_t phase_ = P_DRIVE;  // which part of step 11 or 12 runs now
  float phaseM_ = 0;         // step metres when this phase began
  float detourM_ = 0;        // sideways metres driven around the beam
  uint32_t phaseMs_ = 0, turnStartMs_ = 0;
  uint32_t goneSinceMs_ = 0; // since when the thing in front was not in the reading
  uint32_t holdSinceMs_ = 0; // since when it stands at the same distance
  int holdCm_ = 0;           // how far it stood then
  float iWallDoorDeg_ = -1000;   // door direction measured from the wall of I (step 15)
  float settleHeading_ = -1000;  // heading when the rover stopped in step 16
  uint32_t lastMs_ = 0, stepStartMs_ = 0, pauseStartMs_ = 0;
  uint32_t clearSinceMs_ = 0, headingBadSinceMs_ = 0;
};
