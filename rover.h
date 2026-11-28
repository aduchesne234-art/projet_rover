// rover.h - Rover logic
//
//   MANUAL : phone joystick. In manual mode you can RECORD a path: press Record,
//            drive, press Checkpoint where you want waypoints, press Stop.
//   AUTO   : wander and avoid obstacles (ultrasonic + gyro turns).
//   REPLAY : follow the recorded checkpoints with pure pursuit.
//
// update() runs in the Arduino loop() task. The web handlers run in other tasks, so
// they only call command() / requestMode() / requestCmd() / statusJson(), which just
// write/read simple volatile fields; all the real work happens in update().
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "hardware.h"
#include "odometry.h"
#include "pure_pursuit.h"

enum Mode : uint8_t { MODE_MANUAL = 0, MODE_AUTO = 1, MODE_REPLAY = 2 };
enum Cmd : uint8_t { CMD_NONE = 0, CMD_REC_START, CMD_REC_STOP, CMD_CHECKPOINT, CMD_CLEAR };
enum State : uint8_t {
  ST_MANUAL, ST_FORWARD, ST_TURN, ST_PAUSE, ST_STUCK,
  ST_REPLAY, ST_REPLAY_WAIT, ST_REPLAY_DONE, ST_REPLAY_ABORT
};

static const char* modeName(Mode m) {
  return m == MODE_AUTO ? "auto" : (m == MODE_REPLAY ? "replay" : "manual");
}

static const char* stateName(State s) {
  switch (s) {
    case ST_MANUAL:       return "MANUAL";
    case ST_FORWARD:      return "FORWARD";
    case ST_TURN:         return "TURN";
    case ST_PAUSE:        return "PAUSE";
    case ST_STUCK:        return "STUCK";
    case ST_REPLAY:       return "REPLAY";
    case ST_REPLAY_WAIT:  return "REPLAY_WAIT";
    case ST_REPLAY_DONE:  return "REPLAY_DONE";
    default:              return "REPLAY_ABORT";
  }
}

class Rover {
 public:
  Motor motorL, motorR;
  Ultrasonic front;
  Gyro gyro;
  HallSensor hallL, hallR;   // wheel rotation (pulse count + rpm)
  Odometry odo;              // x, y, heading estimate

  // Call once in setup(). Motors start stopped, in manual mode:
  // the rover never drives off by itself after boot.
  void begin() {
    motorL.begin(L_IN1, L_IN2, L_EN, PWM_CH_L, L_INVERT);
    motorR.begin(R_IN1, R_IN2, R_EN, PWM_CH_R, R_INVERT);
    front.begin();
    hallL.begin(HALL_L_PIN);
    hallR.begin(HALL_R_PIN);
    gyro.begin();            // calibrates ~1 s: keep the rover still at power-on
    odo.reset(hallL.count(), hallR.count(), gyro.total);

    pp::Config& c = pursuit.config();
    c.lookahead    = PP_LOOKAHEAD_M;
    c.maxSpeed     = PP_MAX_SPEED_MPS;
    c.minSpeed     = PP_MIN_SPEED_MPS;
    c.goalTolerance = PP_GOAL_TOLERANCE_M;
    loadPath();              // path saved in flash by a previous recording
    stop();
  }

  // Tank-style control: each side from -1.0 to +1.0
  void drive(float left, float right) {
    if (left > 0) _dirL = 1; else if (left < 0) _dirL = -1;     // remembered for odometry
    if (right > 0) _dirR = 1; else if (right < 0) _dirR = -1;
    motorL.set(left * LEFT_TRIM);
    motorR.set(right * RIGHT_TRIM);
  }
  void stop() { drive(0, 0); }

  // ----- called from the web handlers (other task) -----
  void command(float l, float r) {
    _cmdL = clampf(l);
    _cmdR = clampf(r);
    _lastCmd = millis();
  }
  void requestMode(Mode m) { _modeReq = (int8_t)m + 1; }
  void requestCmd(Cmd c) { _cmdReq = c; }

  void statusJson(char* out, size_t n) {
    float d = front.distance;
    float deg = fmodf(odo.theta * 57.29578f, 360.0f);     // heading shown as -180..180
    if (deg > 180.0f) deg -= 360.0f;
    else if (deg < -180.0f) deg += 360.0f;
    snprintf(out, n,
             "{\"mode\":\"%s\",\"state\":\"%s\",\"front\":%s,\"distance\":%d,\"imu\":%s,"
             "\"rpmL\":%d,\"rpmR\":%d,\"pulsesL\":%lu,\"pulsesR\":%lu,"
             "\"x\":%.2f,\"y\":%.2f,\"th\":%d,\"rec\":%s,\"pts\":%d}",
             modeName(_mode), stateName(_state),
             front.detected ? "true" : "false", d < 0 ? -1 : (int)d,
             gyro.ok ? "true" : "false",
             (int)hallL.rpm(), (int)hallR.rpm(),
             (unsigned long)hallL.count(), (unsigned long)hallR.count(),
             (double)odo.x, (double)odo.y, (int)deg,
             recording ? "true" : "false", pathN);
  }

  // ----- main loop, call every ~20 ms -----
  void update() {
    front.update();   // HC-SR04 read blocks < 12 ms
    gyro.update();
    odo.update(hallL.count(), hallR.count(), _dirL, _dirR, gyro.ok, gyro.total);

    int8_t cr = _cmdReq;
    if (cr != CMD_NONE) {
      _cmdReq = CMD_NONE;
      handleCmd((Cmd)cr);
    }
    int8_t mr = _modeReq;
    if (mr != 0) {
      _modeReq = 0;
      applyMode((Mode)(mr - 1));
    }

    if (recording && AUTO_BREADCRUMBS) breadcrumb();

    switch (_mode) {
      case MODE_AUTO:   autoStep();   break;
      case MODE_REPLAY: replayStep(); break;
      default:          manualStep(); break;
    }
  }

 private:
  // ---------- mode switching ----------
  void applyMode(Mode m) {
    if (m == _mode) return;
    stop();
    if (recording) stopRecording();      // leaving manual ends (and saves) the recording
    _mode = m;
    if (m == MODE_AUTO) {
      _turnAttempts = 0;
      enter(ST_FORWARD);
    } else if (m == MODE_REPLAY) {
      startReplay();
    } else {
      _state = ST_MANUAL;
      _cmdL = _cmdR = 0;
      Serial.println("mode: manual");
    }
  }

  // ---------- path recording ----------
  void handleCmd(Cmd c) {
    switch (c) {
      case CMD_REC_START:   if (_mode == MODE_MANUAL) startRecording(); break;
      case CMD_REC_STOP:    stopRecording(); break;
      case CMD_CHECKPOINT:  if (recording) addPoint(odo.x, odo.y); break;
      case CMD_CLEAR:       if (_mode == MODE_MANUAL) clearPath(); break;
      default: break;
    }
  }

  // The path starts at (0,0) with the rover's current heading as the x axis.
  // To replay it, put the rover back at the same spot, facing the same way.
  void startRecording() {
    odo.reset(hallL.count(), hallR.count(), gyro.total);
    pathN = 0;
    addPoint(0, 0);
    recording = true;
    Serial.println("recording: start");
  }

  void stopRecording() {
    if (!recording) return;
    recording = false;
    savePath();
    Serial.printf("recording: stop, %d points\n", pathN);
  }

  void clearPath() {
    recording = false;
    pathN = 0;
    savePath();
  }

  bool addPoint(float x, float y) {
    if (pathN >= MAX_PATH_POINTS) return false;
    if (pathN > 0) {
      float dx = x - path[pathN - 1].x, dy = y - path[pathN - 1].y;
      if (sqrtf(dx * dx + dy * dy) < MIN_POINT_SPACING_M) return false;  // duplicate / too close
    }
    path[pathN].x = x;
    path[pathN].y = y;
    pathN++;
    return true;
  }

  void breadcrumb() {
    if (pathN == 0) return;
    float dx = odo.x - path[pathN - 1].x, dy = odo.y - path[pathN - 1].y;
    if (sqrtf(dx * dx + dy * dy) >= BREADCRUMB_SPACING_M) addPoint(odo.x, odo.y);
  }

  void savePath() {
    Preferences p;
    if (!p.begin("rover", false)) return;
    p.putUInt("n", (uint32_t)pathN);
    if (pathN > 0) p.putBytes("path", path, pathN * sizeof(pp::Point));
    p.end();
  }

  void loadPath() {
    Preferences p;
    if (!p.begin("rover", true)) return;       // nothing saved yet
    uint32_t n = p.getUInt("n", 0);
    if (n >= 2 && n <= (uint32_t)MAX_PATH_POINTS &&
        p.getBytesLength("path") == n * sizeof(pp::Point)) {
      p.getBytes("path", path, n * sizeof(pp::Point));
      pathN = (int)n;
      Serial.printf("path loaded: %d points\n", pathN);
    }
    p.end();
  }

  // ---------- replay (pure pursuit) ----------
  void startReplay() {
    if (recording || pathN < 2) {
      Serial.println("replay: no path");
      _mode = MODE_MANUAL;
      _state = ST_REPLAY_ABORT;
      return;
    }
    odo.reset(hallL.count(), hallR.count(), gyro.total);   // rover must be at the recorded start
    pursuit.setPath(path, pathN);
    _replayT0 = millis();
    _state = ST_REPLAY;
    Serial.printf("replay: start, %d points\n", pathN);
  }

  void endReplay(State why) {
    stop();
    _mode = MODE_MANUAL;
    _state = why;
    _cmdL = _cmdR = 0;
    Serial.printf("replay: end (%s)\n", stateName(why));
  }

  void replayStep() {
    uint32_t now = millis();
    if (now - _replayT0 > REPLAY_MAX_MS) {
      endReplay(ST_REPLAY_ABORT);
      return;
    }
    // Something in front: stop and wait for it to clear (give up after a while).
    if (REPLAY_OBSTACLE_STOP && front.detected) {
      if (_state != ST_REPLAY_WAIT) {
        _state = ST_REPLAY_WAIT;
        _waitT0 = now;
      } else if (now - _waitT0 > REPLAY_WAIT_MAX_MS) {
        endReplay(ST_REPLAY_ABORT);
        return;
      }
      stop();
      return;
    }
    _state = ST_REPLAY;

    pp::Pose pose = {odo.x, odo.y, odo.theta};
    pp::Output o = pursuit.update(pose);
    if (o.goalReached) {
      endReplay(ST_REPLAY_DONE);
      return;
    }
    // (v, w) -> wheel speeds in m/s -> normalised -1..1 motor commands
    pp::WheelSpeeds ws = pp::toWheelSpeeds(o.v, o.w, TRACK_WIDTH_M, MAX_WHEEL_SPEED_MPS);
    drive(ws.left / MAX_WHEEL_SPEED_MPS, ws.right / MAX_WHEEL_SPEED_MPS);
  }

  // ---------- manual ----------
  void manualStep() {
    // Dead-man: phone lost / page closed -> stop
    if (millis() - _lastCmd > CMD_TIMEOUT_MS) {
      stop();
      return;
    }
    float l = _cmdL, r = _cmdR;
    if (MANUAL_SAFETY) {
      float f = (l + r) / 2;   // forward component
      float t = (l - r) / 2;   // turning component
      if (f > 0 && front.detected) f = 0;   // don't drive into an obstacle, turning is still allowed
      l = f + t;
      r = f - t;
    }
    // NOTE: there is no rear sensor, so reversing is not protected.
    drive(fabsf(l) > DEADZONE ? l : 0, fabsf(r) > DEADZONE ? r : 0);
  }

  // ---------- automatic (wander + avoid) ----------
  void enter(State s) {
    _state = s;
    _t0 = millis();
    Serial.printf("state: %s\n", stateName(s));
    switch (s) {
      case ST_FORWARD:
        drive(CRUISE_SPEED, CRUISE_SPEED);
        break;
      case ST_TURN: {
        gyro.reset();
        float t = TURN_SPEED * _turnDir;
        drive(t, -t);          // spin in place
        break;
      }
      default:                 // ST_PAUSE, ST_STUCK
        stop();
    }
  }

  void pauseThen(State next) {
    _after = next;
    enter(ST_PAUSE);
  }

  void startTurn(int angle = 0) {
    _turnDir = random(0, 2) ? 1 : -1;                       // +1 = right, -1 = left
    _turnTarget = angle ? angle : random(TURN_ANGLE_MIN, TURN_ANGLE_MAX + 1);
  }

  void autoStep() {
    uint32_t elapsed = millis() - _t0;
    switch (_state) {
      case ST_FORWARD:
        if (elapsed >= ATTEMPT_RESET_MS) _turnAttempts = 0;
        if (front.detected) {
          _turnAttempts++;
          if (_turnAttempts > MAX_TURN_ATTEMPTS) {
            enter(ST_STUCK);
          } else {
            startTurn();
            pauseThen(ST_TURN);
          }
        }
        break;

      case ST_TURN: {
        bool done;
        if (gyro.ok) done = fabsf(gyro.angle) >= _turnTarget;
        else         done = elapsed >= (uint32_t)_turnTarget * TURN_MS_PER_DEG;
        if (done || elapsed >= TURN_MAX_MS) pauseThen(ST_FORWARD);
        break;
      }

      case ST_PAUSE:
        if (elapsed >= PAUSE_MS) enter(_after);
        break;

      case ST_STUCK:
        if (elapsed >= STUCK_WAIT_MS) {
          _turnAttempts = 0;
          startTurn(180);
          pauseThen(ST_TURN);
        }
        break;

      default:
        break;
    }
  }

  // ---------- state ----------
  volatile Mode _mode = MODE_MANUAL;
  volatile State _state = ST_MANUAL;
  volatile int8_t _modeReq = 0;            // 0 = none, else Mode + 1
  volatile uint8_t _cmdReq = CMD_NONE;

  volatile float _cmdL = 0, _cmdR = 0;
  volatile uint32_t _lastCmd = 0;
  volatile int8_t _dirL = 1, _dirR = 1;    // last non-zero direction of each wheel

  // automatic mode
  uint32_t _t0 = 0;
  State _after = ST_FORWARD;
  int _turnDir = 1;
  int _turnTarget = 120;                   // degrees
  int _turnAttempts = 0;

  // recorded path + replay
  pp::Point path[MAX_PATH_POINTS];
  volatile int pathN = 0;
  volatile bool recording = false;
  pp::PurePursuit pursuit;
  uint32_t _replayT0 = 0, _waitT0 = 0;
};