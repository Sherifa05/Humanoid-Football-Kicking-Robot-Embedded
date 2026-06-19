#include <Servo.h>
#include <math.h>

Servo lHip, lKnee, lAnkle;
Servo rHip, rKnee, rAnkle;

// ===== PINS =====
const int LH_PIN = 5, LK_PIN = 3,  LA_PIN = 11;
const int RH_PIN = 10, RK_PIN = 6,  RA_PIN = 9;
const int TRIG = 13, ECHO = 12;

// ===== STANDING ANGLES =====
int lh = 90, lk = 175, la = 145;
int rh = 45, rk = 20,  ra = 150;

// ===== LEG KINEMATICS =====
#define L1 7.0
#define L2 7.0

void fk(float t1, float t2, float *x, float *y) {
  *x = L1 * cos(t1) + L2 * cos(t1 + t2);
  *y = L1 * sin(t1) + L2 * sin(t1 + t2);
}

void ik(float x, float y, float *t1, float *t2) {
  float d2 = x * x + y * y;
  float cos_t2 = (d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
  if (cos_t2 < -1.0) cos_t2 = -1.0;
  if (cos_t2 >  1.0) cos_t2 =  1.0;
  *t2 = acos(cos_t2);
  *t1 = atan2(y, x) - atan2(L2 * sin(*t2), L1 + L2 * cos(*t2));
}

// ===== STATE MACHINE (Chapter 4 — Implementation) =====
enum RobotState { IDLE, WALKING, AIMING, KICKING };
RobotState state = IDLE;

// ===== HC-SR04 =====
unsigned long us_timer = 0;
float us_distance = -1.0;

void pingUS() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long duration = pulseIn(ECHO, HIGH, 3000);
  if (duration > 0) {
    us_distance = duration / 58.0;
  }
}

// ===== SMOOTH SERVO — creeps 1°/15ms, no current spike =====
void smoothWrite(Servo &s, int &var, int target, int step_ms = 15) {
  if (target == var) return;
  int step = (target > var) ? 1 : -1;
  while (var != target) {
    var += step;
    s.write(var);
    delay(step_ms);
  }
}

void allWrite() {
  lHip.write(lh);   lKnee.write(lk);  lAnkle.write(la);
  rHip.write(rh);   rKnee.write(rk);  rAnkle.write(ra);
}

void printAll() {
  Serial.print("LH:"); Serial.print(lh);
  Serial.print(" LK:"); Serial.print(lk);
  Serial.print(" LA:"); Serial.print(la);
  Serial.print("  RH:"); Serial.print(rh);
  Serial.print(" RK:"); Serial.print(rk);
  Serial.print(" RA:"); Serial.println(ra);
}

void printHelp() {
  Serial.println("--- COMMANDS ---");
  Serial.println("LH<0-180>  - Left Hip");
  Serial.println("LK<0-180>  - Left Knee");
  Serial.println("LA<0-180>  - Left Ankle");
  Serial.println("RH<0-180>  - Right Hip");
  Serial.println("RK<0-180>  - Right Knee");
  Serial.println("RA<0-180>  - Right Ankle");
  Serial.println("IKx,y      - Inverse kinematics (x=forward, y=down cm)");
  Serial.println("ALL        - Print all angles");
  Serial.println("US         - Read ultrasonic sensor");
  Serial.println("FWD        - One step forward");
  Serial.println("WALK       - Walk 3 steps then auto-shoot");
  Serial.println("STOP       - Stop, stand immediately");
  Serial.println("SHOT       - Kick sequence");
  Serial.println("Example: LH90");
  Serial.println("----------------");
}

// ===== STEP FORWARD =====
void stepForward() {
  smoothWrite(rAnkle, ra, 170);
  smoothWrite(lAnkle, la, 130);
  smoothWrite(rHip, rh, 60);
  smoothWrite(rHip, rh, 70);
  smoothWrite(rHip, rh, 80);
  smoothWrite(rAnkle, ra, 150);

  smoothWrite(rKnee, rk, 40);
  smoothWrite(lAnkle, la, 140);
  smoothWrite(lHip, lh, 80);
  smoothWrite(lAnkle, la, 150);

  smoothWrite(rAnkle, ra, 160);
  smoothWrite(rKnee, rk, 30);
  smoothWrite(rHip, rh, 60);
  smoothWrite(rAnkle, ra, 150);

  smoothWrite(lAnkle, la, 140);
  smoothWrite(lHip, lh, 90);
  smoothWrite(rKnee, rk, 20);
  smoothWrite(rHip, rh, 40);

  allWrite();
}

// ===== SHOT =====
void shot() {
  smoothWrite(rAnkle, ra, 170);   delay(500);
  smoothWrite(lAnkle, la, 125);   delay(800);
  smoothWrite(rAnkle, ra, 150);   delay(500);
  smoothWrite(rHip, rh, 70);
  smoothWrite(rKnee, rk, 80);     delay(700);
  smoothWrite(rKnee, rk, 20);     delay(800);
  smoothWrite(lAnkle, la, 140);   delay(800);
  smoothWrite(rHip, rh, 40);
  allWrite();
}

// ===== SETUP =====
void setup() {
  Serial.begin(9600);
  Serial.setTimeout(20);

  delay(300);
  while (Serial.available()) Serial.read();
  delay(200);

  lHip.attach(LH_PIN); lKnee.attach(LK_PIN); lAnkle.attach(LA_PIN);
  rHip.attach(RH_PIN); rKnee.attach(RK_PIN); rAnkle.attach(RA_PIN);

  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  digitalWrite(TRIG, LOW);

  smoothWrite(lHip, lh, 90);   smoothWrite(lKnee, lk, 175);
  smoothWrite(lAnkle, la, 145); smoothWrite(rHip, rh, 45);
  smoothWrite(rKnee, rk, 20);  smoothWrite(rAnkle, ra, 150);

  state = IDLE;

  Serial.println("=== READY ===");
  printAll();
  printHelp();
}

// ===== MAIN LOOP =====
void loop() {
  unsigned long now = millis();
  static unsigned long prompt_timer = 0;
  static int walk_step = 0;  // not used, kept for compat

  if (now - prompt_timer > 3000) {
    prompt_timer = now;
    Serial.print("> ");
  }

  if (now - us_timer >= 100) {
    us_timer = now;
    pingUS();
    if (us_distance > 0) {
      Serial.print("US:");
      Serial.println(us_distance);
    }
    if (us_distance > 0 && us_distance < 10.0 && state == WALKING) {
      state = IDLE;
      allWrite();
      Serial.println("WALL - Stopped");
    }
  }

  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      cmd.toUpperCase();

      if (cmd == "US") {
        pingUS();
        Serial.print("US:");
        Serial.println(us_distance);
      }
      else if (cmd.length() < 3) {
        Serial.println("Unknown. Type e.g. LH90");
      }
      else if (cmd == "ALL") { printAll(); }
      else if (cmd == "FWD") { stepForward(); printAll(); }
      else if (cmd == "WALK") {
        state = WALKING;
        Serial.println("Walking...");
        for (int i = 0; i < 3 && state == WALKING; i++) {
          stepForward();
          if (Serial.available()) {
            String cancel = Serial.readStringUntil('\n');
            cancel.trim();
            cancel.toUpperCase();
            if (cancel == "STOP") state = IDLE;
          }
        }
        if (state == WALKING) { state = KICKING; shot(); }
        state = IDLE;
        allWrite();
        printAll();
      }
      else if (cmd == "STOP") {
        state = IDLE;
        allWrite(); printAll();
        Serial.println("Stopped.");
      }
      else if (cmd == "SHOT") { state = KICKING; shot(); state = IDLE; printAll(); }
      else if (cmd.startsWith("IK")) {
        String rest = cmd.substring(2);
        int comma = rest.indexOf(',');
        if (comma > 0) {
          float x = rest.substring(0, comma).toFloat();
          float y = rest.substring(comma + 1).toFloat();

          // FK validation: check if target is reachable
          float d = sqrt(x * x + y * y);
          float max_reach = L1 + L2;
          float min_reach = fabs(L1 - L2);
          bool reachable = (d >= min_reach - 0.1 && d <= max_reach + 0.1);

          if (reachable) {
            float t1r, t2r;
            ik(x, y, &t1r, &t2r);

            // Validate IK with FK: re-compute foot position
            float fx, fy;
            fk(t1r, t2r, &fx, &fy);
            float fk_err = sqrt((fx - x) * (fx - x) + (fy - y) * (fy - y));

            if (fk_err < 1.0) {  // sub-cm error
              state = AIMING;
              float t1d = t1r * 180.0 / PI;
              float t2d = t2r * 180.0 / PI;
              smoothWrite(rHip, rh, constrain(135 - (int)(t1d + 0.5), 0, 180));
              smoothWrite(rKnee, rk, constrain(20  + (int)(t2d + 0.5), 0, 180));
              state = IDLE;
              Serial.print("IK("); Serial.print(x); Serial.print(", "); Serial.print(y);
              Serial.print(")  ->  t1="); Serial.print(t1d); Serial.print(" t2="); Serial.print(t2d);
              Serial.print("  ->  RH="); Serial.print(rh); Serial.print(" RK="); Serial.println(rk);
              Serial.print("  FK validate: foot=("); Serial.print(fx); Serial.print(", "); Serial.print(fy);
              Serial.print(")  err="); Serial.println(fk_err);
            } else {
              Serial.print("IK reject: FK error too large (");
              Serial.print(fk_err); Serial.println(" cm)");
            }
          } else {
            Serial.print("IK reject: target (");
            Serial.print(x); Serial.print(", "); Serial.print(y);
            Serial.print(") d="); Serial.print(d);
            Serial.print(" outside reachable range [");
            Serial.print(min_reach); Serial.print(", "); Serial.print(max_reach);
            Serial.println("] cm");
          }
        }
      }
      else {
        String servo = cmd.substring(0, 2);
        int ang = cmd.substring(2).toInt();
        ang = constrain(ang, 0, 180);
        int *target = NULL;
        const char *name = NULL;
        if (servo == "LH") { target = &lh; name = "Left Hip"; }
        else if (servo == "LK") { target = &lk; name = "Left Knee"; }
        else if (servo == "LA") { target = &la; name = "Left Ankle"; }
        else if (servo == "RH") { target = &rh; name = "Right Hip"; }
        else if (servo == "RK") { target = &rk; name = "Right Knee"; }
        else if (servo == "RA") { target = &ra; name = "Right Ankle"; }
        if (target == NULL) { Serial.println("Unknown. Type e.g. LH90"); }
        else {
          Servo *s = NULL;
          if (servo == "LH") s = &lHip; else if (servo == "LK") s = &lKnee;
          else if (servo == "LA") s = &lAnkle; else if (servo == "RH") s = &rHip;
          else if (servo == "RK") s = &rKnee; else if (servo == "RA") s = &rAnkle;
          smoothWrite(*s, *target, ang);
          Serial.print(name); Serial.print(" -> "); Serial.println(ang);
          printAll();
        }
      }
    }
  }
}
