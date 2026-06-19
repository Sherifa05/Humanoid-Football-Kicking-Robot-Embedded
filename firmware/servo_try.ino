#include <Servo.h>

Servo lHip, lKnee, lAnkle;
Servo rHip, rKnee, rAnkle;

// ===== PINS (don't change) =====
const int LH_PIN = 5, LK_PIN = 3,  LA_PIN = 11;
const int RH_PIN = 10, RK_PIN = 6,  RA_PIN = 9;

// ===== STANDING ANGLES (your calibrated pose) =====
int lh = 90, lk = 175, la = 145;
int rh = 45, rk = 20,  ra = 150;

// ===== WALKING ANGLES - ADJUST THESE =====
// Left Hip:  max_fwd=140  max_bwd=30   (standing=90)
// Right Hip: max_fwd=90   max_bwd=20   (standing=50)
// Left Knee:  bends toward 90  (standing=180)
// Right Knee: bends toward 90  (standing=20)
// Left Ankle:  standing=145 +-30
// Right Ankle: standing=130 +-30

int phase = 0;
unsigned long lastStep = 0;
const int STEP_MS = 1200;
bool walking = false;

void allWrite() {
  lHip.write(lh);  lKnee.write(lk);  lAnkle.write(la);
  rHip.write(rh);  rKnee.write(rk);  rAnkle.write(ra);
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
  Serial.println("ALL        - Print all angles");
  Serial.println("FWD        - One step forward");
  Serial.println("WALK       - Continuous walking");
  Serial.println("STOP       - Stop walking, stand");
  Serial.println("Example: LH90");
  Serial.println("----------------");
}

// ===== ONE STEP FORWARD (right then left) =====
// Change the angle values below to adjust the gait
void stepForward() {
  
  // --- Phase 1: right hip forward left leg supp ---
  rAnkle.write(170); //1
  delay(800);
  lAnkle.write(130); //2
  delay(800);
  rHip.write(60);//3
  delay(800);
   rHip.write(70);//3
  delay(800);
   rHip.write(80);//3
  delay(800);
  rAnkle.write(150); //4
  delay(800);
  // --- Phase 2: Left leg forward, right leg pushes ---
  rKnee.write(40);//1
  delay(800);
  lAnkle.write(140);//2
  delay(800);
  lHip.write(80);//3
  delay(800);
  lAnkle.write(150);//4
  delay(800);

  // --- Phase 3: Right leg lifts, left leg supports ---
  rAnkle.write(160);//1
  delay(800);
  rKnee.write(30);//2
  delay(800);
  rHip.write(60);//3
  delay(800);
  rAnkle.write(150);//4
  delay(800);

  // --- Phase 4: Right leg forward, left leg pushes ---
  lAnkle.write(140);//1
  delay(800);
  lHip.write(90);//2
  delay(800);
  rKnee.write(20);//3
  delay(800);    
  rHip.write(40);//4
  delay(800);

  // Return to standing
  allWrite();
}
void shoot(){
  rHip.write(70);
  delay(500);
  lAnkle.write(125);
  delay(500);
  rKnee.write(90);
  delay(500);
  rKnee.write(20);
  delay(500);
  lAnkle.write(140);
  delay(500);
  rHip.write(40);
}


void setup() {
  Serial.begin(9600);
  lHip.attach(LH_PIN); lKnee.attach(LK_PIN); lAnkle.attach(LA_PIN);
  rHip.attach(RH_PIN); rKnee.attach(RK_PIN); rAnkle.attach(RA_PIN);
  allWrite();
  printAll();
  printHelp();
}

void loop() {
  // Continuous walking mode
  if (walking) {
    for (int i = 0; i < 3; i++) {
      stepForward();
    }
    walking = false;
    delay(1000);
    shoot(); // stop after 3 steps
  }

  // Serial commands
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() < 3) return;

  String servo = cmd.substring(0, 2);
  servo.toUpperCase();
  int ang = cmd.substring(2).toInt();
  ang = constrain(ang, 0, 180);

  int *target = NULL;
  char *name = NULL;

  if (servo == "LH") { target = &lh; name = "Left Hip"; }
  else if (servo == "LK") { target = &lk; name = "Left Knee"; }
  else if (servo == "LA") { target = &la; name = "Left Ankle"; }
  else if (servo == "RH") { target = &rh; name = "Right Hip"; }
  else if (servo == "RK") { target = &rk; name = "Right Knee"; }
  else if (servo == "RA") { target = &ra; name = "Right Ankle"; }

  if (cmd == "ALL" || cmd == "all") { printAll(); return; }
  else if (cmd == "FWD" || cmd == "fwd") { stepForward(); printAll(); return; }
  else if (cmd == "WALK" || cmd == "walk") { walking = true; Serial.println("Walking..."); return; }
  else if (cmd == "STOP" || cmd == "stop") { walking = false; allWrite(); Serial.println("Stopped."); return; }
  else if (target == NULL) { Serial.println("Unknown. Type e.g. LH90"); return; }

  *target = ang;
  allWrite();
  Serial.print(name);
  Serial.print(" -> ");
  Serial.println(ang);
  printAll();
}